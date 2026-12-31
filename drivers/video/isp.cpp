#include "isp.hpp"
#include "hevc_irq_bus.hpp"
#include "vma2_kpi.hpp"

// Registers and values from the PiSP specification, sections 5 and 7.5.
namespace pectin::hevc::isp {
namespace {
using namespace pectin;
constexpr uint64_t base=0x1000880000ull;
constexpr uint32_t intid=104;                       // GIC SPI 72
constexpr uint64_t limit_ns=500000000ull;           // a 4K picture needs about 9 ms
enum Reg : uint32_t {
    version=0x0, control=0x4, tile_address=0x8, status=0x10, batch=0x14, irq_enable=0x18, irq_status=0x1c, axi=0x20,
    input_address=0x40, other_address=0x58, output_address=0x78, last_address=0xa8,
    bayer_enable=0xb0, rgb_enable=0xb4, color_order=0xb8, input_size=0xbc, input_format=0xc0, input_stride=0xc4,
    black_level=0x11c, white_balance=0x1260, demosaic=0x14c4, color_matrix=0x14c8, gamma_curve=0x161c, video_matrix=0x171c,
    downscale1=0x1764, recip1=0x1768,
    resample1=0x1830, taps1=0x1834,
    output_size=0x18f4, output_format=0x18f8, output_stride=0x18fc, output_transform=0x1904, output_clip=0x1908
};
constexpr uint32_t queue=1u, copy=2u;               // control, with the number of tiles from bit 16
constexpr uint32_t batch_done=1u;                   // both interrupt registers
constexpr uint32_t only_input_and_output0=1u|1u<<18;
// Branch 1 alone has a downscaler in revision 0x0225270x. See PiSP
// specification 7.5.3, 7.5.41, 7.5.43 and 7.5.45. Both axes have exact factors.
constexpr uint32_t half_on_output1=1u|1u<<13|1u<<16|1u<<19;
constexpr uint32_t identity=0x10001000u;
// Six taps in three words, S2.10. Only the central pair has weight.
// Luma at phase zero is an exact copy. Chroma uses the two nearest
// samples without ringing. Every pair needed fits in the same tile.
constexpr uint32_t middle(unsigned n) noexcept {
    const uint32_t fraction=n*64u;
    return (1024u-fraction) | (fraction<<16);
}
static_assert(taps1+16u*12u==output_size);
constexpr uint32_t two=0x20002000u, half=0x08000800u;
constexpr uint32_t output1_delta=0x1910u-output_size, address1_delta=0x90u-output_address;
// A camera picture: reads it, moves black to zero, balances white and completes the
// colors of each pixel. Then come the color matrix, gamma and the conversion to video.
constexpr uint32_t raw_blocks=1u|1u<<10|1u<<16|1u<<22, color_blocks=1u<<1|1u<<8|1u<<9|1u<<18;
constexpr uint32_t uyvy=0x40001100u;
constexpr uint32_t suppress_false_color=1u<<8;      // medium, without extra sharpness
// BT.601 with the range of video, 1024 is 1
constexpr int32_t bt601[9]={263,516,100, -152,-298,450, 450,-377,-73};
constexpr uint32_t video_black=16u<<8, no_color=128u<<8;
// Three channels in two planes, chroma halved in both directions. The decoder's
// 128-byte columns are what the specification calls wallpaper.
constexpr uint32_t nv12=0x40000210u, wallpaper=1u<<29, bits10=1u, bits16=3u;
constexpr uint32_t whole_range=0xffff0000u;         // clip: upper limit, lower limit
// Privileged, non-secure data in ordinary uncached memory, no priority, and the
// three write options that the D0 chip needs. C0 ignores those.
constexpr uint32_t bus=0x32703200u;

MmioRegion regs;
struct Line {
    IOSimpleLock *lock;
    IOService *nub;
    bool wanted,done,broken;
    uint64_t began,ended;
} line;
struct Guard {
    bool on;
    Guard() noexcept : on(kpi_ml_set_interrupts_enabled(false)) { kpi_IOSimpleLockLock(line.lock); }
    ~Guard() noexcept { kpi_IOSimpleLockUnlock(line.lock); kpi_ml_set_interrupts_enabled(on); }
};
void isr(OSObject *,void *,IOService *,int) noexcept {
    uint64_t now=0;
    kpi_clock_get_uptime(&now);
    kpi_IOSimpleLockLock(line.lock);
    const uint32_t value=regs.rd32(irq_status);
    regs.wr32(irq_status,value);
    (void)regs.rd32(irq_status);        // the line is low before the GIC looks again
    if (value&batch_done) {
        if (!line.wanted) line.broken=true;
        line.wanted=false;
        line.done=true;
        line.ended=now;
        (void)kpi_thread_wakeup_prim(&line.done,true,kThreadAwakened);
    }
    kpi_IOSimpleLockUnlock(line.lock);
}
uint32_t jobs() noexcept { return regs.rd32(batch)&0xffffu; }
void address(uint32_t reg,uint64_t v) noexcept {
    regs.wr32(reg,uint32_t(v));
    regs.wr32(reg+4u,uint32_t(v>>32));
}
bool is(uint32_t reg,uint64_t v) noexcept { return regs.rd32(reg)==uint32_t(v) && regs.rd32(reg+4u)==uint32_t(v>>32); }
// Everything else would be read or written at zero. False if a wrong address would write somewhere else.
bool addresses(uint64_t in0,uint64_t in1,uint64_t out0,uint64_t out1,uint64_t tiles) noexcept {
    for (uint32_t r=other_address;r<=last_address;r+=8u) address(r,0);
    address(input_address,in0);
    address(input_address+8u,in1);
    address(input_address+16u,0);
    address(output_address,out0);
    address(output_address+8u,out1);
    address(tile_address,tiles);
    return is(input_address,in0) && is(input_address+8u,in1) && is(output_address,out0) && is(output_address+8u,out1) &&
        is(tile_address,tiles);
}
bool configure(const Job &j) noexcept {
    const auto &p=j.picture;
    const bool deep=p.depth==10u;
    for (uint32_t r=other_address;r<=last_address;r+=8u) address(r,0);
    address(input_address,j.input[0]);
    address(input_address+8u,j.input[1]);
    address(input_address+16u,0);
    const uint32_t addr=output_address+(p.half ? address1_delta : 0u);
    address(addr,j.output[0]);
    address(addr+8u,j.output[1]);
    regs.wr32(bayer_enable,0);
    regs.wr32(rgb_enable,p.half ? half_on_output1 : only_input_and_output0);
    if (p.half) {
        regs.wr32(downscale1,two);
        regs.wr32(recip1,half);
        regs.wr32(resample1,identity);
        for (unsigned n=0;n<16;n++) {
            regs.wr32(taps1+n*12u,0);
            regs.wr32(taps1+n*12u+4u,middle(n));
            regs.wr32(taps1+n*12u+8u,0);
        }
    }
    regs.wr32(input_size,p.height<<16|p.width);
    regs.wr32(input_format,nv12|wallpaper|(deep ? bits10 : 0u));
    regs.wr32(input_stride,p.pitch);
    regs.wr32(input_stride+4u,p.pitch);
    const uint32_t delta=p.half ? output1_delta : 0u;
    regs.wr32(output_size+delta,p.shown_height<<16|p.shown_width);
    regs.wr32(output_format+delta,nv12|(deep ? bits16 : 0u));
    regs.wr32(output_stride+delta,p.stride[0]);
    regs.wr32(output_stride+delta+4u,p.stride[1]);
    regs.wr32(output_transform+delta,0);
    regs.wr32(output_clip+delta,whole_range);
    regs.wr32(output_clip+delta+4u,whole_range);
    address(tile_address,j.tiles);
    return true;
}
void matrix(uint32_t reg,const int32_t (&m)[9],uint32_t first,uint32_t others) noexcept {
    const auto pair=[](int32_t low,int32_t high) { return (uint32_t(high)&0x3fffu)<<16|(uint32_t(low)&0x3fffu); };
    for (uint32_t i=0;i<5u;++i) regs.wr32(reg+4u*i,pair(m[2u*i],i<4u ? m[2u*i+1u] : 0));
    regs.wr32(reg+20u,first<<10);
    regs.wr32(reg+24u,others<<10);
    regs.wr32(reg+28u,others<<10);
}
bool configure(const RawJob &j) noexcept {
    const auto &p=j.picture;
    const auto &l=j.look;
    regs.wr32(bayer_enable,raw_blocks);
    regs.wr32(rgb_enable,color_blocks);
    regs.wr32(color_order,l.order);
    regs.wr32(input_size,p.height<<16|p.width);
    regs.wr32(input_format,bits16);
    regs.wr32(input_stride,p.input_stride);
    regs.wr32(input_stride+4u,0);
    regs.wr32(black_level,l.black<<16|l.black);
    regs.wr32(black_level+4u,l.black<<16|l.black);
    regs.wr32(black_level+8u,0);
    regs.wr32(white_balance,l.green<<16|l.red);
    regs.wr32(white_balance+4u,l.blue);
    regs.wr32(demosaic,suppress_false_color);
    matrix(color_matrix,l.matrix,0,0);
    for (uint32_t i=0;i<64u;++i) regs.wr32(gamma_curve+4u*i,l.gamma[i]);
    matrix(video_matrix,bt601,video_black,no_color);
    regs.wr32(output_size,p.height<<16|p.width);
    regs.wr32(output_format,uyvy);
    regs.wr32(output_stride,p.output_stride);
    regs.wr32(output_stride+4u,0);
    regs.wr32(output_transform,0);
    regs.wr32(output_clip,whole_range);
    regs.wr32(output_clip+4u,whole_range);
    return addresses(j.input,0,j.output,0,j.tiles);
}
}

bool untouched() noexcept {
    if (!regs.valid() && !regs.map(base,0x2000u)) return false;
    // The last four bits are the minor revision: 0 on the 8 GB Pi 5, 1 on the Pi 500+.
    if ((regs.rd32(version)&~15u)!=0x02252700u) return false;
    for (unsigned i=0;i<2;++i) if (regs.rd32(batch) || regs.rd32(status)) return false;
    return true;
}
bool start() noexcept {
    auto *entry=kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/pisp");
    if (!entry || !untouched()) return false;
    line.nub=static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry,"IOService"));
    line.lock=kpi_IOSimpleLockAlloc();
    if (!line.nub || !line.lock) return false;
    regs.wr32(irq_enable,0);
    regs.wr32(irq_status,3u);
    regs.wr32(axi,bus);
    if (regs.rd32(irq_enable) || regs.rd32(irq_status)) return false;
    // The handler and its state are static and stay registered until reboot.
    if (kpi_IOService_registerInterrupt(line.nub,0,reinterpret_cast<OSObject *>(line.nub),isr,nullptr)!=kIOReturnSuccess ||
        kpi_IOService_enableInterrupt(line.nub,0)!=kIOReturnSuccess || !hw::irqbus::relay(intid,true)) return false;
    regs.wr32(irq_enable,batch_done);
    return regs.rd32(irq_enable)==batch_done;
}
namespace {
enum class Result : unsigned { ok, busy, address_error, stale, missing, counters, recovered };
struct Check {
    uint32_t before,irq=0,active=0;
    unsigned flags=0;
    int wait=kThreadAwakened;
    bool blocked=false;
};
unsigned state() noexcept { return unsigned(line.wanted)|unsigned(line.done)<<1|unsigned(line.broken)<<2; }

Result issue(const Job &j,Check &c) noexcept {
    if ((c.before&255u)!=(c.before>>8) || regs.rd32(status)) return Result::busy;
    const uint32_t expected=((c.before+1u)&255u)*0x101u; // started and done, modulo 256
    configure(j);
    // A wrong address would write somewhere else.
    const uint32_t addr=output_address+(j.picture.half ? address1_delta : 0u);
    if (!is(input_address,j.input[0]) || !is(input_address+8u,j.input[1]) || !is(addr,j.output[0]) ||
        !is(addr+8u,j.output[1]) || !is(tile_address,j.tiles)) return Result::address_error;
    if (j.picture.half && (regs.rd32(rgb_enable)!=half_on_output1 || regs.rd32(downscale1)!=two ||
        regs.rd32(recip1)!=half || !is(output_address,0) || !is(output_address+8u,0) ||
        regs.rd32(resample1)!=identity || regs.rd32(taps1+4u)!=middle(0u) ||
        regs.rd32(taps1+52u)!=middle(4u) || regs.rd32(taps1+100u)!=middle(8u) ||
        regs.rd32(output_size+output1_delta)!=(1080u<<16|1920u) ||
        regs.rd32(output_format+output1_delta)!=(nv12|bits16) ||
        regs.rd32(output_stride+output1_delta)!=j.picture.stride[0] ||
        regs.rd32(output_stride+output1_delta+4u)!=j.picture.stride[1])) return Result::address_error;
    uint64_t limit=0,now=0;
    kpi_nanoseconds_to_absolutetime(limit_ns,&limit);
    {
        Guard g;
        c.flags=state();
        c.irq=regs.rd32(irq_status);
        if (c.flags || (c.irq&batch_done)) return Result::stale;
        line.wanted=true;
        kpi_clock_get_uptime(&now);
        line.began=now;
        regs.wr32(control,j.count<<16|copy|queue);
    }
    uint64_t deadline=now+limit;
    for (;;) {
        {
            Guard g;
            if (!line.done) c.wait=kpi_assert_wait_deadline(&line.done,kThreadUnint,deadline);
        }
        if (c.wait==kThreadWaiting) {
            c.blocked=true;
            c.wait=kpi_thread_block(nullptr);
        }
        Guard g;
        c.flags=state();
        if (line.broken) return Result::missing;
        if (line.done) {
            line.done=false;
            if (!c.active) break;
            // Delayed interrupt. Only this ISR sets done, after acknowledging EOB.
            c.irq=regs.rd32(irq_status);
            if (!(c.irq&batch_done) && regs.rd32(irq_enable)==batch_done &&
                !regs.rd32(status) && regs.rd32(batch)==(j.count<<16|expected))
                return Result::recovered;
        } else if (line.wanted) {
            // The batch register is atomic. Read IRQ last in case EOB arrived
            // while looking at the counters, then recheck idle and completion.
            const uint32_t at=regs.rd32(batch), state_now=regs.rd32(status);
            c.irq=regs.rd32(irq_status);
            if ((c.irq&batch_done) && regs.rd32(irq_enable)==batch_done && !regs.rd32(status) &&
                (c.active ? regs.rd32(batch)==(j.count<<16|expected) : jobs()==expected)) {
                regs.wr32(irq_status,batch_done);
                if (!(regs.rd32(irq_status)&batch_done)) {
                    line.wanted=false;
                    return Result::recovered;
                }
            }
            // PiSP tables 112-115. One more sleep only for our single
            // STARTED, still ACTIVE, unqueued job. Keep all mappings, the IRQ
            // and the original submission. The second deadline is absolute.
            if (!c.active && c.blocked && c.wait==kThreadTimedOut && c.irq==2u && state_now==2u &&
                (at&0xffffu)==((c.before+0x100u)&0xffffu) && (at>>16)<=j.count &&
                regs.rd32(irq_enable)==batch_done) {
                uint64_t current=0;
                kpi_clock_get_uptime(&current);
                if (current>=deadline && current<deadline+limit) {
                    c.active=at;
                    deadline+=limit;
                    continue;
                }
            }
        }
        line.broken=true;
        return Result::missing;
    }
    return jobs()==expected ? Result::ok : Result::counters;
}
}

bool run(const Job &j,uint32_t &us) noexcept {
    us=0;
    Check c{jobs()};
    const Result result=issue(j,c);
    uint64_t ns=0,ended=0;
    if (result>=Result::missing) kpi_clock_get_uptime(&ended);
    else if (result==Result::ok) ended=line.ended;
    if (ended>line.began) kpi_absolutetime_to_nanoseconds(ended-line.began,&ns);
    if (result!=Result::ok) {
        // Registry calls are outside the simple lock. No addresses or picture data.
        // High to low: result, elapsed ms, blocked, wait, line, IRQ, enable,
        // status, counters after and before.
        const uint64_t ms=ns/1000000u;
        const uint64_t detail=uint64_t(result)<<60 | (ms>1023u ? 1023u : ms)<<50 |
            uint64_t(c.blocked)<<49 | uint64_t(c.wait&15)<<45 | uint64_t(c.flags)<<42 |
            uint64_t(c.irq&3u)<<40 | uint64_t(regs.rd32(irq_enable)&3u)<<38 |
            uint64_t(regs.rd32(status)&63u)<<32 | uint64_t(jobs())<<16 | c.before;
        if (auto *pe=kpi_IOService_getPlatform()) {
            if (c.active) {
                // Top byte: requested tiles. Then TILES/STARTED/DONE at the
                // first timeout, and the final 32-bit batch register.
                const uint64_t progress=uint64_t(j.count)<<56 | uint64_t(c.active)<<32 | regs.rd32(batch);
                kpi_IORegistryEntry_setPropU64(pe,"Pi5ISPProgress",progress,64u);
            }
            kpi_IORegistryEntry_setPropU64(pe,result==Result::recovered ? "Pi5ISPRecovery" : "Pi5ISPFailure",detail,64u);
        }
        if (result!=Result::recovered) return false;
    }
    us=uint32_t(ns/1000u);
    return true;
}
bool run(const RawJob &j,uint32_t &us) noexcept {
    us=0;
    const uint32_t before=jobs();
    if ((before&255u)!=(before>>8) || regs.rd32(status) || !configure(j)) return false;
    uint64_t limit=0,now=0;
    kpi_nanoseconds_to_absolutetime(limit_ns,&limit);
    {
        Guard g;
        if (line.broken || line.wanted || line.done) return false;
        line.wanted=true;
        kpi_clock_get_uptime(&now);
        line.began=now;
        regs.wr32(control,j.count<<16|copy|queue);
    }
    bool block=false;
    {
        Guard g;
        // A late wake-up is not a timeout. Only a missing interrupt is.
        if (!line.done) block=kpi_assert_wait_deadline(&line.done,kThreadUnint,now+limit)==kThreadWaiting;
    }
    if (block) (void)kpi_thread_block(nullptr);
    {
        Guard g;
        if (!line.done) line.broken=true;
        line.done=false;
        if (line.broken) return false;
    }
    uint64_t ns=0;
    if (line.ended>line.began) kpi_absolutetime_to_nanoseconds(line.ended-line.began,&ns);
    us=uint32_t(ns/1000u);
    const uint32_t after=jobs();
    return (after&255u)==(after>>8) && (after&255u)==((before&255u)+1u)%256u;
}
}