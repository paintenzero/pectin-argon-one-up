// Use the production IRQ, wait and acknowledgement paths with mock MMIO.
#include "isp.cpp"
#include <cstdio>
#include <initializer_list>

namespace pectin::hevc::isp {
namespace {
using namespace test;
constexpr Job job={{8,128,64,8192,0,0,128,64,{128,128}},{0x1000,0x2000},{0x3000,0x4000},0x5000,1};

void boot() {
    line={};
    regs={};
    sim={};
    sim.at(0)=0x02252701;
    assert(start());
}

void exercise(Mode mode,unsigned outcome,unsigned issued=1) {
    sim.mode=mode;
    auto old=sim.submitted;
    sim.detail=sim.reported=0;
    uint32_t us=0;
    const bool success=run(job,us);
    assert(success==(outcome==0 || outcome==6));
    assert(sim.submitted==old+issued && sim.reported==(outcome!=0));
    assert((sim.detail>>60)==outcome && !sim.locked && sim.interrupts);
    if (!success) { assert(!us); return; }
    assert(!line.done && !line.broken && !line.wanted);
    if (outcome==0) assert(us==9000);
    else {
        assert(!(sim.at(0x1c)&1) && us==500000);
        assert(((sim.detail>>50)&1023)==500 && ((sim.detail>>49)&1));
        assert(((sim.detail>>45)&15)==kThreadTimedOut && ((sim.detail>>42)&7)==1);
        assert(((sim.detail>>40)&3)==3 && ((sim.detail>>38)&3)==1);
        sim.interrupt(); // delayed but already acknowledged
        assert(!line.broken && !line.done);
    }
}

// PiSP has STARTED this job but not yet seen every tile committed to RAM.
enum Scenario {
    delivered, polled, between, final_timeout, some_progress, short_tiles, wrong_job,
    still_active, masked, no_eob, stuck_polled, stuck_isr, duplicate, no_second_wait,
    bad_counter, too_many, no_sob, initially_masked, queued_too, spurious, early_timeout, very_late
} scenario;
uint32_t started,finished;

void finish_active() {
    sim.unmask_hook=nullptr;
    assert(!sim.locked && sim.interrupts);
    sim.at(batch)=finished;
    sim.at(status)=0;
    sim.at(irq_status)=3;
    if (scenario==short_tiles) sim.at(batch)-=1u<<16;
    if (scenario==wrong_job) sim.at(batch)^=0x101;
    if (scenario==still_active) sim.at(status)=2;
    if (scenario==masked) sim.at(irq_enable)=0;
    if (scenario==no_eob) sim.at(irq_status)=2;
    if (scenario==stuck_isr || scenario==stuck_polled) sim.mode=stuck;
    if (scenario==polled || scenario==no_eob || scenario==stuck_polled) return;
    sim.interrupt();
    if (scenario==duplicate) { sim.at(irq_status)=1; sim.interrupt(); }
}

int blocked_active() {
    assert(sim.submitted==1 && line.wanted && !line.broken && !line.done);
    assert(sim.waits==sim.blocks && sim.blocks<=2);
    assert(sim.deadline==line.began+sim.blocks*limit_ns);
    sim.now=sim.deadline;
    if (sim.blocks==1) {
        assert(sim.at(batch)==(started&0xffff));
        sim.at(batch)=started;
        sim.at(status)=sim.at(irq_status)=2;
        if (scenario==between) sim.unmask_hook=finish_active;
        if (scenario==no_second_wait) sim.mode=refused;
        if (scenario==bad_counter) sim.at(batch)^=0x100;
        if (scenario==too_many) sim.at(batch)=(sim.tiles+1)<<16|(started&0xffff);
        if (scenario==no_sob) sim.at(irq_status)=0;
        if (scenario==initially_masked) sim.at(irq_enable)=0;
        if (scenario==queued_too) sim.at(status)=3;
        if (scenario==spurious) return kThreadAwakened;
        if (scenario==early_timeout) --sim.now;
        if (scenario==very_late) sim.now+=limit_ns;
    } else {
        assert(sim.at(batch)==started && sim.at(status)==2 && sim.at(irq_status)==2);
        if (scenario==final_timeout) return kThreadTimedOut;
        if (scenario==some_progress) { sim.at(batch)+=1u<<16; return kThreadTimedOut; }
        finish_active();
        if (line.done) {
            sim.now-=limit_ns-9000000;
            return kThreadAwakened;
        }
    }
    return kThreadTimedOut;
}

void delayed(Scenario kind,unsigned n=174,unsigned partial=0) {
    boot();
    scenario=kind;
    auto current=job;
    current.count=sim.tiles=32;
    sim.at(batch)=n*0x101;
    const auto next=(n+1)&255;
    started=partial<<16|next<<8|n;
    finished=sim.tiles<<16|next*0x101;
    sim.block_hook=blocked_active;
    uint32_t us=0;
    const bool success=run(current,us);
    assert(success==(kind==delivered || kind==polled || kind==between));
    assert(sim.reported==1 && sim.submitted==1 && !sim.locked && sim.interrupts);
    const bool extended=kind<bad_counter;
    assert(sim.waits==1u+(extended && kind!=between));
    assert(sim.blocks==sim.waits-(kind==no_second_wait));
    assert(sim.progress_reports==unsigned(extended));
    if (extended) assert(sim.progress==(uint64_t(sim.tiles)<<56|uint64_t(started)<<32|sim.at(batch)));
    if (!success) {
        assert(!us && line.broken && (sim.detail>>60)==4);
        if (kind==final_timeout) {
            assert(sim.detail==0x4fa22642afaeaeaeull);
            assert(line.wanted && !line.done && sim.at(status)==2 && sim.at(irq_status)==2);
        }
        return;
    }
    assert((sim.detail>>60)==6 && !line.done && !line.broken && !line.wanted);
    assert(us==(kind==between ? 500000u : kind==delivered ? 509000u : 1000000u));
    assert(sim.at(batch)==finished && !(sim.at(irq_status)&1));
    sim.interrupt(); // delayed hardware delivery after W1C
    sim.block_hook=nullptr;
    sim.tiles=1;
    exercise(regular,0); // follow with another real submission
}

void active_checks() {
    for (unsigned i=0;i<256;i++) {
        delayed(delivered,i,i%33);
        delayed(polled,i,i%33);
        delayed(between,i,i%33);
    }
    for (auto k : {final_timeout,some_progress,short_tiles,wrong_job,still_active,masked,
                   no_eob,stuck_polled,stuck_isr,duplicate,no_second_wait,bad_counter,too_many,
                   no_sob,initially_masked,queued_too,spurious,early_timeout,very_late}) delayed(k);
}
}
void checks() {
    active_checks();
    boot();
    for (unsigned i=0;i<256;i++) {
        const auto n=(i+1)&255;
        exercise(i==255 || i==10 ? lost : i%2 ? early : regular,i==255 || i==10 ? 6 : 0);
        assert(sim.at(0x14)==n*0x101);
    }
    exercise(late,0);
    exercise(regular,0);
    for (auto m : {refused,no_bit,busy,disabled,short_count,stuck}) {
        boot();
        exercise(m,4);
        assert(line.broken);
    }
    boot(); exercise(wrong_count,5);
    boot(); sim.at(0x10)=1; exercise(regular,1,0);
    boot(); sim.at(0x14)=0x100; exercise(regular,1,0);
    boot(); sim.corrupt=true; exercise(regular,2,0);
    boot(); sim.at(0x1c)=1; exercise(regular,3,0);
    boot(); sim.at(0x1c)=1; sim.interrupt(); exercise(regular,3,0);
}
}

int main() {
    pectin::hevc::isp::checks();
    std::puts("PiSP interrupt delivery, late completion and 8-bit wrap: ok");
}
