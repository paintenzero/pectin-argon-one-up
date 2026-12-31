#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>

// Single-threaded PiSP model. Only register events and wait interleavings
// used by isp.cpp are simulated. No hardware addresses are dereferenced.
namespace pectin {
struct IOService {};
struct OSObject {};
struct IOSimpleLock {};
constexpr int kThreadWaiting=-1,kThreadAwakened=0,kThreadTimedOut=1,kThreadUnint=0,kIOReturnSuccess=0;

namespace test {
enum Mode { regular, early, late, lost, refused, no_bit, busy, disabled, short_count, wrong_count, stuck };
struct Sim {
    Mode mode=regular;
    void (*isr)(OSObject *,void *,IOService *,int)=nullptr;
    IOService nub;
    IOSimpleLock lock;
    bool locked=false,interrupts=true,corrupt=false;
    uint32_t word[0x2000/4]{};
    uint64_t now=1000,deadline=0,detail=0,progress=0;
    unsigned waits=0,blocks=0,progress_reports=0;
    int (*block_hook)()=nullptr;
    void (*unmask_hook)()=nullptr;
    unsigned submitted=0,reported=0, tiles=1, corrupt_at=0x78;
    uint32_t &at(unsigned off) { assert(off<0x2000 && !(off&3)); return word[off/4]; }
    void interrupt() {
        assert(isr && !locked && interrupts);
        interrupts=false;
        isr(nullptr,nullptr,&nub,0);
        interrupts=true;
    }
    void complete() {
        assert(at(0x10));
        const auto n=at(0x14)>>8&255;
        at(0x14)=mode==wrong_count ? (n+1)%256*0x101 :
                 mode==short_count ? at(0x14) : n*0x101;
        at(0x10)=mode==busy ? 1 : 0;
        at(0x1c)=mode==no_bit ? 2 : 3;
        if (mode==disabled) at(0x18)=0;
        now+=9000000;
        if (mode==regular || mode==early || mode==late || mode==wrong_count) interrupt();
    }
};
inline Sim sim;
}

inline bool kpi_ml_set_interrupts_enabled(bool v) {
    auto &s=test::sim;
    bool old=s.interrupts;
    s.interrupts=v;
    if (v && s.unmask_hook) s.unmask_hook();
    if (v && s.mode==test::early && s.submitted && s.at(0x10)) s.complete();
    return old;
}
inline void kpi_IOSimpleLockLock(IOSimpleLock *) {
    assert(!test::sim.interrupts && !test::sim.locked);
    test::sim.locked=true;
}
inline void kpi_IOSimpleLockUnlock(IOSimpleLock *) {
    assert(!test::sim.interrupts && test::sim.locked);
    test::sim.locked=false;
}
inline IOSimpleLock *kpi_IOSimpleLockAlloc() { return &test::sim.lock; }
inline void kpi_clock_get_uptime(uint64_t *v) { *v=test::sim.now; }
inline void kpi_nanoseconds_to_absolutetime(uint64_t t,uint64_t *v) { *v=t; }
inline void kpi_absolutetime_to_nanoseconds(uint64_t t,uint64_t *v) { *v=t; }
inline IOService *kpi_IOBSDRegistryEntryForDeviceTree(const char *) { return &test::sim.nub; }
inline void *kpi_OSMetaClassBase_metaCast(void *p,const char *) { return p; }
inline int kpi_IOService_registerInterrupt(IOService *,int,OSObject *,decltype(test::sim.isr) f,void *) {
    test::sim.isr=f;
    return kIOReturnSuccess;
}
inline int kpi_IOService_enableInterrupt(IOService *,int) { return kIOReturnSuccess; }
inline void kpi_thread_wakeup_prim(void *,bool,int) { assert(test::sim.locked); }
inline int kpi_assert_wait_deadline(void *,int,uint64_t deadline) {
    assert(test::sim.locked);
    ++test::sim.waits;
    test::sim.deadline=deadline;
    return test::sim.mode==test::refused ? 2 : kThreadWaiting;
}
inline int kpi_thread_block(void *) {
    auto &s=test::sim;
    assert(!s.locked && s.interrupts);
    ++s.blocks;
    if (s.block_hook) return s.block_hook();
    s.complete();
    if (s.mode==test::late) s.now=s.deadline+990000000;
    if (s.mode==test::regular || s.mode==test::late || s.mode==test::wrong_count) return kThreadAwakened;
    s.now=s.deadline;
    return kThreadTimedOut;
}
inline IOService *kpi_IOService_getPlatform() {
    assert(test::sim.interrupts && !test::sim.locked);
    return &test::sim.nub;
}
inline void kpi_IORegistryEntry_setPropU64(IOService *,const char *key,uint64_t detail,unsigned width) {
    auto &s=test::sim;
    assert(s.interrupts && !s.locked && width==64);
    if (!strcmp(key,"Pi5ISPProgress")) {
        ++s.progress_reports;
        s.progress=detail;
        return;
    }
    assert(!strcmp(key,(detail>>60)==6 ? "Pi5ISPRecovery" : "Pi5ISPFailure"));
    ++s.reported;
    s.detail=detail;
}
struct MmioRegion {
    bool mapped=false;
    bool valid() const { return mapped; }
    bool map(uint64_t,unsigned) { return mapped=true; }
    uint32_t rd32(unsigned r) const {
        auto &s=test::sim;
        return s.at(r)^(s.corrupt && r==s.corrupt_at ? 1u : 0u);
    }
    void wr32(unsigned r,uint32_t v) {
        auto &s=test::sim;
        if (r==0x1c) {
            if (s.mode!=test::stuck) s.at(r)&=~v;
        } else if (r==4) {
            assert(s.locked && !s.at(0x10) && v==(s.tiles<<16|3u));
            ++s.submitted;
            s.at(0x10)=1;
            s.at(0x14)=(s.at(0x14)+0x100)&0xffff;
        } else s.at(r)=v;
    }
};
namespace hevc::hw::irqbus {
inline bool relay(uint32_t n,bool enable) noexcept { return n==104 && enable; }
}
}
