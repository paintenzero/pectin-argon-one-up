// A CW2217 register file and a single IOPMPowerSource stand in for the laptop.
#include "oneup_battery.hpp"
#include "power_supply.hpp"
#include "header.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
#include <cassert>
#include <cstring>
#include <iterator>
#include <map>
#include <string>

using namespace pectin;
namespace battery = supply::oneup;

namespace {
struct Gauge {
    uint8_t bytes[256]{};
    unsigned requests{};
    int fail = -1;
    void put(unsigned reg, unsigned value) {
        bytes[reg] = uint8_t(value >> 8);
        bytes[reg + 1] = uint8_t(value);
    }
    Gauge() {
        bytes[0] = 0xa0;
        bytes[0x0b] = 0x80;
        bytes[0xa6] = 90;
        bytes[0xa7] = 0x0c;
        put(0x02, 12800);
        put(0x04, 50 * 256);
        put(0x0e, 4096);
        put(0xa4, 3 * 16 + 1);
    }
    bool read(uint8_t address, uint8_t reg, uint8_t *out, unsigned count) {
        assert(address == 0x64);
        assert(((reg == 0 || reg == 0x0b) && count == 1) ||
               ((reg == 0xa4 || reg == 0x02) && count == 4) || (reg == 0x0e && count == 2));
        ++requests;
        if (reg == fail) return false;
        memcpy(out, bytes + reg, count);
        return true;
    }
} gauge;

// Boot on a full pack, remain at zero, unplug, reconnect without another
// charging phase, then top off. The first and last currents are from a ONE UP.
constexpr struct {
    uint16_t raw;
    int ma;
    bool external, charging, full;
} plateau[] = {
    {0xfff9, -1, true, false, true},
    {0, 0, true, false, true},
    {0xf000, -655, false, false, false},
    {0xfff9, -1, true, false, true},
    {0x069c, 271, true, true, false},
};

void test_samples() {
    // Both the quick check and the full sample use the same signed conversion.
    for (int raw = -32768; raw <= 32767; ++raw) {
        const int scaled = raw * 5240;
        const int expected = (scaled + (scaled < 0 ? -16384 : 16384)) / 32768;
        assert(battery::milliamps(int16_t(raw)) == expected);
    }
    static_assert(battery::cm5(0xd04180) && battery::cm5(0xd041a1));
    static_assert(!battery::cm5(0xd04170) && !battery::cm5(0xd04190) && !battery::cm5(0));
    Gauge g;
    battery::Reading r{};
    const auto sample = [&] {
        return battery::sample([&](auto... args){return g.read(args...);}, r);
    };
    assert(sample() && r.maximum == 4320 && r.remaining == 2160 && r.millivolts == 12000);
    assert(r.milliamps == 655 && r.external && r.charging && !r.full && r.cycles == 3);
    for (int fail : {0, 0x0b, 0xa4, 2, 0x0e}) {
        g.fail = fail;
        g.put(4, 15 * 256);
        assert(!sample() && r.remaining == 2160 && r.milliamps == 655);
    }
    g.fail = -1;
    for (int invalid : {0, 0x0b, 0xa6, 0xa7}) {
        const auto value = g.bytes[invalid];
        g.bytes[invalid] = 0;
        assert(!sample() && r.remaining == 2160);
        g.bytes[invalid] = value;
    }
    g.bytes[0xa6] = 101;
    assert(!sample());
    g.bytes[0xa6] = 100;
    for (int volts : {0, 5759, 14721, 0xffff}) {
        g.put(2, volts);
        assert(!sample());
    }
    g.put(2, 5760);
    g.put(4, 101 * 256);
    assert(!sample());
    g.put(4, 100 * 256 + 255);
    g.put(0x0e, 0);
    assert(sample() && r.full && r.external && !r.charging && r.millivolts == 5400);
    assert(r.remaining == 4800 && r.maximum == 4800);
    g.put(2, 14720);
    g.put(4, 49 * 256 + 128);
    g.put(0x0e, 0x8000);
    assert(sample() && !r.full && !r.external && !r.charging && r.millivolts == 13800);
    assert(r.milliamps == -5240 && r.remaining == 2376);
    g.put(0x0e, 64);
    assert(sample() && !r.external && !r.charging); // current near zero
    g.put(0x0e, 0x7fff);
    g.put(4, 0);
    assert(sample() && r.external && r.charging && !r.full && r.milliamps == 5240 && !r.remaining);

    g.put(2, 0x371c);
    g.put(4, 0x6400);
    // 190 raw counts round to 30 mA, 191 round to 31 mA.
    for (int raw : {-191, -190, -7, -1, 0, 1, 190, 191}) {
        r = {};
        g.put(0x0e, uint16_t(raw));
        assert(sample());
        assert(r.external == (raw >= -190) && r.charging == (raw > 190));
        assert(r.full == (raw >= -190 && raw <= 190));
    }
    // A partial pack retains the previous near-zero policy, even just below 100%.
    r = {};
    g.put(4, 0x63ff);
    g.put(0x0e, 0xfff9);
    assert(sample() && !r.external && !r.full && !r.charging);
}

std::string scenario;
char supply_object, provider_object;
IOService *const source = reinterpret_cast<IOService *>(&supply_object);
IOService *const provider = reinterpret_cast<IOService *>(&provider_object);
IOThreadFunc worker;
unsigned intervals, updates, created, registered, released, exited, flagged;
unsigned calendar = 1000000;
constexpr unsigned low_percent[] = {10, 9, 2, 0};
std::map<std::string, int> properties;
} // namespace

bool mbox::get_board_rev(uint32_t *rev) noexcept {
    *rev = scenario == "not-cm5" ? 0xd04170 : 0xd04180;
    return true;
}
bool header::read_i2c1(uint8_t address, uint8_t reg, uint8_t *out, unsigned count) noexcept {
    return gauge.read(address, reg, out, count);
}

extern "C" {
void *kpi_IOCreateThread(IOThreadFunc fn, void *arg) {
    assert(!worker && fn && !arg);
    worker = fn;
    return source;
}
void kpi_IOExitThread() { ++exited; }
bool kpi_IOPMRootDomainGetWillShutdown() {
    if (scenario == "plateau") return intervals >= std::size(plateau);
    if (scenario == "low") return intervals >= std::size(low_percent);
    if (scenario == "wake") return intervals >= 4;
    if (scenario == "partial") return intervals >= 3;
    return scenario == "shutdown" || (scenario == "mid-read" && gauge.requests) ||
           intervals >= (scenario == "stale" ? 5u : 21u);
}
void kpi_IOSleep(unsigned ms) {
    const bool retry = scenario == "no-gauge" || (scenario == "stale" && intervals >= 1 && intervals <= 3) ||
                       (scenario == "partial" && intervals == 1);
    assert(ms == (retry ? 30000u : 3000u));
    calendar += ms / 1000;
    ++intervals;
    if (scenario == "plateau" && intervals < std::size(plateau)) gauge.put(0x0e, plateau[intervals].raw);
    if (scenario == "low" && intervals < std::size(low_percent)) gauge.put(4, low_percent[intervals] * 256);
    if (scenario == "wake") {
        if (intervals == 1) calendar += 67; // timer suspended, wall clock advances
        if (intervals == 2) calendar -= 120; // setting the clock back cannot stall reporting
    }
    if (scenario == "partial") {
        if (intervals == 2) assert(updates == 1 && properties["ExternalConnected"]);
        gauge.fail = intervals == 1 ? 2 : -1;
        gauge.put(0x0e, 0xf000);
    }
    if (scenario == "stale") {
        gauge.fail = intervals < 4 ? 0x0e : -1;
        gauge.put(0x0e, 0xf000);
        if (intervals == 4) assert(flagged && updates == 1 && properties["IsCharging"]);
    }
}
IOService *kpi_IOService_getResourceService() { return provider; }
IOService *kpi_IOPMPowerSource_powerSource() { ++created; return source; }
void kpi_OSObject_release(const OSObject *object) {
    assert(object == reinterpret_cast<OSObject *>(source));
    ++released;
}
bool kpi_IOService_attach(IOService *s, IOService *p) {
    assert(s == source && p == provider && created == 1);
    return scenario != "attach-failed";
}
void kpi_IOService_registerService(IOService *s, uint32_t options) {
    assert(s == source && !options && updates == 1);
    ++registered;
}
void kpi_clock_get_calendar_microtime(unsigned long *s, unsigned *us) { *s = calendar; *us = 0; }
bool kpi_IORegistryEntry_setPropU64(void *self, const char *name, uint64_t value, unsigned bits) {
    assert(self == source && bits == 32);
    properties[name] = int32_t(value);
    return true;
}
bool kpi_IORegistryEntry_setPropBool(void *self, const char *name, bool value) {
    assert(self == source);
    if (!strcmp(name, "OneUpGaugeStale") && value) ++flagged;
    properties[name] = value;
    return true;
}
#define SETTER(key, type) void kpi_IOPMPowerSource_set##key(IOService *s, type v) { \
    assert(s == source); properties[#key] = v; \
}
SETTER(BatteryInstalled, bool)
SETTER(ExternalConnected, bool)
SETTER(ExternalChargeCapable, bool)
SETTER(IsCharging, bool)
SETTER(MaxCapacity, unsigned)
SETTER(CurrentCapacity, unsigned)
SETTER(TimeRemaining, int)
SETTER(Voltage, unsigned)
SETTER(Amperage, int)
SETTER(CycleCount, unsigned)
#undef SETTER
void kpi_IOPMPowerSource_updateStatus(IOService *s) {
    assert(s == source && properties["BatteryInstalled"]);
    const bool test_full = scenario == "plateau";
    const int capacity = scenario == "low" ? int((low_percent[intervals] * 4320 + 50) / 100) : 2160;
    assert(properties["CurrentCapacity"] == (test_full ? 4800 : capacity));
    assert(properties["MaxCapacity"] == (test_full ? 4800 : 4320));
    assert(properties["AppleRawCurrentCapacity"] == properties["CurrentCapacity"]);
    assert(properties["AppleRawMaxCapacity"] == properties["MaxCapacity"]);
    assert(properties["DesignCapacity"] == 4800 && properties["Voltage"] == (test_full ? 13226 : 12000));
    assert(properties["CycleCount"] == (test_full ? 65 : 3) && properties["TimeRemaining"] == -1);
    const bool charging = test_full ? plateau[intervals].charging : scenario != "low" &&
        !((scenario == "partial" || scenario == "stale") && intervals);
    const bool external = test_full ? plateau[intervals].external : charging;
    for (const auto *key : {"ExternalConnected", "AppleRawExternalConnected", "ExternalChargeCapable"})
        assert(properties.at(key) == external);
    assert(properties.at("IsCharging") == charging);
    assert(properties.at("FullyCharged") == (test_full && plateau[intervals].full));
    assert(properties["Amperage"] == (test_full ? plateau[intervals].ma : (charging ? 655 : -655)));
    assert(properties["InstantAmperage"] == properties["Amperage"]);
    assert(properties["FullPathUpdated"] == int(calendar));
    ++updates;
}
}

int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    if (scenario == "adapter-first") test_samples();
    const bool no_adapter = scenario == "no-adapter" || scenario == "attach-failed";
    if (scenario == "no-gauge") gauge.fail = 0;
    if (scenario == "low") {
        gauge.put(4, low_percent[0] * 256);
        gauge.put(0x0e, 0xf000);
    }
    if (scenario == "plateau") {
        gauge.bytes[0x0b] = 0x94;
        gauge.bytes[0xa6] = 100;
        gauge.put(2, 0x371c);
        gauge.put(4, 0x6400);
        gauge.put(0x0e, plateau[0].raw);
        gauge.put(0xa4, 0x0416);
    }
    if (scenario == "usb-first") {
        supply::oneup_found();
        assert(!worker);
        supply::adapter_ready(source);
    } else {
        supply::adapter_ready(no_adapter ? nullptr : source);
        assert(!worker);
        supply::oneup_found();
    }
    supply::oneup_found();
    assert(worker);
    worker(nullptr);
    assert(exited == 1 && created == no_adapter && registered == (scenario == "no-adapter"));
    assert(released == (scenario == "attach-failed"));
    if (scenario == "no-gauge" || scenario == "shutdown" || scenario == "not-cm5" ||
        scenario == "attach-failed" || scenario == "mid-read") {
        assert(!updates && properties.empty());
        if (scenario == "no-gauge") assert(gauge.requests == 3 && intervals == 2);
        if (scenario == "shutdown" || scenario == "not-cm5") assert(!gauge.requests);
    } else if (scenario == "stale") {
        assert(updates == 2 && flagged == 1 && !properties.at("OneUpGaugeStale"));
    } else if (scenario == "plateau") {
        // The second sample stays in the same near-zero band. No notification.
        assert(updates == 4 && !flagged && gauge.requests == 24);
    } else if (scenario == "low") {
        assert(updates == 4 && !flagged && gauge.requests == 20);
    } else if (scenario == "wake") {
        assert(updates == 3 && !flagged && gauge.requests == 16);
    } else if (scenario == "partial") {
        assert(updates == 2 && !flagged && !properties["ExternalConnected"]);
    } else {
        // 0, 30 and 60 s. Between updates only a two-byte current read.
        assert(updates == 3 && !flagged && gauge.requests == 3 * 5 + 2 * 9);
    }
}
