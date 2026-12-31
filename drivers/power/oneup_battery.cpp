#include "oneup_battery.hpp"
#include "power_supply.hpp"
#include "header.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

namespace pectin::supply {
namespace {
extern "C" {
IOService *kpi_IOPMPowerSource_powerSource();
void kpi_IOPMPowerSource_setBatteryInstalled(IOService *, bool);
void kpi_IOPMPowerSource_setExternalConnected(IOService *, bool);
void kpi_IOPMPowerSource_setExternalChargeCapable(IOService *, bool);
void kpi_IOPMPowerSource_setIsCharging(IOService *, bool);
void kpi_IOPMPowerSource_setMaxCapacity(IOService *, unsigned);
void kpi_IOPMPowerSource_setCurrentCapacity(IOService *, unsigned);
void kpi_IOPMPowerSource_setTimeRemaining(IOService *, int);
void kpi_IOPMPowerSource_setVoltage(IOService *, unsigned);
void kpi_IOPMPowerSource_setAmperage(IOService *, int);
void kpi_IOPMPowerSource_setCycleCount(IOService *, unsigned);
void kpi_IOPMPowerSource_updateStatus(IOService *);
// LP64 kern/clock.h defines clock_sec_t as unsigned long and clock_usec_t as unsigned int.
void kpi_clock_get_calendar_microtime(unsigned long *, unsigned *);
}

IOService *adapter;
unsigned ready;

uint32_t calendar_seconds() noexcept {
    unsigned long seconds;
    unsigned micros;
    kpi_clock_get_calendar_microtime(&seconds, &micros);
    return uint32_t(seconds);
}

uint32_t update(IOService *source, const oneup::Reading &r) noexcept {
    // All reads have released the GPIO lock. Publish the entire snapshot
    // before notifying powerd via IOPMPowerSource::updateStatus.
    kpi_IOPMPowerSource_setMaxCapacity(source, r.maximum);
    kpi_IOPMPowerSource_setCurrentCapacity(source, r.remaining);
    kpi_IOPMPowerSource_setVoltage(source, r.millivolts);
    kpi_IOPMPowerSource_setAmperage(source, r.milliamps);
    kpi_IOPMPowerSource_setCycleCount(source, r.cycles);
    kpi_IOPMPowerSource_setTimeRemaining(source, -1); // no measured time estimate
    kpi_IOPMPowerSource_setExternalConnected(source, r.external);
    kpi_IOPMPowerSource_setExternalChargeCapable(source, r.external);
    kpi_IOPMPowerSource_setIsCharging(source, r.charging);
    kpi_IOPMPowerSource_setBatteryInstalled(source, true);
    kpi_IORegistryEntry_setPropBool(source, "AppleRawExternalConnected", r.external);
    kpi_IORegistryEntry_setPropBool(source, "FullyCharged", r.full);
    kpi_IORegistryEntry_setPropU64(source, "DesignCapacity", oneup::design_mah, 32);
    kpi_IORegistryEntry_setPropU64(source, "AppleRawMaxCapacity", r.maximum, 32);
    kpi_IORegistryEntry_setPropU64(source, "AppleRawCurrentCapacity", r.remaining, 32);
    kpi_IORegistryEntry_setPropU64(source, "InstantAmperage", uint32_t(r.milliamps), 32);
    const auto now = calendar_seconds();
    kpi_IORegistryEntry_setPropU64(source, "FullPathUpdated", now, 32);
    kpi_IOPMPowerSource_updateStatus(source);
    return now;
}

// Between validated snapshots, check just the signed current. A transition
// requests a complete new sample, never a partial power-source update.
void wait_for_change(const oneup::Reading &r, uint32_t last) noexcept {
    for (unsigned elapsed = oneup::check_seconds; ; elapsed += oneup::check_seconds) {
        kpi_IOSleep(1000 * oneup::check_seconds);
        if (elapsed >= oneup::sample_seconds || kpi_IOPMRootDomainGetWillShutdown()) return;
        // A long system sleep can elapse during one timer tick.
        if ((!r.external && 10 * r.remaining <= r.maximum) ||
            calendar_seconds() - last >= oneup::sample_seconds) return;
        uint8_t bytes[2];
        if (!header::read_i2c1(oneup::address, 0x0e, bytes, 2)) return;
        const int ma = oneup::milliamps(int16_t(oneup::word(bytes)));
        if ((ma > oneup::idle_ma) != (r.milliamps > oneup::idle_ma) ||
            (ma < -oneup::idle_ma) != (r.milliamps < -oneup::idle_ma)) return;
    }
}

void monitor(void *) noexcept {
    uint32_t revision;
    if (mbox::get_board_rev(&revision) && oneup::cm5(revision)) {
        IOService *source = adapter;
        oneup::Reading r{};
        unsigned misses = 0;
        while (!kpi_IOPMRootDomainGetWillShutdown()) {
            const bool valid = oneup::sample(header::read_i2c1, r);
            if (kpi_IOPMRootDomainGetWillShutdown()) break;
            if (valid) {
                // Reuse the adapter even if powerd has already matched it.
                // Some firmware trees contain no supply rating.
                const bool create = !source;
                if (create) {
                    auto *provider = kpi_IOService_getResourceService();
                    source = provider ? kpi_IOPMPowerSource_powerSource() : nullptr;
                    if (!source) break;
                    if (!kpi_IOService_attach(source, provider)) {
                        kpi_OSObject_release(reinterpret_cast<OSObject *>(source));
                        break;
                    }
                }
                if (misses) kpi_IORegistryEntry_setPropBool(source, "OneUpGaugeStale", false);
                const auto last = update(source, r);
                if (create) kpi_IOService_registerService(source, 0);
                misses = 0;
                wait_for_change(r, last);
            } else {
                if (++misses == 3) {
                    if (!r.maximum) break; // absent or unready gauge, keep the desktop source alone
                    kpi_IORegistryEntry_setPropBool(source, "OneUpGaugeStale", true);
                }
                kpi_IOSleep(1000 * oneup::sample_seconds);
            }
        }
    }
    kpi_IOExitThread();
}

// The boot thread and USB work loop can arrive in either order. The ONE UP
// match is scoped to the AMIRA precision interface, not every CM5 or I2C bus.
void signal(unsigned bit) noexcept {
    if (__atomic_fetch_or(&ready, bit, __ATOMIC_ACQ_REL) == (3u ^ bit))
        (void)kpi_IOCreateThread(monitor, nullptr);
}
} // namespace

void adapter_ready(IOService *source) noexcept {
    adapter = source;
    signal(1);
}
void oneup_found() noexcept { signal(2); }

} // namespace pectin::supply
