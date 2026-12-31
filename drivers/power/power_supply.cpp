#include "boot_device.hpp"
#include "power_supply.hpp"
#include "supply_tree.hpp"
#include "vma2_kpi.hpp"

extern "C" pectin::IOService *kpi_IOPMPowerSource_powerSource();

namespace pectin::supply {
namespace {
void put(OSDictionary *details, const char *key, OSObject *value) noexcept {
    if (!value) return;
    kpi_OSDictionary_setObject(details, key, value);
    kpi_OSObject_release(value);
}
} // namespace

// powerd reads AdapterDetails from Apple's IOPMPowerSource. Without a battery it takes nothing else from it, so
// the energy settings stay those of a desktop Mac.
static IOService *publish_adapter() noexcept {
    const auto &supply = bootdev::power_supply();
    if (!supply.current) return nullptr;
    auto *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/usb-c");
    auto *provider = entry ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService")) : nullptr;
    auto *source = provider ? kpi_IOPMPowerSource_powerSource() : nullptr;
    auto *details = source ? kpi_OSDictionary_withCapacity(6) : nullptr;
    if (!details) return nullptr;
    // Only what the supply said about itself. macOS leaves out the lines that are missing here.
    put(details, "Current", kpi_OSNumber_withNumber(supply.current, 32));
    if (supply.millivolts) {
        put(details, "Watts", kpi_OSNumber_withNumber(supply.watts(), 32));
        put(details, "AdapterVoltage", kpi_OSNumber_withNumber(supply.millivolts, 32));
        put(details, "FamilyCode", kpi_OSNumber_withNumber(0xe000400a, 32)); // kIOPSFamilyCodeUSBCPD in IOPM.h
    }
    if (supply.official) {
        put(details, "Manufacturer", kpi_OSString_withCString("Raspberry Pi"));
        put(details, "Name", kpi_OSString_withCString("Raspberry Pi 27W USB-C Power Supply"));
    }
    kpi_IORegistryEntry_setPropObj(source, "AdapterDetails", reinterpret_cast<OSObject *>(details));
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(details));
    // What the bootloader passed on, to compare a supply with the USB PD specification.
    const auto raw = [&](const char *key, const uint8_t *bytes, uint32_t size) {
        auto *data = size ? reinterpret_cast<OSObject *>(kpi_OSData_withBytes(bytes, size)) : nullptr;
        if (!data) return;
        kpi_IORegistryEntry_setPropObj(source, key, data);
        kpi_OSObject_release(data);
    };
    raw("Pi5PowerDataObjects", supply.objects.bytes, supply.objects.size);
    raw("Pi5PowerSupplyID", supply.id.bytes, supply.id.size);
    kpi_IORegistryEntry_setPropBool(source, "BatteryInstalled", false);
    kpi_IORegistryEntry_setPropBool(source, "ExternalConnected", true);
    if (!kpi_IOService_attach(source, provider)) return nullptr;
    kpi_IOService_registerService(source, 0);
    return source;
}

void publish() noexcept {
    // BSD can repeat a successful root search. Keep the one service powerd
    // matched and the battery worker's source stable across those retries.
    static bool published;
    if (__atomic_exchange_n(&published, true, __ATOMIC_RELAXED)) return;
    adapter_ready(publish_adapter());
}
} // namespace pectin::supply
