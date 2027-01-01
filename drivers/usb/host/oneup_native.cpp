// ONE UP built-in trackpad. Keep all HID registration and event delivery
// off the USB controller gate. The one embedded adapter lives for this boot.
#include "oneup_native.hpp"
#include "oneup_features.hpp"
#include "oneup_queue.hpp"
#include "power_supply.hpp"
#include "vma2_kpi.hpp"

namespace pectin::usb::oneup {
namespace {

extern "C" {
extern const uint64_t kpi_vtable_IOHIDDevice[];
extern const OSMetaClass kpi_gMetaClass_IOHIDDevice;
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
void kpi_IOHIDDevice_ctor(void *, const OSMetaClass *);
bool kpi_IOHIDDevice_init(void *, OSDictionary *);
bool kpi_IOHIDDevice_start(void *, IOService *);
IOReturn kpi_IOHIDDevice_handleReport(void *, IOMemoryDescriptor *, uint32_t, uint32_t);
void kpi_IOBufferMemoryDescriptor_setLength(IOBufferMemoryDescriptor *, size_t);
}

constexpr char class_name[] = "PectinOneUpTrackpad";
constexpr char family_name[] = "com.apple.iokit.IOHIDFamily";
struct Bridge {
    CustomMetaClass meta;
    IOService *device;
    IOBufferMemoryDescriptor *buffer;
    uint8_t *bytes;
    IOLock *lock;
    Queue queue;
    uint8_t selected;
    bool started, negotiated, attempted;
};
Bridge g;

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void keep(void *) noexcept {}
const OSMetaClass *meta(const void *) noexcept { return g.meta.as_meta(); }
OSObject *transport(const void *) noexcept { return kpi_OSString_withCString("USB"); }
OSObject *manufacturer(const void *) noexcept { return kpi_OSString_withCString("Argon ONE UP"); }
OSObject *product(const void *) noexcept { return kpi_OSString_withCString("ONE UP Trackpad"); }
template<unsigned Value>
OSObject *number(const void *) noexcept { return kpi_OSNumber_withNumber(Value, 32); }

IOReturn describe(const void *, IOMemoryDescriptor **result) noexcept {
    if (!result) return kIOReturnBadArgument;
    *result = nullptr;
    auto *mem = kpi_IOBufferMemoryDescriptor_withOptions(kIODirectionInOut, sizeof descriptor, 1);
    if (!mem) return kIOReturnNoMemory;
    auto *dst = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(mem);
    if (!dst) {
        kpi_OSObject_release(reinterpret_cast<OSObject *>(mem));
        return kIOReturnNoMemory;
    }
    mem_copy(dst, descriptor, sizeof descriptor);
    kpi_IOBufferMemoryDescriptor_setLength(mem, sizeof descriptor);
    *result = reinterpret_cast<IOMemoryDescriptor *>(mem);
    return kIOReturnSuccess;
}

// Only the virtual feature protocol is handled here. There are no control
// transfers to the physical composite device or writes to keyboard LEDs.
IOReturn set_report(void *, IOMemoryDescriptor *md, uint32_t, uint32_t options) noexcept {
    const uint8_t id = options & 255;
    if (!md) return kIOReturnBadArgument;
    if (id == 1) {
        uint8_t b[2]{};
        const auto n = kpi_IOMemoryDescriptor_readBytes(md, 0, b, sizeof b);
        if (!n || (b[0] == 1 && n != 2)) return kIOReturnBadArgument;
        __atomic_store_n(&g.selected, b[b[0] == 1], __ATOMIC_RELEASE);
    } else if (id == 2) {
        __atomic_store_n(&g.negotiated, true, __ATOMIC_RELEASE);
    }
    return kIOReturnSuccess;
}

IOReturn get_report(void *, IOMemoryDescriptor *md, uint32_t, uint32_t options) noexcept {
    if (!md) return kIOReturnBadArgument;
    const uint8_t id = options & 255;
    Features data;
    if (!data.get(id, __atomic_load_n(&g.selected, __ATOMIC_ACQUIRE))) return kIOReturnUnsupported;
    const auto length = kpi_IOMemoryDescriptor_getLength(md);
    const auto n = length < data.size ? length : data.size;
    if (!n || kpi_IOMemoryDescriptor_writeBytes(md, 0, data.bytes, n) != n) return kIOReturnBadArgument;
    if (n == data.size && (id == 0xdb || id == 0xd9 || id == 0xd1 || id == 0xc8))
        __atomic_store_n(&g.negotiated, true, __ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

bool publish() noexcept {
    if (kpi_OSKextLoadKextWithIdentifier(family_name) != 0) return false;
    const auto *parent = &kpi_gMetaClass_IOHIDDevice;
    const uint32_t base = kpi_OSMetaClass_getClassSize(parent);
    if (!base || base > 0x2000) return false;
    const uint32_t size = (base + 15u) & ~15u;
    auto *resources = kpi_IOService_getResourceService();
    if (!resources) return false;
    auto *module = kpi_OSMetaClass_preModLoad(family_name);
    if (!module) return false;
    const bool registered = g.meta.init(class_name, parent, size, no_factory);
    if (kpi_OSMetaClass_postModLoad(module) || !registered) return false;
    auto *v = clone_vtable(kpi_vtable_IOHIDDevice, kpi::kVtableSlotsIOHIDDevice);
    if (!v) return false;
    set_vslot(v, kpi::kSlotDtorD1, keep);
    set_vslot(v, kpi::kSlotDtorD0, keep);
    set_vslot(v, kpi::kSlotGetMetaClass, meta);
    set_vslot(v, kpi::kSlotPadTransport, transport);
    set_vslot(v, kpi::kSlotPadManufacturer, manufacturer);
    set_vslot(v, kpi::kSlotPadProduct, product);
    set_vslot(v, kpi::kSlotPadVendorID, number<parser_vendor>);
    set_vslot(v, kpi::kSlotPadProductID, number<parser_product>);
    set_vslot(v, kpi::kSlotPadVersion, number<0x0804>);
    set_vslot(v, kpi::kSlotPadUsage, number<2>);
    set_vslot(v, kpi::kSlotPadUsagePage, number<1>);
    set_vslot(v, kpi::kSlotPadDescriptor, describe);
    set_vslot(v, kpi::kSlotPadGetReport, get_report);
    set_vslot(v, kpi::kSlotPadSetReport, set_report);
    set_vslot(v, kpi::kSlotPadLocation, number<0x06008200>);
    set_vslot(v, kpi::kSlotPadInterval, number<8000>);

    g.buffer = kpi_IOBufferMemoryDescriptor_withOptions(kIODirectionInOut, Report::capacity, 1);
    if (!g.buffer) return false;
    g.bytes = static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(g.buffer));
    if (!g.bytes) return false;
    auto *device = static_cast<IOService *>(kpi_IOMallocData(size));
    if (!device) return false;
    mem_zero(device, size);
    kpi_IOHIDDevice_ctor(device, g.meta.as_meta());
    install_vptr(device, v);
    kpi_OSMetaClass_instanceConstructed(g.meta.as_meta());
    if (!kpi_IOHIDDevice_init(device, nullptr)) return false;
    g.device = device;
    kpi_IORegistryEntry_setName(device, class_name, nullptr);
    kpi_IORegistryEntry_setPropStr(device, "IOClass", class_name);
    kpi_IORegistryEntry_setPropBool(device, "Built-In", true);
    kpi_IORegistryEntry_setPropStr(device, "OneUpSource", "AMIRA 6080:8061 USB port 6 endpoint 82");
    kpi_IORegistryEntry_setPropBool(device, "OneUpReportDelivered", false);
    // IOHIDDevice::start parses the descriptor, creates IOHIDInterface and
    // registers the service. No second registration, no USB device reset.
    return kpi_IOService_attach(device, resources) && kpi_IOHIDDevice_start(device, resources);
}

Sample receive(uint64_t deadline, bool &timer) noexcept {
    kpi_IOLockLock(g.lock);
    while (!g.queue.count) {
        if (!deadline) {
            kpi_IOLockSleep(g.lock, &g.queue, 0);
        } else {
            const uint64_t now = now_usec();
            if (now >= deadline) {
                kpi_IOLockUnlock(g.lock);
                timer = true;
                return {now, {}};
            }
            uint64_t until = 0;
            kpi_nanoseconds_to_absolutetime(deadline * 1000, &until);
            kpi_IOLockSleepDeadline(g.lock, &g.queue, until, 0);
        }
    }
    const auto item = g.queue.pop();
    kpi_IOLockUnlock(g.lock);
    return item;
}

void worker(void *) noexcept {
    if (!publish()) {
        klog("[pectin:oneup] HID registration failed, keeping relative pointer\n");
        kpi_IOExitThread();
        return;
    }
    __atomic_store_n(&g.started, true, __ATOMIC_RELEASE);
    klog("[pectin:oneup] registered %s\n", class_name);
    Stream stream{};
#if PECTIN_ONEUP_IMMEDIATE_DRAG
    stream.immediate_drag = true;
#endif
    bool delivered = false;
    for (;;) {
        bool timer = false;
        const auto item = receive(stream.deadline, timer);
        if (kpi_IOPMRootDomainGetWillShutdown()) break;
        IOReturn result = kIOReturnSuccess;
        stream.accept(item, [&](const Report &report) {
            if (result != kIOReturnSuccess) return;
            mem_copy(g.bytes, report.data, report.size);
            kpi_IOBufferMemoryDescriptor_setLength(g.buffer, report.size);
            auto *md = reinterpret_cast<IOMemoryDescriptor *>(g.buffer);
            result = kpi_IOHIDDevice_handleReport(g.device, md, 0, 0);
            if (!result && !delivered) {
                delivered = true;
                kpi_IORegistryEntry_setPropBool(g.device, "OneUpReportDelivered", true);
            }
        }, timer);
        if (result != kIOReturnSuccess) {
            kpi_IORegistryEntry_setPropU64(g.device, "OneUpHIDError", uint32_t(result), 32);
            break;
        }
    }
    __atomic_store_n(&g.started, false, __ATOMIC_RELEASE);
    kpi_IOExitThread();
}

void enqueue(const uint8_t *packet, uint64_t us) noexcept {
    kpi_IOLockLock(g.lock);
    const bool wake = !g.queue.count;
    g.queue.push(packet, us);
    if (wake) kpi_IOLockWakeup(g.lock, &g.queue, true);
    kpi_IOLockUnlock(g.lock);
}

} // namespace

void attach() noexcept {
    if (g.attempted) return;
    g.attempted = true;
    supply::oneup_found();
    g.lock = kpi_IOLockAlloc();
    if (g.lock && !kpi_IOCreateThread(worker, nullptr)) {
        kpi_IOLockFree(g.lock);
        g.lock = nullptr;
    }
}
void cancel() noexcept {
    if (__atomic_load_n(&g.started, __ATOMIC_ACQUIRE)) enqueue(nullptr, now_usec());
}
bool forward(const uint8_t *report, unsigned size, uint64_t us) noexcept {
    if (size != input_bytes || report[0] != 9 ||
        !__atomic_load_n(&g.started, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&g.negotiated, __ATOMIC_ACQUIRE)) return false;
    enqueue(report, us);
    return true;
}

} // namespace pectin::usb::oneup
