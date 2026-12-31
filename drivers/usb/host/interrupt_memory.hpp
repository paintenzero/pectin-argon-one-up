#pragma once
#include "dwc2_host.hpp"

namespace pectin::usb::host {

// The DWC2 can address only the bottom 4 GiB. Keep space for endpoint zero
// and small interrupt transfers from startup through late driver matching.
// Only the gated pipe open and close paths allocate and release these slots.
template<Type kind, unsigned size, unsigned slots> struct EndpointMemory {
    static constexpr unsigned bytes = size * slots, stride = size, count = slots;
    static_assert(slots && slots <= 32);
    uint32_t used = 0;

    // One-based handles leave zero for a pipe with its own DMA allocation.
    unsigned take(const Target &target) noexcept {
        if (target.type != kind || !target.valid() || target.memory_bytes() > stride) return 0;
        return claim(~0u);
    }
    static Memory slice(Memory page, unsigned slot) noexcept {
        return page.at((slot - 1) * stride);
    }
    void release(unsigned slot) noexcept {
        if (slot && slot <= count) used &= ~(1u << (slot - 1));
    }

protected:
    unsigned claim(uint32_t eligible) noexcept {
        const uint32_t available = eligible & ~used & (~0u >> (32 - count));
        if (!available) return 0;
        const unsigned bit = __builtin_ctz(available);
        used |= 1u << bit;
        return bit + 1;
    }
};
using InterruptMemory = EndpointMemory<Type::interrupt, 256, 16>;
using ControlMemory = EndpointMemory<Type::control, 4096, 8>;

// Firmware's new-style board revision. The CM5 host wiring and port
// suspend support do not depend on the amount of installed memory.
constexpr bool cm5_host(uint32_t revision) noexcept {
    const unsigned model = (revision >> 4) & 255;
    return (revision & (1u << 23)) && ((revision >> 12) & 15) == 4 && (model == 0x18 || model == 0x1a);
}

// UVC and USB Audio open their streaming endpoints long after the hub appears.
// The CM5 can have more memory than the 32-bit DWC2 can reach. Reserve one
// large video IN slot after four small ones, all on 4 KiB boundaries.
// Keep the handle stable when an alternate setting changes packet size.
struct IsochronousMemory : EndpointMemory<Type::isochronous, 4096, 5> {
    static constexpr Target widest{1, 1, true, Type::isochronous, Speed::high, 1024, 3, 1, 0, 0};
    static constexpr unsigned bytes = (count - 1) * stride + widest.memory_bytes();

    static constexpr bool needed(uint32_t revision) noexcept {
        // Above 4 GiB the normal allocator can return inaccessible pages.
        return cm5_host(revision) && ((revision >> 20) & 7) >= 5;
    }

    unsigned take(const Target &target) noexcept {
        if (target.type != Type::isochronous || target.speed == Speed::low || !target.valid()) return 0;
        constexpr unsigned large = 1u << (count - 1);
        const unsigned n = target.memory_bytes();
        if (n <= stride) return claim(large - 1);
        if (!target.in || n > widest.memory_bytes()) return 0;
        return claim(large);
    }
};
} // namespace pectin::usb::host
