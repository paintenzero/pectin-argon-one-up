#pragma once
#include "dwc2_host.hpp"

namespace pectin::usb::host {

// The DWC2 can address only the bottom 4 GiB. Keep a page of small transfers
// available from controller startup through the later HID driver match.
// Only the gated pipe open and close paths allocate and release these slots.
struct InterruptMemory {
    static constexpr unsigned bytes = 4096, stride = 256, count = bytes / stride;
    uint32_t used = 0;

    // One-based handles leave zero for a pipe with its own DMA allocation.
    unsigned take(const Target &target) noexcept {
        if (target.type != Type::interrupt || !target.valid() || target.memory_bytes() > stride) return 0;
        for (unsigned i = 0; i < count; ++i) {
            if (used & (1u << i)) continue;
            used |= 1u << i;
            return i + 1;
        }
        return 0;
    }
    static Memory slice(Memory page, unsigned slot) noexcept {
        return page.at((slot - 1) * stride);
    }
    void release(unsigned slot) noexcept {
        if (slot && slot <= count) used &= ~(1u << (slot - 1));
    }
};
} // namespace pectin::usb::host
