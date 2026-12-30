#pragma once
#include <stdint.h>

namespace pectin::usb::oneup {

// Called only from the USB work loop, for the matching AMIRA pipe.
void attach() noexcept;
void cancel() noexcept;
bool forward(const uint8_t *report, unsigned size, uint64_t us) noexcept;

} // namespace pectin::usb::oneup
