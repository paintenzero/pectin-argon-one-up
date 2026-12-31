#pragma once

namespace pectin { struct IOService; }
namespace pectin::supply {
// Shows the rating of the power supply in System Information. Does nothing if the bootloader doesn't report it.
void publish() noexcept;
// Battery discovery needs both the power source and the ONE UP USB identity.
void adapter_ready(IOService *source) noexcept;
void oneup_found() noexcept;
}
