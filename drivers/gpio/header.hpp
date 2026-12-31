#pragma once
#include <stdint.h>
namespace pectin::header {
void prepare() noexcept;
void start() noexcept;
// Kernel clients use the same I2C1 mutex and interrupt path as user clients.
bool read_i2c1(uint8_t address, uint8_t reg, uint8_t *bytes, unsigned count) noexcept;
}
