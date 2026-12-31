#pragma once
#include <stdint.h>

// Argon ONE UP CW2217. The hardware references in docs/oneup-battery.md
// describe the sense resistor, pack rating, register addresses and units.
namespace pectin::supply::oneup {
constexpr unsigned design_mah = 4800;
constexpr uint8_t address = 0x64;
constexpr unsigned sample_seconds = 30;
constexpr unsigned check_seconds = 3;
constexpr int idle_ma = 30;

constexpr bool cm5(uint32_t revision) noexcept {
    const unsigned model = (revision >> 4) & 255;
    return model == 0x18 || model == 0x1a;
}

struct Reading {
    unsigned remaining, maximum, millivolts, cycles;
    int milliamps;
    bool external, charging, full;
};

constexpr unsigned word(const uint8_t *p) noexcept { return (unsigned(p[0]) << 8) | p[1]; }

constexpr int milliamps(int16_t raw) noexcept {
    const int scaled = int(raw) * 5240; // 10 milliohm shunt
    // Divide by 2^15, rounding ties away from zero. C++20 defines
    // arithmetic right shift for negative inputs.
    return (scaled + 16384 - (scaled < 0)) >> 15;
}

// Each read sends only the one-byte register index before the repeated
// start. No programming, reset or controller policy. Reject a partial scan
// before replacing *any* of the last good sample.
template<class Read>
[[gnu::always_inline]] inline bool sample(Read read, Reading &out) noexcept {
    uint8_t chip, profile, status[4], cell[4], current[2];
    if (!read(address, 0x00, &chip, 1) || chip != 0xa0 ||
        !read(address, 0x0b, &profile, 1) || !(profile & 0x80) ||
        !read(address, 0xa4, status, 4) || !(status[3] & 0x0c) ||
        !read(address, 0x02, cell, 4) || !read(address, 0x0e, current, 2)) return false;
    const unsigned soh = status[2], voltage = word(cell) & 0x3fff, soc = word(cell + 2);
    // 0.3125 mV per cell count. The gauge may momentarily report 100.xx%.
    if (!soh || soh > 100 || voltage < 5760 || voltage > 14720 || soc >= 101 * 256) return false;
    const unsigned maximum = design_mah * soh / 100;
    const unsigned remaining = (maximum * (soc > 25600 ? 25600 : soc) + 12800) / 25600;
    const int16_t raw = int16_t(word(current));
    const int ma = milliamps(raw);
    // At 100% the charger can power the running laptop while the gauge
    // reads a few mA below zero, including on the very first sample.
    const bool charging = ma > idle_ma;
    const bool full = soc >= 25600 && ma >= -idle_ma && !charging;
    const bool external = charging || full || (ma >= -idle_ma && (out.maximum ? out.external : raw >= 0));
    out = {remaining, maximum, (voltage * 15 + 8) / 16, word(status) / 16, ma,
           external, charging, full};
    return true;
}

} // namespace pectin::supply::oneup
