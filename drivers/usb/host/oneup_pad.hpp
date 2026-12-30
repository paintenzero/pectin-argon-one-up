#pragma once
#include <stdint.h>

namespace pectin::usb::host {

// The AMIRA 6080:8061 advertises both reports on its second interface. This
// revision sends packed digitizer contacts even after selecting mouse mode.
// Change just those completions into the relative report it already describes.
// State belongs to the pipe and is used only on the controller's work loop.
struct OneUpPad {
    static constexpr unsigned input_size = 8, mouse_size = 6;
    bool enabled{}, active{};
    uint8_t count{}, id{}, remaining{}, buttons{};
    uint16_t x{}, y{}, scan{};
    uint64_t last{};
    int wheel{}, pan{};

    static constexpr bool matches(uint64_t vendor, uint64_t product, uint8_t port,
                                  uint8_t endpoint, unsigned packet) noexcept {
        return vendor == 0x6080 && product == 0x8061 && port == 6 && endpoint == 0x82 && packet == input_size;
    }
    static constexpr uint8_t delta(int n) noexcept {
        return static_cast<uint8_t>(n < -127 ? -127 : n > 127 ? 127 : n);
    }
    static uint8_t scroll(int &residual, int motion) noexcept {
        // About 2.5 mm per wheel step, using the descriptor's physical scale.
        residual += motion;
        const int steps = residual / 36;
        residual -= steps * 36;
        return delta(steps);
    }
    void reset() noexcept {
        count = remaining = buttons = 0;
        wheel = pan = 0;
        last = 0;
    }
    bool translate(const uint8_t *in, unsigned size, uint64_t now, uint8_t (&out)[mouse_size]) noexcept {
        if (!enabled || size != input_size || in[0] != 9) return false;
        // Tip and confidence, two pad bits, four-bit contact id. Contact
        // count is in the first report of a scan only. Each slot contains
        // one pair of little-endian 12-bit absolute coordinates.
        const bool tip = in[1] & 1;
        const uint8_t finger = in[1] >> 4;
        const uint8_t contacts = in[2] & 7;
        const uint8_t pressed = in[2] >> 5;
        const uint16_t px = in[3] | (in[4] & 15) << 8;
        const uint16_t py = (in[4] >> 4) | in[5] << 4;
        const uint16_t stamp = in[6] | in[7] << 8;
        out[0] = 1;
        out[1] = pressed;
        out[2] = out[3] = out[4] = out[5] = 0;
        if (now - last > 150000) reset();
        if (!contacts && remaining && stamp == scan) {
            --remaining;
            out[1] = buttons;
            return true; // one motion per scan, even with multiple contacts
        }
        scan = stamp;
        remaining = contacts && contacts <= 5 ? contacts - 1 : 0;
        last = now;
        buttons = pressed;
        if (!tip || !(in[1] & 2) || !contacts || contacts > 2 || px > 1708 || py > 1088) {
            count = 0;
            wheel = pan = 0;
            return true;
        }
        const int dx = int(px) - x, dy = int(py) - y;
        const bool continuous = count == contacts && finger == id;
        x = px;
        y = py;
        id = finger;
        count = contacts;
        if (!continuous) {
            wheel = pan = 0;
        } else if (count == 1) {
            out[2] = delta(dx);
            out[3] = delta(dy);
        } else {
            out[4] = scroll(wheel, -dy);
            out[5] = scroll(pan, dx);
        }
        return true;
    }
};

} // namespace pectin::usb::host
