#pragma once
#include <stdint.h>

// The AMIRA USB interface is a hybrid Precision Touchpad. One 8-byte packet
// describes one contact. Only the first contact carries the count for a scan.
// All state is per-device, bounded and consumed by the trackpad worker.
namespace pectin::usb::oneup {

constexpr unsigned contacts_max = 5, input_bytes = 8;
constexpr uint16_t logical_x = 1708, logical_y = 1088;
constexpr uint16_t width_10um = 12400, height_10um = 7900;

struct Contact {
    uint16_t x, y;
    uint8_t id;
};

struct Scan {
    Contact fingers[contacts_max];
    uint16_t tick;
    uint8_t count;
    bool click;
    const Contact *find(unsigned id) const noexcept {
        for (unsigned i = 0; i < count; ++i)
            if (fingers[i].id == id) return &fingers[i];
        return nullptr;
    }
};

struct Decoder {
    Scan frame{};
    uint16_t seen{};
    uint8_t left{};
    uint64_t began{};

    void reset() noexcept { left = 0; seen = 0; frame = {}; }

    // True for a complete scan only. Don't let a late continuation move an
    // unrelated finger, even when the 16-bit scan timer has wrapped around.
    bool push(const uint8_t *bytes, unsigned size, uint64_t time_us) noexcept {
        if (size != input_bytes || bytes[0] != 9) return false;
        const unsigned n = bytes[2] & 7;
        const uint16_t stamp = bytes[6] | uint16_t(bytes[7]) << 8;
        const bool tip = bytes[1] & 1;
        if (n > contacts_max) { reset(); return false; }
        if (n) {
            reset();
            began = time_us;
            frame.tick = stamp;
            frame.click = bytes[2] & 0x20;
            left = static_cast<uint8_t>(n);
        } else if (!left) {
            if (tip) return false;
            reset(); // no contacts and no continuation, including a button-only update
            frame.tick = stamp;
            frame.click = bytes[2] & 0x20;
            return true;
        } else if (frame.tick != stamp || time_us - began > 80000) {
            reset();
            return false;
        }
        const uint8_t id = bytes[1] >> 4;
        const uint16_t bit = 1u << id;
        if (seen & bit) { reset(); return false; }
        seen |= bit;
        const bool confidence = bytes[1] & 2;
        if (tip && confidence) {
            const uint16_t x = bytes[3] | (bytes[4] & 15u) << 8;
            const uint16_t y = (bytes[4] >> 4) | uint16_t(bytes[5]) << 4;
            if (x > logical_x || y > logical_y) { reset(); return false; }
            frame.fingers[frame.count++] = {x, y, id};
        }
        return --left == 0;
    }
};

// The embedded Top Case parser consumes a report-2 pointer header and
// report-0x31 scan. Contact records are little-endian, nine bytes each.
// The format is compatible with the interfaces described in docs/oneup.md.
struct Report {
    static constexpr unsigned header = 12, record = 9;
    static constexpr unsigned capacity = header + 2 * contacts_max * record;
    uint8_t data[capacity]{};
    unsigned size{};

    void start(uint32_t ms, bool active, bool pressed) noexcept {
        size = header;
        data[0] = 2;
        data[1] = pressed;
        for (unsigned i = 2; i < 7; ++i) data[i] = 0;
        data[7] = 2 | unsigned(active);
        data[8] = 0x31;
        const uint32_t t = (ms << 3) | 4;
        for (unsigned i = 0; i != 3; ++i) data[9 + i] = uint8_t(t >> (8 * i));
    }

    enum Phase : uint8_t { inactive = 0, begin = 3, move = 4, end = 7 };
    void add(const Contact &finger, uint8_t slot, Phase phase) noexcept {
        if (size + record > capacity) return;
        // The compatible parser uses signed, centred coordinates with up
        // positive. Use all 12 bits of the AMIRA data without floating point.
        const int x = int((finger.x * 8134u + logical_x / 2) / logical_x) - 4067;
        const int y = 2603 - int((finger.y * 5206u + logical_y / 2) / logical_y);
        const uint32_t role = phase == inactive ? 0u : slot % 5u + 1u;
        const uint32_t bits = (uint32_t(x) & 8191) | ((uint32_t(y) & 8191) << 13) |
                              (role << 26) | (uint32_t(phase) << 29);
        auto *p = data + size;
        for (unsigned i = 0; i != 4; ++i) p[i] = uint8_t(bits >> (8 * i));
        // AMIRA has no force or contact ellipse. Model a light fingertip
        // for classification and pass through the real mechanical switch.
        const bool down = phase == begin || phase == move;
        p[4] = down ? 20 : 0;
        p[5] = down ? 18 : 0;
        p[6] = down ? 10 : 0;
        p[7] = down ? (data[1] ? 120 : 5) : 0;
        p[8] = uint8_t(0x80 | slot);
        size += record;
    }
};

struct Tracker {
    Scan previous{};
    uint8_t serial[contacts_max]{};
    uint32_t last_ms{};
    bool initialized{};

    uint32_t timestamp(uint64_t us) noexcept {
        uint32_t ms = static_cast<uint32_t>(us / 1000);
        if (initialized && static_cast<int32_t>(ms - last_ms) <= 0) ms = last_ms + 1;
        initialized = true;
        last_ms = ms;
        return ms;
    }
    bool down() const noexcept { return previous.count || previous.click; }

    // Assign persistent nonzero contact slots. An ID in a release record
    // is never recycled in that same frame, even on a five-finger change.
    template<class Emit>
    void deliver(const Scan &scan, uint64_t us, Emit emit) noexcept {
        if (scan.count > contacts_max) return;
        const bool active = scan.count || scan.click;
        if (!active && !down()) return;
        Report report;
        report.start(timestamp(us), active, scan.click);
        uint8_t next[contacts_max]{};
        unsigned occupied = 0;
        for (unsigned j = 0; j < previous.count; ++j) {
            occupied |= 1u << serial[j];
            if (!scan.find(previous.fingers[j].id))
                report.add(previous.fingers[j], serial[j], Report::end);
        }
        for (unsigned i = 0; i < scan.count; ++i) {
            const auto &contact = scan.fingers[i];
            const Contact *old = previous.find(contact.id);
            uint8_t slot = old ? serial[old - previous.fingers] : 1;
            if (!old) {
                while (occupied & (1u << slot)) ++slot;
                occupied |= 1u << slot;
            }
            next[i] = slot;
            report.add(contact, slot, old ? Report::move : Report::begin);
        }
        emit(report);
        if (!active && previous.count) {
            // End a complete gesture even if the physical pad falls silent
            // immediately after its last lift. No polling or synthetic taps.
            // Match the reference simulator: repeat the Stop report at +10 ms,
            // send the inactive record with that same timestamp, then an empty
            // report at +20 ms.
            const uint32_t ms_repeat = timestamp(us + 10000);
            report.start(ms_repeat, false, false);
            for (unsigned i = 0; i < previous.count; ++i)
                report.add(previous.fingers[i], serial[i], Report::end);
            emit(report);
            report.start(ms_repeat, false, false);
            for (unsigned i = 0; i < previous.count; ++i)
                report.add(previous.fingers[i], serial[i], Report::inactive);
            emit(report);
            report.start(timestamp(us + 20000), false, false);
            emit(report);
        }
        previous = scan;
        for (unsigned i = 0; i < contacts_max; ++i) serial[i] = next[i];
    }
};

} // namespace pectin::usb::oneup
