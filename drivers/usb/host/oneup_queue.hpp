#pragma once
#include "oneup_drag.hpp"

namespace pectin::usb::oneup {

// No references to a pipe or DMA buffer survive the USB completion. The
// caller serializes the queue. An all-zero report is a private cancellation.
struct Sample {
    uint64_t time_us;
    uint8_t packet[input_bytes];
};

struct Queue {
    static constexpr unsigned capacity = 32;
    Sample samples[capacity];
    unsigned first, count;

    void push(const uint8_t *packet, uint64_t us) noexcept {
        if (!packet || count == capacity) {
            first = 0;
            count = 1;
            samples[0] = {us, {}};
        }
        if (!packet) return;
        auto &item = samples[(first + count++) % capacity];
        item.time_us = us;
        for (unsigned i = 0; i < input_bytes; ++i) item.packet[i] = packet[i];
    }
    Sample pop() noexcept {
        auto &item = samples[first];
        first = (first + 1) % capacity;
        --count;
        const Sample copy = item;
        item = {};
        return copy;
    }
};

// A missing continuation or unplug must never leave a button held. Use a
// single absolute deadline per complete scan, so malformed traffic cannot
// postpone release indefinitely. No timer is armed when the device is idle.
struct Stream {
    static constexpr uint64_t timeout_us = 1000000;
    Decoder decoder{};
    TapDrag drag{};
    bool immediate_drag{};
    Tracker tracker{};
    uint64_t deadline{};

    template<class Emit>
    void accept(const Sample &sample, Emit emit, bool timer = false) noexcept {
        auto send = [&](const Scan &scan, uint64_t when) { tracker.deliver(scan, when, emit); };
        // A queue cancellation must discard a pending tap, never click it.
        if (immediate_drag && drag.phase == TapDrag::armed && (timer || sample.packet[0]) &&
            sample.time_us >= deadline) {
            drag.expire(send);
            deadline = 0;
        }
        if (!sample.packet[0] || (deadline && sample.time_us >= deadline)) {
            decoder.reset();
            drag = {};
            tracker.deliver({}, sample.time_us, emit);
            deadline = 0;
        }
        if (!sample.packet[0]) return;
        if (decoder.push(sample.packet, input_bytes, sample.time_us)) {
            Scan scan = decoder.frame;
            if (immediate_drag) {
                // Reject mixed scans even when the decoder filtered a palm.
                const bool single = !(decoder.seen & (decoder.seen - 1)) &&
                                    (!(sample.packet[1] & 1) || (sample.packet[1] & 2));
                drag.apply(scan, sample.time_us, single, send);
            } else {
                send(scan, sample.time_us);
            }
            deadline = (scan.count || scan.click) ? sample.time_us + timeout_us : 0;
            if (drag.phase == TapDrag::armed) deadline = drag.lifted + TapDrag::gap_us;
        } else if (decoder.left && !deadline) {
            deadline = sample.time_us + timeout_us;
        }
    }
};

} // namespace pectin::usb::oneup
