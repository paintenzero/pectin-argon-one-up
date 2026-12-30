#pragma once
#include "oneup_contacts.hpp"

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
    Tracker tracker{};
    uint64_t deadline{};

    template<class Emit>
    void accept(const Sample &sample, Emit emit) noexcept {
        if (!sample.packet[0] || (deadline && sample.time_us >= deadline)) {
            decoder.reset();
            tracker.deliver({}, sample.time_us, emit);
            deadline = 0;
        }
        if (!sample.packet[0]) return;
        if (decoder.push(sample.packet, input_bytes, sample.time_us)) {
            tracker.deliver(decoder.frame, sample.time_us, emit);
            deadline = tracker.down() ? sample.time_us + timeout_us : 0;
        } else if (decoder.left && !deadline) {
            deadline = sample.time_us + timeout_us;
        }
    }
};

} // namespace pectin::usb::oneup
