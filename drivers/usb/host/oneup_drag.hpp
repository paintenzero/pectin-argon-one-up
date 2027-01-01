#pragma once
#include "oneup_contacts.hpp"

namespace pectin::usb::oneup {

// A delivered tap cannot be withdrawn: the next switch press would count
// as the second click. Defer only small, still-undecided single contacts.
struct TapDrag {
    enum Phase : uint8_t { idle, first, armed, second, dragging, passthrough } phase{};
    static constexpr uint64_t gap_us = 220000, tap_us = 180000;
    struct Stroke {
        Contact origin{};
        uint64_t start{};
        bool near(const Contact &p, int radius) const noexcept {
            const int dx = int(p.x) - origin.x, dy = int(p.y) - origin.y;
            return dx * dx + dy * dy <= radius * radius;
        }
        template<class Send>
        void begin(Send send) const noexcept {
            Scan s{};
            s.count = 1;
            s.fingers[0] = origin;
            send(s, start);
        }
        template<class Send>
        void tap(uint64_t end, Send send) const noexcept {
            begin(send);
            // Supply a stationary move before Stop for the native tap classifier.
            if (end - start >= 16000) {
                Scan s{};
                s.count = 1;
                s.fingers[0] = origin;
                send(s, end - 8000);
            }
            send(Scan{}, end);
        }
    } initial{}, follow{};
    uint64_t lifted{};

    template<class Send>
    void expire(Send send) noexcept {
        if (phase == armed) initial.tap(lifted, send);
        phase = idle;
    }

    template<class Send>
    void apply(Scan scan, uint64_t now, bool single, Send send) noexcept {
        const auto &p = scan.fingers[0];
        if (scan.click || scan.count > 1 || !single) {
            if (phase == armed) expire(send);
            phase = passthrough;
        }
        if (!scan.count) {
            if (phase == armed) return;
            if (phase == first) {
                const auto duration = now - initial.start;
                if (duration >= 24000 && duration <= tap_us) {
                    lifted = now;
                    phase = armed;
                    return;
                }
                initial.begin(send);
            } else if (phase == second) {
                initial.tap(lifted, send);
                follow.tap(now, send);
                phase = idle;
                return;
            }
            phase = scan.click ? passthrough : idle;
            send(scan, now);
            return;
        }
        if (phase == armed) {
            if (initial.near(p, 138)) {
                follow = {p, now};
                phase = second;
                return;
            }
            expire(send);
        }
        if (phase == idle) {
            initial = {p, now};
            phase = first;
            return;
        }
        if (phase != passthrough) {
            const auto &stroke = phase == first ? initial : follow;
            if (p.id != stroke.origin.id) {
                phase = passthrough;
            } else if (phase != dragging) {
                if (now - stroke.start <= tap_us && stroke.near(p, 14)) return;
                stroke.begin(send);
                phase = phase == second ? dragging : passthrough;
            }
        }
        if (phase == dragging) scan.click = true;
        send(scan, now);
    }
};

} // namespace pectin::usb::oneup
