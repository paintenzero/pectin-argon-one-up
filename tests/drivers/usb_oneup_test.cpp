#include "oneup_features.hpp"
#include "oneup_queue.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace pectin::usb::oneup;

namespace {
Sample sample(unsigned count, unsigned id, unsigned x, unsigned y, unsigned tick,
              unsigned flags = 3, bool button = false, uint64_t us = 10000) {
    return {us, {9, uint8_t((id << 4) | flags), uint8_t(count | (button ? 32 : 0)),
                 uint8_t(x), uint8_t((x >> 8) | (y << 4)), uint8_t(y >> 4), uint8_t(tick), uint8_t(tick >> 8)}};
}

uint32_t little(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24;
}
int coord(uint32_t n) { return int((n & 8191) ^ 4096) - 4096; }
unsigned phase(const Report &r, unsigned i = 0) { return r.data[15 + i * 9] >> 5; }
unsigned slot(const Report &r, unsigned i = 0) { return r.data[20 + i * 9] & 15; }
unsigned stamp(const Report &r) {
    return (unsigned(r.data[9]) | r.data[10] << 8 | r.data[11] << 16) >> 3;
}
void verify(const Report &r) {
    assert(r.size >= 12 && r.size <= Report::capacity && (r.size - 12) % 9 == 0);
    assert(r.data[0] == 2 && r.data[1] <= 1 && (r.data[7] & ~1) == 2 && r.data[8] == 0x31);
    assert((r.data[9] & 7) == 4);
    unsigned used = 0;
    for (unsigned i = 0; i < (r.size - 12) / 9; ++i) {
        const auto id = slot(r, i);
        const auto state = phase(r, i);
        assert(id && id <= 10 && !(used & (1u << id)));
        used |= 1u << id;
        assert(state == 0 || state == 3 || state == 4 || state == 7);
        const auto *p = r.data + 12 + i * 9;
        const int x = coord(little(p)), y = coord(little(p) >> 13);
        assert(x >= -4067 && x <= 4067 && y >= -2603 && y <= 2603);
        assert((p[8] & 0xf0) == 0x80);
        if (state == 0 || state == 7) assert(little(p + 4) == 0);
        else assert(p[7] == (r.data[1] ? 120 : 5));
    }
}

void decode() {
    Decoder d{};
    auto push = [&](Sample s) { return d.push(s.packet, sizeof s.packet, s.time_us); };
    assert(!d.push(nullptr, 0, 0));
    assert(!push({}));
    assert(!push(sample(6, 0, 1, 1, 9)));
    assert(!push(sample(1, 0, 1709, 0, 9)));
    assert(!push(sample(1, 0, 0, 1089, 9)));
    assert(!push(sample(2, 1, 200, 200, 65535)));
    assert(!push(sample(0, 2, 100, 100, 0)));
    assert(!d.left);
    assert(!push(sample(2, 1, 200, 200, 0)));
    assert(!push(sample(0, 1, 100, 100, 0))); // duplicate
    assert(!d.left);
    assert(!push(sample(2, 1, 10, 10, 99)));
    assert(!push(sample(0, 8, 20, 20, 99, 3, false, 91000)));
    assert(!push(sample(0, 9, 1, 0, 100))); // orphan continuation
    assert(!push(sample(3, 15, 123, 456, 0xffff, 3, true)));
    assert(!push(sample(0, 8, 1708, 1088, 0xffff)));
    assert(push(sample(0, 1, 2, 3, 0xffff, 1))); // palm
    assert(d.frame.count == 2 && d.frame.click && d.frame.tick == 65535);
    assert(d.frame.find(15)->x == 123 && d.frame.find(15)->y == 456);
    assert(d.frame.find(8)->x == logical_x && d.frame.find(8)->y == logical_y);
    assert(push(sample(1, 1, 0, 0, 0, 2)) && !d.frame.count && !d.frame.click);
    assert(push(sample(0, 0, 0, 0, 0, 0, true)) && !d.frame.count && d.frame.click);
}

void gestures() {
    std::vector<Report> out;
    Stream s{};
    auto accept = [&](Sample item) { s.accept(item, [&](const Report &r) { verify(r); out.push_back(r); }); };
    accept(sample(2, 15, 0, 0, 90));
    assert(out.empty());
    accept(sample(0, 0, 1708, 1088, 90));
    assert(out.size() == 1 && out[0].size == 30 && out[0].data[7] == 3);
    const auto *p = out[0].data + 12;
    assert(coord(little(p)) == -4067 && coord(little(p) >> 13) == 2603);
    assert(coord(little(p + 9)) == 4067 && coord(little(p + 9) >> 13) == -2603);
    assert(phase(out[0]) == 3 && phase(out[0], 1) == 3);
    accept(sample(2, 0, 1630, 1050, 91, 3, true, 20000));
    accept(sample(0, 15, 150, 100, 91, 3, false, 21000));
    assert(out.size() == 2 && out[1].data[1] && stamp(out[1]) == 21);
    assert(phase(out[1]) == 4 && phase(out[1], 1) == 4);
    assert(slot(out[1], 1) == slot(out[0]) && slot(out[1]) == slot(out[0], 1));
    accept(sample(1, 15, 854, 544, 92, 3, false, 31000));
    assert(phase(out[2]) == 7 && phase(out[2], 1) == 4);
    assert(slot(out[2], 1) == slot(out[0]) && !out[2].data[1]);
    assert(coord(little(out[2].data + 21)) == 0 && coord(little(out[2].data + 21) >> 13) == 0);
    accept(sample(1, 15, 854, 544, 93, 2, false, 41000));
    assert(out.size() == 7 && phase(out[3]) == 7 && phase(out[4]) == 7 && phase(out[5]) == 0 && out[6].size == 12);
    assert(out[6].data[7] == 2 && !s.deadline && !s.tracker.down());
    accept({42000, {}});
    assert(out.size() == 7);
    accept(sample(0, 0, 0, 0, 94, 0, true, 50000));
    assert(out.back().size == 12 && out.back().data[1] && s.deadline);
    accept({s.deadline, {}});
    assert(!s.deadline && out.back().size == 12 && !out.back().data[1]);
    // A missing second packet must not replace the complete frame or extend its deadline.
    accept(sample(1, 3, 256, 100, 95, 3, true, 2000000));
    const auto until = s.deadline;
    accept(sample(2, 4, 20, 100, 96, 3, false, 2200000));
    assert(s.deadline == until && s.decoder.left == 1 && s.tracker.previous.click);
    accept(sample(1, 3, 512, 200, 97, 3, false, until));
    assert(phase(out.back()) == 3 && out[out.size() - 2].size == 12);
    accept({until + 1, {}});
    assert(!s.deadline && !s.tracker.down() && !s.decoder.left);
}

void tap_drag() {
    Stream s{};
    std::vector<Report> out;
    auto submit = [&](Sample item) {
        s.accept(item, [&](const Report &r) { verify(r); out.push_back(r); });
    };
    auto finger = [&](unsigned ms, unsigned x, unsigned flags = 3, bool button = false) {
        submit(sample(1, 0, x, 330, 0, flags, button, ms * 1000ull));
    };
    auto start = [&](bool enabled = true) {
        s = {};
        s.immediate_drag = enabled;
        out.clear();
        finger(0, 843);
        finger(120, 836);
        finger(128, 836, 2);
        finger(208, 832);
        finger(216, 825);
        for (const auto &r : out) assert(!r.data[1]);
    };
    // One uninterrupted stream: immediately repeat a drag at its drop point.
    s.immediate_drag = true;
    for (unsigned i = 0; i < 10; ++i) {
        const unsigned t = 640 * i, x = i % 2 ? 900 : 800;
        const auto before = out.size();
        finger(t, x);
        finger(t + 96, x, 2);
        finger(t + 216, x);
        assert(out.size() == before);
        finger(t + 248, 850);
        assert(out.size() == before + 2 && phase(out[before]) == Report::begin);
        assert(out.back().data[1]);
        finger(t + 480, 1700 - x);
        assert(out.back().data[1]);
        finger(t + 488, 1700 - x, 2);
        assert(!s.tracker.down() && !out.back().data[1]);
    }
    start(false);
    finger(224, 800);
    assert(!out.back().data[1]);
    start();
    finger(224, 800);
    assert(out.back().data[1] && !s.decoder.frame.click);
    finger(232, 832); // returning to the origin doesn't drop the drag
    assert(out.back().data[1]);
    const auto release = out.size();
    finger(240, 832, 2);
    assert(out.size() == release + 4 && stamp(out[release]) == 240);
    for (auto i = release; i < out.size(); ++i) assert(!out[i].data[1]);
    finger(304, 832);
    finger(312, 750);
    assert(!out.back().data[1]);
    start();
    assert(out.empty());
    finger(240, 825, 2); // double tap
    assert(out.size() == 12 && phase(out[0]) == Report::begin && phase(out[6]) == Report::begin);
    assert(stamp(out[2]) == 128 && stamp(out[8]) == 240);
    for (const auto &r : out) assert(!r.data[1]);
    start();
    finger(224, 800);
    submit({s.deadline, {}});
    assert(!s.tracker.down() && !out.back().data[1]);
    start();
    finger(224, 800);
    submit({225000, {}});
    assert(!s.tracker.down() && !out.back().data[1]);
    start();
    finger(224, 800, 3, true);
    assert(out.back().data[1]);
    finger(232, 780);
    assert(!out.back().data[1]);
    start();
    submit(sample(2, 0, 800, 330, 0, 3, false, 224000));
    submit(sample(0, 1, 910, 330, 0, 3, false, 232000));
    assert(!out.back().data[1]);
    finger(240, 700);
    assert(!out.back().data[1]);
    start();
    finger(224, 800, 1); // palm
    finger(232, 740);
    assert(out.empty());
    for (bool timer : {false, true}) {
        s = {};
        s.immediate_drag = true;
        out.clear();
        finger(0, 800);
        finger(88, 800, 2);
        assert(out.empty() && s.deadline == 308000);
        s.accept({s.deadline, {}}, [&](const Report &r) { verify(r); out.push_back(r); }, timer);
        assert(out.size() == (timer ? 6u : 0u) && !s.deadline && !s.tracker.down());
    }
    for (int i = 0; i < 4; ++i) {
        s = {};
        s.immediate_drag = true;
        finger(0, 800);
        finger(64, i == 0 ? 730 : 800);
        finger(i == 1 ? 224 : 80, 800, 2);
        finger(i == 2 ? 320 : 288, i == 3 ? 1100 : 800);
        finger(336, 725);
        assert(!out.back().data[1]);
    }
}

void all_contacts() {
    Stream s{};
    unsigned seen = 0;
    for (unsigned n = 0; n < 16; ++n) {
        const uint64_t when = ((1ull << 21) - 1 + n) * 1000;
        for (unsigned i = 0; i < contacts_max; ++i) {
            auto a = sample(!i ? 5 : 0, (n % 2 ? 10 : 0) + i, 300 * i, n, 65535 + n, 3, false, when);
            s.accept(a, [&](const Report &r) {
                verify(r);
                assert(r.size == (n ? Report::capacity : 57));
                assert(stamp(r) == ((n - 1) & 0x1fffff));
                assert(i == 4);
                ++seen;
            });
        }
    }
    assert(seen == 16);
}

void features() {
    Features db, info, single;
    assert(!info.get(0x99, 0) && !info.get(1, 0x99));
    assert(info.get(1, 0xdb) && info.size == 5 && info.bytes[3] == 73);
    assert(db.get(0xdb, 0) && db.size == 74 && db.bytes[0] == 0xdb && db.bytes[1] == 1);
    unsigned pos = 2;
    for (const auto &field : Features::fields) {
        const uint8_t key = field.bytes[0];
        assert(single.get(key, 0) && info.get(1, key));
        assert(info.bytes[0] == 1 && info.bytes[1] == key && info.bytes[2] == 0);
        assert(info.bytes[3] + 1u == single.size && info.bytes[4] == 0);
        if (key == 0xd9) {
            assert(little(single.bytes + 1) == 12400 && little(single.bytes + 5) == 7900);
        }
        if (pos == db.size) continue;
        assert(db.bytes[pos] == single.size && !db.bytes[pos + 1]);
        assert(!std::memcmp(db.bytes + pos + 2, single.bytes, single.size));
        pos += 2 + single.size;
    }
    assert(pos == db.size);
}

void backlog() {
    Queue q{};
    Sample packet = sample(1, 0, 480, 420, 62);
    for (unsigned n = 0; n < Queue::capacity * 3; ++n) {
        q.push(packet.packet, n);
        assert(q.count == 1 && q.pop().time_us == n);
    }
    for (unsigned n = 0; n <= Queue::capacity; ++n) q.push(packet.packet, n);
    assert(q.count == 2 && !q.pop().packet[0]);
    packet.packet[0] = 0;
    auto latest = q.pop();
    assert(latest.packet[0] == 9 && latest.time_us == Queue::capacity && !q.count);
    q.push(latest.packet, 45000);
    q.push(nullptr, 46000);
    assert(q.count == 1 && !q.pop().packet[0] && !q.count);
}

void varied() {
    uint32_t rng = 124;
    auto next = [&]() { rng = rng * 1664525u + 1013904223; return rng >> 12; };
    Stream stream{};
    unsigned reports = 0;
    for (unsigned n = 0; n < 50000; ++n) {
        const unsigned contacts = next() % 8;
        for (unsigned i = 0; i <= contacts; ++i) {
            Sample a = sample(i ? 0 : contacts, next() & 15, next() % 1800, next() % 1100, n, next() & 3,
                              next() & 1, 8000ull * n);
            if (!(next() % 30)) a.packet[0] = 0;
            stream.accept(a, [&](const Report &r) { verify(r); ++reports; });
        }
    }
    assert(reports > 5000);
}
} // namespace

int main() {
    decode();
    gestures();
    tap_drag();
    all_contacts();
    features();
    backlog();
    varied();
    std::puts("ONE UP trackpad: ok");
}
