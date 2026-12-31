#include "dwc2_host.hpp"
#include "interrupt_memory.hpp"
#include "oneup_pad.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <vector>

using namespace pectin::usb::host;
using Bytes = std::vector<uint8_t>;

namespace {
Bytes pattern(size_t n, unsigned seed = 0) {
    Bytes b(n);
    for (size_t i = 0; i < n; ++i) b[i] = static_cast<uint8_t>(seed + i * 7 + i / 256);
    return b;
}

struct Request {
    Request *next{};
    uint64_t length{};
    uint64_t actual{};
    uint32_t timeout{};
    bool in{};
    uint8_t setup[8]{};
    Bytes data;
    int result = -1;
    unsigned finished{}, client{};
    // Isochronous
    uint64_t start{};
    struct Transaction {
        uint32_t offset, length, actual;
        int result;
        uint64_t stamp;
    };
    std::vector<Transaction> list;
};

// An endpoint of a device: what it answers to each transaction.
enum class Answer { ack, nak, stall, silence, babble };
struct Endpoint {
    unsigned packet = 64, burst = 1;
    std::vector<Answer> script; // used up first, then `always`
    Answer always = Answer::nak;
    std::vector<Bytes> in;      // packets for the host
    Bytes out;                  // what the host sent
    std::vector<size_t> sizes;  // of its packets
    bool toggle{};
    unsigned tries{};
    std::vector<uint64_t> when; // frame of each try
};
struct Gadget {
    Speed speed = Speed::full;
    uint8_t address = 0;
    std::map<uint8_t, Endpoint> ep; // bit 7 for IN
    std::function<bool(const uint8_t *, Bytes &)> control; // false stalls
    // Control transfer under way
    uint8_t setup[8]{};
    Bytes reply, received;
    size_t sent{};
    bool refused{};
    unsigned setups{}, statuses{};
    // Behind a hub
    uint8_t hub{}, port{};
};

struct Token {
    unsigned number;
    bool in;
    unsigned type, most, pid;
    Bytes data; // for the device
};
struct Reply {
    Answer answer = Answer::ack;
    Bytes data;
    unsigned pid = 2;
};
constexpr unsigned pid_of(bool toggle) { return toggle ? 2 : 0; }

// One transaction, as the device sees it.
Reply respond(Gadget &g, const Token &t, uint32_t count) {
    Reply reply;
    auto found = g.ep.find(uint8_t(t.number | (t.in ? 0x80 : 0)));
    Endpoint *e = found == g.ep.end() ? nullptr : &found->second;
    if (e) {
        ++e->tries;
        e->when.push_back(count);
        if (!e->script.empty()) {
            reply.answer = e->script.front();
            e->script.erase(e->script.begin());
        } else if (t.in && t.number && t.type != 1 && e->in.empty()) {
            reply.answer = e->always;
        }
    }
    if (reply.answer != Answer::ack) return reply;
    if (!t.number) {
        assert(t.type == 0);
        if (t.pid == 3) { // a setup packet can't be refused
            assert(!t.in && t.data.size() == 8);
            std::memcpy(g.setup, t.data.data(), 8);
            ++g.setups;
            g.reply.clear();
            g.received.clear();
            g.sent = 0;
            const bool to_host = g.setup[0] & 0x80;
            g.refused = g.control && to_host && !g.control(g.setup, g.reply);
            return reply;
        }
        if (g.refused) return reply.answer = Answer::stall, reply;
        const unsigned length = g.setup[6] | g.setup[7] << 8;
        const bool to_host = g.setup[0] & 0x80;
        if (t.in != to_host || !length) { // the status
            assert(t.pid == 2 && t.data.empty());
            if (!to_host && g.control && !g.control(g.setup, g.received)) return reply.answer = Answer::stall, reply;
            ++g.statuses;
            return reply;
        }
        const size_t so_far = t.in ? g.sent : g.received.size();
        assert(t.pid == ((so_far / t.most) & 1 ? 0u : 2u));
        if (t.in) {
            const size_t bytes = std::min<size_t>({t.most, g.reply.size() - g.sent, length - g.sent});
            reply.data.assign(g.reply.begin() + long(g.sent), g.reply.begin() + long(g.sent + bytes));
            reply.pid = t.pid;
            g.sent += bytes;
        } else {
            g.received.insert(g.received.end(), t.data.begin(), t.data.end());
        }
        return reply;
    }
    assert(e && t.most == e->packet);
    if (t.type == 1) { // no answers and no toggles, and all packets of a microframe at once
        if (t.in && !e->in.empty()) {
            reply.data = e->in.front();
            e->in.erase(e->in.begin());
        } else if (!t.in) {
            e->out.insert(e->out.end(), t.data.begin(), t.data.end());
            e->sizes.push_back(unsigned(t.data.size()));
        }
        reply.pid = 0;
        return reply;
    }
    if (t.in) {
        reply.data = e->in.front();
        reply.pid = pid_of(e->toggle);
        assert(reply.data.size() <= t.most);
        // The host acknowledges it, also if it has the packet already.
        e->in.erase(e->in.begin());
    } else {
        assert(t.pid == pid_of(e->toggle));
        e->out.insert(e->out.end(), t.data.begin(), t.data.end());
        e->sizes.push_back(unsigned(t.data.size()));
    }
    e->toggle = !e->toggle;
    return reply;
}

// The transaction translator of a high speed hub: USB 2.0, 11.14 to 11.21. It asserts the host's side of the rules.
struct Translator {
    struct Work {
        Gadget *gadget;
        Token token;
        uint32_t heard;        // microframe of the start-split
        uint64_t begin{}, end{}; // microseconds on the slower bus
        Reply reply{};
        bool running{}, ready{}, old{}, dropped{};
        size_t given{};
        uint32_t asked{};      // microframe of the last complete-split
        unsigned pieces = 1;   // start-splits with data
        bool whole = true;
    };
    std::vector<std::shared_ptr<Work>> buffers, pipeline;
    std::shared_ptr<Work> current;
    uint64_t free_at{}, border{}, earlier{}; // starts of this microframe and the one before
    unsigned late{}; // microseconds that the periodic transactions wait for something else
    unsigned starts{}, no_room{}, not_yet{}, parts{}, aborted{};
    uint32_t starts_at{}, starts_now{};

    static bool same(const Work &w, const Gadget &g, const Token &t) {
        return w.gadget == &g && w.token.number == t.number && (w.token.in == t.in || !t.type);
    }
    static uint64_t time_of(const Work &w, size_t bytes) {
        return (bytes + 13) * (w.gadget->speed == Speed::low ? 8 : 1) * 2 / 3 + 1; // 12 Mbit/s
    }
    void microframe(uint64_t now, uint32_t count) {
        if (current && !(count & 7) && current->token.type & 1) { // the frame is over
            current->dropped = true;
            ++aborted;
            current = nullptr;
        }
        earlier = border;
        border = now;
    }
    void step(uint64_t now, uint32_t count) {
        if (current && now >= current->end) {
            current->running = false;
            current->ready = true;
            current = nullptr;
        }
        for (auto &w : pipeline)
            if (!w->ready && !w->dropped && count - w->heard >= 4 && w->token.type == 3) {
                w->dropped = true; // 11.18.6
                ++aborted;
                if (current == w) current = nullptr;
            }
        std::erase_if(pipeline, [&](auto &w) { return count - w->heard > (w->token.type == 1 ? 11 : 6); });
        if (current || now < free_at) return;
        for (auto *list : {&pipeline, &buffers})
            for (auto &w : *list) {
                if (w->ready || w->dropped || w->old || !w->whole || (list == &pipeline && (w->heard == count || now < border + late)))
                    continue;
                current = w;
                w->running = true;
                w->begin = now;
                w->reply = respond(*w->gadget, w->token, count);
                // Three tries for control and bulk, and then a stall
                if (w->reply.answer == Answer::silence && list == &buffers) w->reply.answer = Answer::stall;
                w->end = now + time_of(*w, w->token.in ? w->reply.data.size() : w->token.data.size());
                free_at = w->end + 2;
                return;
            }
    }
    enum class Shake { ack, nak, nyet, stall, error, data };
    Shake start(Gadget &g, const Token &t, uint32_t count, uint32_t position) {
        ++starts;
        assert(position == bit::split_all || (t.type == 1 && !t.in));
        assert(t.data.size() <= 188 || t.type != 1);
        if (position == bit::split_middle || position == bit::split_end) {
            assert((count & 7) != 6 && !t.data.empty());
            assert(position == bit::split_end || t.data.size() == 188);
            for (auto &w : pipeline)
                if (same(*w, g, t) && !w->whole) {
                    assert(w->heard + w->pieces == count); // in microframes that follow each other
                    ++w->pieces;
                    w->token.data.insert(w->token.data.end(), t.data.begin(), t.data.end());
                    w->whole = position == bit::split_end;
                    return Shake::ack;
                }
            assert(false);
        }
        assert(position == bit::split_all || t.data.size() == 188);
        const bool periodic = t.type & 1;
        if (periodic) {
            assert((count & 7) != 6);
            if (starts_at != count) starts_now = 0;
            starts_at = count;
            assert(++starts_now <= 16);
            for (auto &w : pipeline)
                assert(!same(*w, g, t) || w->dropped || w->old || w->ready || count - w->heard > 4);
            pipeline.push_back(std::make_shared<Work>(Work{&g, t, count}));
            pipeline.back()->whole = position == bit::split_all;
            return Shake::ack;
        }
        for (auto &w : buffers)
            if (same(*w, g, t)) {
                assert(w->old); // the host never lost our answer here
                *w = Work{&g, t, count};
                return Shake::ack;
            }
        std::erase_if(buffers, [](auto &w) { return w->old; });
        if (buffers.size() == 2) return ++no_room, Shake::nak;
        buffers.push_back(std::make_shared<Work>(Work{&g, t, count}));
        return Shake::ack;
    }
    // The result, or a part of it. `last` is false for MDATA.
    Shake complete(Gadget &g, const Token &t, uint32_t count, Bytes &data, bool &last) {
        const bool periodic = t.type & 1;
        for (auto &w : periodic ? pipeline : buffers) {
            if (!same(*w, g, t) || w->old) continue;
            assert(w->token.pid == t.pid && w->token.most == t.most);
            if (periodic) {
                const uint32_t after = count - w->heard;
                assert(after >= 2 && w->asked != count);
                if (t.type == 3) assert(after <= ((w->heard & 7) == 5 ? 3u : 4u));
                else assert(count <= ((w->heard + 1) / 8 + 1) * 8); // at most the first one of the next frame
                w->asked = count;
                for (auto &other : pipeline) { // in the order of the start-splits
                    if (other == w) break;
                    if ((other->token.type == 3 || other->token.in) && !other->old && !other->dropped)
                        assert(other->asked == count || count - other->heard < 2 || count - other->heard > 4);
                }
            }
            if (w->dropped) return ++not_yet, Shake::nyet;
            const bool done = w->ready && (!periodic || w->end <= border);
            if (!done) {
                // What arrived until the last microframe ended, without the two bytes that could be the checksum
                size_t here = 0;
                if (periodic && t.in && (w->running || w->ready) && w->reply.answer == Answer::ack && w->begin < border)
                    while (here < w->reply.data.size() && w->begin + time_of(*w, here + 1) <= border) ++here;
                if (here < 3) return ++not_yet, Shake::nyet;
                last = false;
                data.assign(w->reply.data.begin() + long(w->given), w->reply.data.begin() + long(here - 2));
                w->given = here - 2;
                ++parts;
                return Shake::data;
            }
            w->old = true;
            switch (w->reply.answer) {
            case Answer::nak: return Shake::nak;
            case Answer::stall: return Shake::stall;
            case Answer::ack: break;
            default: return Shake::error;
            }
            if (!t.in) return Shake::ack;
            last = true;
            data.assign(w->reply.data.begin() + long(w->given), w->reply.data.end());
            return Shake::data;
        }
        assert(periodic); // for control and bulk this is a mistake of the host
        return ++not_yet, Shake::nyet;
    }
};

// The controller as seen from its registers, with a bus and a device on the other side. It checks what the manuals
// ask of the driver.
struct Bus {
    static constexpr uint32_t address = 0x3f000000;
    Bytes memory = Bytes(1 << 20);
    uint32_t data[0x1000 / 4]{};
    uint64_t time = 1000; // microseconds
    uint64_t frame_end = 0;
    uint32_t count = 0x3f00; // frames so far
    unsigned sofs{}, interrupts{}, depth{}, slept{}, used{}, resets{};
    bool frozen{}; // no frames, and channels don't stop
    Gadget *gadget{};             // in the port
    std::vector<Gadget *> behind; // the hub in the port
    Translator translator;
    bool quiet{};                 // no word about periodic start-splits, which nobody acknowledges on the bus
    std::function<void()> handler;
    std::function<void(uint32_t, uint32_t)> trace_write;

    Bus() {
        at(reg::id) = 0x4f54280a;
        at(reg::hardware2) = 0x228ddd50; // read from a Raspberry Pi 500+
        at(reg::hardware3) = 0x0ff000e8;
        at(reg::hardware4) = 0x1ff00020;
        at(reg::reset) = bit::idle;
    }
    uint32_t &at(uint32_t offset) {
        assert(offset < sizeof data && !(offset & 3));
        return data[offset / 4];
    }
    uint32_t &ch(unsigned n, uint32_t field) { return at(reg::channel(n) + field); }

    uint32_t rd32(uint32_t offset) {
        if (offset == reg::channels) {
            uint32_t value = 0;
            for (unsigned n = 0; n < 8; ++n)
                if (ch(n, reg::ch_events) & ch(n, reg::ch_mask)) value |= 1u << n;
            return value;
        }
        if (offset == reg::events) {
            const bool port = at(reg::port) & (bit::connect_change | bit::enable_change | bit::overcurrent_change);
            return at(offset) | (port ? bit::port_event : 0) |
                   (rd32(reg::channels) & at(reg::channel_mask) ? bit::channel_event : 0);
        }
        if (offset == reg::frame)
            return (count & 0x3fff) | uint32_t(frame_end > time ? (frame_end - time) * 60 : 0) << 16;
        return at(offset);
    }
    void wr32(uint32_t offset, uint32_t value) {
        if (trace_write) trace_write(offset, value);
        auto &r = at(offset);
        if (offset == reg::reset) {
            if (value & bit::core_reset) {
                ++resets;
                for (unsigned n = 0; n < 8; ++n) ch(n, reg::ch_control) = ch(n, reg::ch_events) = 0;
                at(reg::events) &= bit::host_mode;
                at(reg::port) = 0;
            }
            r = (value & ~(bit::core_reset | bit::flush_receive | bit::flush_transmit)) | bit::idle;
        } else if (offset == reg::usb) {
            assert(!(value & bit::force_host) || !(value & bit::force_device));
            if (value & bit::force_host) at(reg::events) |= bit::host_mode;
            r = value;
        } else if (offset == reg::events) {
            r &= ~value | bit::host_mode;
        } else if (offset == reg::port) {
            write_port(value);
        } else if (offset >= 0x500 && offset < 0x600 && (offset & 31) == reg::ch_events) {
            r &= ~value;
        } else if (offset >= 0x500 && offset < 0x600 && (offset & 31) == reg::ch_control) {
            write_channel((offset - 0x500) / 0x20, value);
        } else {
            if (offset >= 0x500 && offset < 0x600 && (offset & 31) != reg::ch_mask)
                assert(!(ch((offset - 0x500) / 0x20, reg::ch_control) & bit::ch_enable));
            r = value;
        }
    }
    void write_port(uint32_t value) {
        assert(!(value & bit::resume) || !(value & bit::suspended));
        auto &r = at(reg::port);
        const uint32_t clears = bit::connect_change | bit::enable_change | bit::overcurrent_change;
        const uint32_t before = r;
        r &= ~(value & clears);
        if (value & bit::enabled && r & bit::enabled) r = (r & ~bit::enabled) | bit::enable_change;
        const uint32_t plain = bit::power | bit::port_reset | bit::resume;
        r = (r & ~plain) | (value & plain);
        if (value & bit::suspended) r |= bit::suspended;
        if (r & (bit::resume | bit::port_reset)) r &= ~bit::suspended;
        if (!(before & bit::power) && r & bit::power && gadget) r |= bit::connected | bit::connect_change;
        if (r & bit::port_reset) {
            r &= ~bit::enabled;
            if (gadget) gadget->address = 0;
        }
        if (before & bit::port_reset && !(r & bit::port_reset) && gadget) {
            assert(slept >= 50);
            r = (r & ~(3u << 17)) | bit::enabled | bit::enable_change | uint32_t(gadget->speed) << 17;
            frame_end = time + 125;
        }
        if (!(before & bit::port_reset) && r & bit::port_reset) slept = 0;
    }
    void write_channel(unsigned n, uint32_t value) {
        auto &r = ch(n, reg::ch_control);
        if (value & bit::ch_disable) {
            assert(value & r & bit::ch_enable); // RM0090, 35.13.5
            r |= bit::ch_disable;
            return;
        }
        assert(!(r & bit::ch_enable));
        assert(!(ch(n, reg::ch_events)));
        r = value;
        if (!(value & bit::ch_enable)) return;
        const uint32_t size = ch(n, reg::ch_size), bytes = size & 0x7ffff, packets = (size >> 19) & 1023;
        const uint32_t most = value & 2047, type = (value >> 18) & 3, multi = (value >> 20) & 3;
        assert(most && multi && packets && !(size >> 31));
        if (value & bit::ch_in)
            assert(bytes == packets * most ||
                   (!bytes && packets == 1 && type == 0 && (size >> 29) == 2 && !ch(n, reg::ch_split)));
        else assert(packets == (bytes ? (bytes + most - 1) / most : 1));
        if (type & 1) assert(packets <= multi);
        // USB 2.0, 5.9.2
        if (type == 1) assert(size >> 29 == (packets == 1 ? 0u : !(value & bit::ch_in) ? 3u : packets == 2 ? 2u : 1u));
        const uint32_t at_memory = ch(n, reg::ch_dma) - address;
        assert(at_memory <= memory.size() && bytes <= memory.size() - at_memory && !(at_memory & 3));
        assert(at(reg::port) & bit::enabled);
        turned_on[n] = ++used;
    }

    void barrier() {}
    void lock() { assert(!depth++); }
    void unlock() { assert(!--depth); }
    uint64_t now() { return time; }
    uint64_t stamp() { return time; }
    void copy(uint8_t *to, const uint8_t *from, uint32_t n) { std::memcpy(to, from, n); }
    void delay(unsigned us) {
        assert(!depth);
        for (unsigned i = 0; i < us; ++i) step();
    }
    void sleep(unsigned ms) {
        slept += ms;
        delay(ms * 1000);
    }

    bool frames() { return at(reg::port) & bit::enabled && !(at(reg::port) & bit::suspended) && !frozen; }
    uint32_t frame_us() { return ((at(reg::port) >> 17) & 3) ? 1000 : 125; }

    // One microsecond, with one transaction of a channel at most.
    void step() {
        ++time;
        if (frames()) {
            if (time >= frame_end) {
                frame_end = time + frame_us();
                ++count;
                translator.microframe(time, count);
                at(reg::events) |= bit::start_of_frame;
                if (at(reg::mask) & bit::start_of_frame) ++sofs;
            }
            translator.step(time, count);
            transact();
        }
        if (!frozen)
            for (unsigned n = 0; n < 8; ++n)
                if (ch(n, reg::ch_control) & bit::ch_disable) halt(n, 0);
        deliver();
    }
    void deliver() {
        if (depth || !(at(reg::ahb) & bit::interrupts) || !(rd32(reg::events) & at(reg::mask)) || !handler) return;
        if (!raised) raised = time;
        if (time - raised < lag) return;
        raised = 0;
        ++interrupts;
        handler();
        assert(!(rd32(reg::events) & at(reg::mask) & ~bit::start_of_frame));
    }
    void halt(unsigned n, uint32_t why) {
        ch(n, reg::ch_control) &= ~(bit::ch_enable | bit::ch_disable);
        ch(n, reg::ch_events) |= why | bit::ch_halted;
    }
    unsigned next{}, turned_on[8]{};
    // The controller sends periodic requests in the order in which the channels were turned on. The others take turns.
    void transact() {
        int first = -1;
        for (unsigned n = 0; n < 8; ++n) {
            const uint32_t c = ch(n, reg::ch_control);
            if (c & bit::ch_enable && (c >> 18) & 1 && ((c & bit::ch_odd) != 0) == ((count & 1) != 0) &&
                (first < 0 || turned_on[n] < turned_on[unsigned(first)]))
                first = int(n);
        }
        if (first >= 0) return transaction(unsigned(first));
        for (unsigned i = 0; i < 8; ++i) {
            const unsigned n = (next + i) % 8;
            const uint32_t c = ch(n, reg::ch_control);
            if (!(c & bit::ch_enable) || (c >> 18) & 1) continue;
            next = n + 1;
            return transaction(n);
        }
    }
    void moved(unsigned n, uint32_t bytes) {
        auto &size = ch(n, reg::ch_size);
        const uint32_t pid = (size >> 29) & 3;
        size = ((size - bytes) & 0x7ffff) | (((size >> 19) & 1023) - 1) << 19 | (pid == 0 ? 2u : 0u) << 29;
        ch(n, reg::ch_dma) += bytes;
        ch(n, reg::ch_events) |= bit::ch_ack;
    }
    void transaction(unsigned n) {
        const uint32_t c = ch(n, reg::ch_control), size = ch(n, reg::ch_size);
        const bool in = c & bit::ch_in;
        const unsigned type = (c >> 18) & 3, most = c & 2047, number = (c >> 11) & 15, pid = (size >> 29) & 3;
        const unsigned left = size & 0x7ffff, packets = (size >> 19) & 1023;
        uint8_t *at_memory = memory.data() + (ch(n, reg::ch_dma) - address);
        auto error = [&](uint32_t why) {
            ch(n, reg::ch_events) |= why;
            halt(n, why);
        };
        const uint8_t to = (c >> 22) & 127;
        Gadget *found = gadget && gadget->address == to ? gadget : nullptr;
        for (auto *b : behind)
            if (gadget && b->address == to) found = b;
        const uint32_t split = ch(n, reg::ch_split);
        Token token{number, in, type, most, pid, {}};
        if (!in) token.data.assign(at_memory, at_memory + (type == 1 ? left : std::min(most, left)));
        if (split & bit::split) {
            assert(packets == 1 && gadget && gadget->speed == Speed::high);
            assert(!(type & 1) || ((c >> 20) & 3) == 3);
            if (!found) return error(bit::ch_error);
            assert(found->speed != Speed::high && ((split >> 7) & 127) == found->hub && (split & 127) == found->port);
            assert(((c & bit::ch_low_speed) != 0) == (found->speed == Speed::low));
            return split_transaction(n, *found, token, split & bit::split_complete, at_memory);
        }
        if (!found) return error(bit::ch_error);
        assert(gadget->speed != Speed::high || found->speed == Speed::high);
        assert(((c & bit::ch_low_speed) != 0) == (found->speed == Speed::low));
        const Reply reply = respond(*found, token, count);
        if (reply.answer == Answer::silence) return error(bit::ch_error);
        if (reply.answer == Answer::babble) return error(bit::ch_babble);
        if (reply.answer == Answer::stall) return error(bit::ch_stall);
        if (reply.answer == Answer::nak) {
            ch(n, reg::ch_events) |= bit::ch_nak;
            // The controller repeats IN by itself, except for interrupt endpoints.
            if (type == 3 || !in) halt(n, bit::ch_nak);
            return;
        }
        if (type == 1) {
            if (in) std::copy(reply.data.begin(), reply.data.end(), at_memory);
            assert(!in || reply.data.size() <= left);
            ch(n, reg::ch_size) = in ? left - uint32_t(reply.data.size()) : 0;
            return halt(n, bit::ch_done | bit::ch_ack);
        }
        if (in && number && reply.pid != pid) return error(bit::ch_toggle);
        if (in) std::copy(reply.data.begin(), reply.data.end(), at_memory);
        const auto bytes = uint32_t(in ? reply.data.size() : token.data.size());
        moved(n, bytes);
        if ((in && bytes < most) || packets == 1) halt(n, bit::ch_done);
    }
    void split_transaction(unsigned n, Gadget &g, Token &token, bool complete, uint8_t *at_memory) {
        using Shake = Translator::Shake;
        if (!complete) {
            if (lose_starts && lose_starts--) return halt(n, bit::ch_error);
            const uint32_t position = ch(n, reg::ch_split) & bit::split_all;
            const bool taken = translator.start(g, token, count, position) == Shake::ack;
            return halt(n, !taken ? bit::ch_nak : token.type & 1 && quiet ? 0 : bit::ch_ack);
        }
        assert(token.data.empty());
        if (lose_completes && lose_completes--) return halt(n, bit::ch_error);
        Bytes data;
        bool last = true;
        switch (translator.complete(g, token, count, data, last)) {
        case Shake::nyet: return halt(n, bit::ch_nyet);
        case Shake::nak: return halt(n, bit::ch_nak);
        case Shake::stall: return halt(n, bit::ch_stall);
        case Shake::error: return halt(n, bit::ch_error);
        case Shake::ack: break;
        case Shake::data: {
            // The toggle comes with the last part.
            const auto &e = g.ep.find(uint8_t(token.number | 0x80));
            if (last && token.number && token.type != 1 && e != g.ep.end() && pid_of(!e->second.toggle) != token.pid)
                return halt(n, bit::ch_toggle);
            std::copy(data.begin(), data.end(), at_memory);
        }
        }
        moved(n, uint32_t(data.size()));
        halt(n, bit::ch_done);
    }
    unsigned lose_starts{}, lose_completes{};
    uint64_t raised{};
    unsigned lag{}; // microseconds until the CPU takes an interrupt

    void plug(Gadget &g) {
        gadget = &g;
        if (at(reg::port) & bit::power) at(reg::port) |= bit::connected | bit::connect_change;
    }
    // USB 2.0, 7.1.7.7, and RM0090, HPRT
    void remote_wake() {
        assert(gadget && at(reg::port) & bit::suspended);
        at(reg::port) = (at(reg::port) & ~bit::suspended) | bit::resume;
        at(reg::events) |= bit::woken;
    }
    void unplug() {
        gadget = nullptr;
        auto &r = at(reg::port);
        if (r & bit::enabled) r |= bit::enable_change;
        r &= ~(bit::connected | bit::enabled | bit::suspended);
        at(reg::events) |= bit::disconnected;
    }
};

struct Client {
    std::vector<Request *> order;
    struct Data {
        uint32_t offset, length;
    };
    Data transaction(Request &r, uint32_t i) { return {r.list.at(i).offset, r.list.at(i).length}; }
    void transacted(Request &r, uint32_t i, Result result, uint32_t actual, uint64_t stamp) {
        auto &t = r.list.at(i);
        assert(t.result < 0 && i == r.actual);
        t.result = int(result);
        t.actual = actual;
        t.stamp = stamp;
    }
    void load(Request &r, uint32_t offset, uint8_t *to, uint32_t length) {
        assert(offset + length <= r.data.size());
        std::memcpy(to, r.data.data() + offset, length);
    }
    void store(Request &r, uint32_t offset, const uint8_t *from, uint32_t length) {
        assert(offset + length <= r.data.size());
        std::memcpy(r.data.data() + offset, from, length);
    }
    void finish(Request &r, Result result) {
        assert(!r.finished++);
        r.result = static_cast<int>(result);
        order.push_back(&r);
    }
};

using Core = Host<Bus, Client, Request>;

struct Rig {
    Bus bus;
    Client client;
    Core host{bus, client, probe(bus)};
    bool wake{};
    uint64_t alarm{};
    unsigned works{};
    uint32_t memory{};
    std::vector<std::unique_ptr<Core::Pipe>> pipes;

    Rig() {
        bus.handler = [this] { wake |= host.interrupt(); };
        assert(host.start());
    }
    void work() {
        wake = false;
        ++works;
        const uint32_t ms = host.work();
        alarm = ms ? bus.time + uint64_t(ms) * 1000 : 0;
    }
    void run(uint64_t us) {
        for (const uint64_t end = bus.time + us; bus.time < end;) {
            bus.delay(1);
            if (wake || (alarm && bus.time >= alarm)) work();
        }
    }
    void connect(Gadget &g) {
        bus.plug(g);
        run(100);
        assert(host.take_change() && host.port().connected);
        assert(host.reset(50));
        work();
        assert(host.port().enabled && host.port().speed == g.speed);
        g.address = 5;
    }
    Core::Pipe &open(uint8_t number, Type type, unsigned packet, uint32_t interval = 0, unsigned burst = 1) {
        Target t{5, uint8_t(number & 15), (number & 0x80) != 0, type, bus.gadget->speed, uint16_t(packet),
                 uint8_t(burst), interval, 0, 0};
        pipes.push_back(std::make_unique<Core::Pipe>());
        assert(host.open(*pipes.back(), t, Memory{bus.memory.data() + memory, Bus::address + memory}));
        memory += t.memory_bytes();
        assert(memory <= bus.memory.size());
        return *pipes.back();
    }
    // A high speed hub in the port, and devices behind it
    void connect_hub(Gadget &hub, std::initializer_list<Gadget *> devices) {
        hub.speed = Speed::high;
        hub.ep[0x81].packet = 1;
        connect(hub);
        uint8_t next = 1;
        for (auto *g : devices) {
            g->hub = hub.address;
            g->port = next;
            g->address = uint8_t(20 + next++);
            bus.behind.push_back(g);
        }
    }
    Target target(Gadget &g, uint8_t number, Type type, unsigned packet, uint32_t interval = 0) {
        const bool splits = g.speed != Speed::high;
        return {g.address, uint8_t(number & 15), (number & 0x80) != 0, type, g.speed, uint16_t(packet), 1, interval,
                splits ? g.hub : uint8_t(0), splits ? g.port : uint8_t(0)};
    }
    Core::Pipe *try_open(const Target &t) {
        auto pipe = std::make_unique<Core::Pipe>();
        if (!host.open(*pipe, t, Memory{bus.memory.data() + memory, Bus::address + memory})) return nullptr;
        memory += t.memory_bytes();
        assert(memory <= bus.memory.size());
        pipes.push_back(std::move(pipe));
        return pipes.back().get();
    }
    Core::Pipe &open(Gadget &g, uint8_t number, Type type, unsigned packet, uint32_t interval = 0) {
        g.ep[number].packet = packet;
        auto *pipe = try_open(target(g, number, type, packet, interval));
        assert(pipe);
        return *pipe;
    }
    void submit(Core::Pipe &p, Request &r) {
        assert(host.submit(p, r));
        work();
    }
    void finish(Request &r, uint64_t most = 1000000) {
        for (const uint64_t end = bus.time + most; !r.finished; run(1)) assert(bus.time < end);
    }
};

Request bulk(Bytes data, uint32_t timeout = 0) {
    Request r;
    r.length = data.size();
    r.data = std::move(data);
    r.timeout = timeout;
    return r;
}
Request control(uint8_t type, uint8_t request, uint16_t value, Bytes data) {
    Request r = bulk(std::move(data), 5000);
    r.in = type & 0x80;
    const uint8_t setup[8] = {type, request, uint8_t(value), uint8_t(value >> 8), 0, 0, uint8_t(r.length),
                              uint8_t(r.length >> 8)};
    std::memcpy(r.setup, setup, 8);
    return r;
}
bool is(const Request &r, Result result) { return r.finished == 1 && r.result == int(result); }
std::vector<Bytes> packets(const Bytes &data, size_t most) {
    std::vector<Bytes> list;
    for (size_t i = 0; i < data.size(); i += most)
        list.emplace_back(data.begin() + long(i), data.begin() + long(std::min(i + most, data.size())));
    return list;
}
constexpr Speed speeds[] = {Speed::low, Speed::full, Speed::high};

void test_control() {
    for (auto speed : speeds) {
        Rig rig;
        Gadget g{.speed = speed};
        const Bytes descriptor = pattern(200);
        Bytes got;
        g.control = [&](const uint8_t *s, Bytes &data) {
            if (s[1] == 6) data = descriptor;
            else if (s[1] == 9) got = data;
            else return s[1] == 5;
            return true;
        };
        rig.connect(g);
        const unsigned packet = speed == Speed::low ? 8 : 64;
        auto &pipe = rig.open(0, Type::control, packet);
        auto all = control(0x80, 6, 0x200, Bytes(200)), less = control(0x80, 6, 0x200, Bytes(1000));
        auto exact = control(0x80, 6, 0x200, Bytes(packet)), none = control(0, 5, 3, {});
        auto out = control(0, 9, 0, pattern(3000, 9)), refused = control(0x80, 7, 0, Bytes(4)), last = none;
        auto refused_out = control(0, 1, 0, Bytes(4));
        for (auto *r : {&all, &less, &exact, &none, &out, &refused, &refused_out, &last}) rig.submit(pipe, *r);
        rig.finish(last);
        assert(is(all, Result::done) && all.data == descriptor);
        assert(is(less, Result::done) && less.actual == 200);
        assert(std::equal(descriptor.begin(), descriptor.end(), less.data.begin()));
        assert(is(exact, Result::done) && exact.actual == packet);
        assert(is(none, Result::done) && is(out, Result::done) && got == out.data && out.actual == 3000);
        // A refused request doesn't stop the ones after it.
        assert(is(refused, Result::stalled) && is(refused_out, Result::stalled) && is(last, Result::done));
        assert(rig.client.order.size() == 8 && g.setups == 8 && pipe.idle());
    }
}

void test_bulk() {
    for (auto speed : {Speed::full, Speed::high}) {
        Rig rig;
        Gadget g{.speed = speed};
        const unsigned packet = speed == Speed::high ? 512 : 64;
        g.ep[2].packet = g.ep[0x81].packet = packet;
        rig.connect(g);
        auto &out = rig.open(2, Type::bulk, packet), &in = rig.open(0x81, Type::bulk, packet);
        // Sizes around a packet and a slot, and the empty one
        const size_t slot = out.where().capacity();
        Bytes sent;
        for (size_t size : {size_t(1), size_t(packet), packet * 2 + 5ul, slot - 1, slot, slot + 1, slot * 3 + 7}) {
            auto a = bulk(pattern(size, 1)), b = bulk(Bytes(size)), c = bulk(Bytes(size + packet));
            sent.insert(sent.end(), a.data.begin(), a.data.end());
            for (auto &p : packets(a.data, packet)) g.ep[0x81].in.push_back(p);
            for (auto &p : packets(a.data, packet)) g.ep[0x81].in.push_back(p);
            if (size % packet == 0) g.ep[0x81].in.push_back({}); // ends the third request
            rig.submit(out, a);
            rig.submit(in, b);
            rig.submit(in, c);
            rig.finish(c);
            rig.finish(a);
            assert(is(a, Result::done) && a.actual == size && is(b, Result::done) && b.data == a.data);
            assert(is(c, Result::done) && c.actual == size && std::equal(a.data.begin(), a.data.end(), c.data.begin()));
            assert(g.ep[0x81].in.empty());
        }
        assert(g.ep[2].out == sent);
        auto empty = bulk({});
        rig.submit(out, empty);
        rig.finish(empty);
        assert(is(empty, Result::done) && g.ep[2].sizes.back() == 0);
    }
}

// An early short packet ends its request, and nothing of it is asked for again.
void test_short() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    auto &e = g.ep[0x81];
    e.packet = 512;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 512);
    auto a = bulk(Bytes(200000)), b = bulk(Bytes(512)), c = bulk(Bytes(100));
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    e.in = {pattern(512), pattern(20), pattern(512, 3), pattern(100, 4)};
    rig.finish(c);
    assert(a.actual == 532 && b.data == pattern(512, 3) && c.data == pattern(100, 4));
    assert(is(a, Result::done) && is(b, Result::done) && is(c, Result::done));

    // More than was asked for
    auto d = bulk(Bytes(100));
    e.in = {pattern(200)};
    rig.submit(in, d);
    rig.finish(d);
    assert(is(d, Result::overrun) && d.actual == 100 && d.data == pattern(100));
}

void test_halt() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81], &o = g.ep[2];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64), &out = rig.open(2, Type::bulk, 64);
    auto a = bulk(Bytes(64)), b = bulk(Bytes(64)), c = bulk(Bytes(64)), other = bulk(pattern(64));
    e.in = {pattern(64)};
    e.always = Answer::stall;
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    rig.finish(b);
    assert(is(a, Result::done) && is(b, Result::stalled));
    const unsigned tries = e.tries;
    rig.submit(out, other); // other endpoints go on
    rig.run(20000);
    assert(e.tries == tries && !c.finished && is(other, Result::done));
    rig.host.clear_halt(in);
    assert(is(c, Result::aborted));
    e.toggle = false; // as CLEAR_FEATURE(ENDPOINT_HALT) does
    e.always = Answer::nak;
    e.in = {pattern(64, 5), pattern(10, 6)};
    auto d = bulk(Bytes(128));
    rig.submit(in, d);
    rig.finish(d);
    assert(is(d, Result::done) && d.actual == 74);

    // Three errors in a row end a request, fewer don't, and answers in between start the count again.
    o.script = {Answer::silence, Answer::silence, Answer::ack, Answer::silence, Answer::nak,
                Answer::silence, Answer::silence, Answer::ack};
    auto f = bulk(pattern(128, 8)), h = bulk(pattern(64));
    const size_t before = o.out.size();
    rig.submit(out, f);
    rig.finish(f);
    assert(is(f, Result::done) && Bytes(o.out.begin() + long(before), o.out.end()) == f.data);
    o.script = {Answer::silence, Answer::silence, Answer::silence};
    rig.submit(out, h);
    rig.finish(h);
    assert(is(h, Result::no_response) && o.script.empty());
    rig.host.clear_halt(out);
    o.toggle = false;
    o.script = {Answer::babble};
    auto i = bulk(Bytes(64));
    rig.submit(out, i);
    rig.finish(i);
    assert(is(i, Result::overrun));
}

// The acknowledgement of a packet got lost, so the device sends it again.
void test_toggle() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    e.packet = 8;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::interrupt, 8, 8);
    auto a = bulk(Bytes(8)), b = bulk(Bytes(8));
    e.in = {pattern(8, 1)};
    rig.submit(in, a);
    rig.finish(a);
    e.toggle = false;
    e.in = {pattern(8, 1), pattern(8, 2)};
    rig.submit(in, b);
    rig.finish(b);
    assert(is(b, Result::done) && b.data == pattern(8, 2));
}

void test_interrupt() {
    for (auto speed : speeds) {
        Rig rig;
        Gadget g{.speed = speed};
        auto &e = g.ep[0x81];
        e.packet = 8;
        rig.connect(g);
        const uint32_t unit = speed == Speed::high ? 1 : 8;
        auto &in = rig.open(0x81, Type::interrupt, 8, 64); // every 8 ms
        auto a = bulk(Bytes(8)), b = bulk(Bytes(8));
        rig.submit(in, a);
        rig.submit(in, b);
        rig.run(1000);
        const unsigned sofs = rig.bus.sofs, interrupts = rig.bus.interrupts;
        e.when.clear();
        rig.run(400000);
        // It asks every 8 ms, and the frames in between cause few interrupts.
        assert(e.when.size() >= 48 && e.when.size() <= 51);
        for (size_t i = 1; i < e.when.size(); ++i) assert(e.when[i] - e.when[i - 1] == 64 / unit);
        assert(rig.bus.sofs - sofs < 50 * (2000 / (125 * unit) + 4));
        assert(rig.bus.interrupts - interrupts < 50 * (2000 / (125 * unit) + 6));
        e.in = {pattern(8, 1), pattern(3, 2)};
        rig.finish(b);
        assert(is(a, Result::done) && a.data == pattern(8, 1) && is(b, Result::done) && b.actual == 3);
        // Nothing asked for, nothing sent
        e.when.clear();
        const unsigned quiet = rig.bus.interrupts;
        rig.run(200000);
        assert(e.when.empty() && rig.bus.interrupts - quiet <= 1);
    }
    // Up to three packets in a microframe
    Rig rig;
    Gadget g{.speed = Speed::high};
    auto &e = g.ep[0x83];
    e.packet = 1024;
    rig.connect(g);
    auto &in = rig.open(0x83, Type::interrupt, 1024, 1, 3);
    auto a = bulk(Bytes(3 * 1024 + 700));
    const Bytes data = pattern(3 * 1024 + 700);
    e.in = packets(data, 1024);
    rig.submit(in, a);
    rig.finish(a);
    assert(is(a, Result::done) && a.data == data && e.when[0] == e.when[2] && e.when[3] > e.when[2]);
}

// A device that refuses data doesn't flood the CPU, and gets it once it is ready.
void test_refusal() {
    Rig rig;
    Gadget g;
    auto &o = g.ep[2];
    rig.connect(g);
    auto &out = rig.open(2, Type::bulk, 64);
    auto a = bulk(pattern(640));
    o.script.assign(100, Answer::nak);
    const unsigned interrupts = rig.bus.interrupts;
    const uint64_t start = rig.bus.time;
    rig.submit(out, a);
    rig.finish(a);
    assert(is(a, Result::done) && o.out == a.data);
    assert(rig.bus.time - start > 25000 && rig.bus.interrupts - interrupts < 200);
}

void test_timeout() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64);
    auto a = bulk(Bytes(256), 50), b = bulk(Bytes(64), 100), c = bulk(Bytes(64));
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    e.in = {pattern(64)}; // the first one gets some data
    const uint64_t start = rig.bus.time;
    rig.finish(a);
    assert(is(a, Result::timeout) && a.actual == 64 && std::equal(a.data.begin(), a.data.begin() + 64, pattern(64).begin()));
    assert(rig.bus.time - start >= 49000 && rig.bus.time - start < 53000);
    // The next one's time starts now.
    rig.finish(b);
    assert(is(b, Result::timeout) && rig.bus.time - start >= 149000 && rig.bus.time - start < 156000);
    // The endpoint isn't halted, and the toggle is still right.
    e.in = {pattern(64, 2)};
    rig.finish(c);
    assert(is(c, Result::done) && c.data == pattern(64, 2));

    auto silent = control(0x80, 6, 0, Bytes(18));
    auto &control_pipe = rig.open(0, Type::control, 64);
    g.ep[0x80].script.assign(100000, Answer::nak);
    silent.timeout = 20;
    rig.submit(control_pipe, silent);
    rig.finish(silent);
    assert(is(silent, Result::timeout));
}

void test_abort() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64), &periodic = rig.open(0x82, Type::interrupt, 8, 64);
    g.ep[0x82].packet = 8;
    std::vector<Request> r(6, bulk(Bytes(12800)));
    for (unsigned i = 0; i < 6; ++i) {
        r[i].client = i % 2;
        rig.submit(in, r[i]);
    }
    e.in = {pattern(64)};
    rig.run(500);
    // Only one client's. The first stays and keeps what it has.
    rig.host.abort(in, Result::aborted, [](const Request &q) { return q.client == 1; });
    rig.work();
    for (unsigned i = 0; i < 6; ++i) assert(i % 2 ? is(r[i], Result::aborted) : !r[i].finished);
    e.in = {pattern(64, 1), pattern(5, 2), pattern(6, 3), pattern(7, 4)};
    rig.finish(r[4]);
    assert(r[0].actual == 133 && r[2].actual == 6 && r[4].actual == 7);
    const Bytes one = pattern(64), two = pattern(64, 1);
    assert(std::equal(one.begin(), one.end(), r[0].data.begin()));
    assert(std::equal(two.begin(), two.end(), r[0].data.begin() + 64));

    auto a = bulk(Bytes(8)), b = bulk(Bytes(64));
    rig.submit(periodic, a);
    rig.submit(in, b);
    rig.run(100);
    rig.host.close(periodic);
    rig.host.close(in);
    assert(is(a, Result::aborted) && is(b, Result::aborted));
    const unsigned used = rig.bus.used;
    rig.run(50000);
    assert(rig.bus.used == used);
}

void test_unplug() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    g.ep[0x81].packet = g.ep[2].packet = 512;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 512), &out = rig.open(2, Type::bulk, 512);
    auto a = bulk(Bytes(512)), b = bulk(pattern(500000)), c = bulk(Bytes(1));
    rig.submit(in, a);
    rig.submit(out, b);
    rig.run(300);
    const uint64_t before = rig.host.microframes();
    rig.bus.unplug();
    rig.run(1000);
    assert(is(a, Result::no_response) && is(b, Result::no_response) && rig.host.take_change());
    assert(!rig.host.port().connected && !rig.host.port().enabled && !rig.host.submit(in, c));
    assert(!rig.host.reset(50));
    rig.host.close(in);
    rig.host.close(out);
    rig.pipes.clear();

    // Time goes on without a device, and with another one of a different speed.
    const uint64_t gone = rig.host.microframes();
    assert(gone > before && gone - before < 8000);
    Gadget next{.speed = Speed::low};
    next.ep[0x81].packet = 8;
    rig.connect(next);
    const uint64_t back = rig.host.microframes();
    assert(back >= gone && back - gone < 8000);
    auto &mouse = rig.open(0x81, Type::interrupt, 8, 64);
    auto d = bulk(Bytes(8));
    next.ep[0x81].in = {pattern(4)};
    rig.submit(mouse, d);
    rig.finish(d);
    assert(is(d, Result::done) && d.actual == 4);
    assert(rig.host.microframes() >= back);

    // Gone and back so fast that nobody looked in between
    rig.bus.unplug();
    rig.bus.plug(next);
    rig.run(100);
    assert(rig.host.take_change() && rig.host.port().connected && !rig.host.port().enabled);

    // A channel that never stops, since there are no frames. The next reset starts the controller again.
    assert(rig.host.reset(50));
    next.address = 5;
    auto e = bulk(Bytes(8));
    rig.submit(mouse, e);
    rig.bus.frozen = true;
    rig.host.abort(mouse, Result::aborted, [](const Request &) { return true; });
    assert(is(e, Result::aborted));
    rig.bus.frozen = false;
    assert(rig.host.reset(50));
    next.address = 5;
    next.ep[0x81].toggle = false;
    rig.host.clear_halt(mouse);
    auto f = bulk(Bytes(8));
    next.ep[0x81].in = {pattern(8)};
    rig.submit(mouse, f);
    rig.finish(f);
    assert(is(f, Result::done));
}

// A keyboard with a serial port and a drive: everything at once, more endpoints than channels.
void test_together() {
    Rig rig;
    Gadget g;
    for (uint8_t n : {0x81, 0x82, 0x83, 0x84, 4}) g.ep[n];
    rig.connect(g);
    std::vector<std::unique_ptr<Request>> requests;
    const auto add = [&](Core::Pipe &p, Request r) -> Request & {
        requests.push_back(std::make_unique<Request>(std::move(r)));
        rig.submit(p, *requests.back());
        return *requests.back();
    };
    auto &keys = rig.open(0x81, Type::interrupt, 64, 64), &note = rig.open(0x82, Type::interrupt, 64, 128);
    auto &serial = rig.open(0x83, Type::bulk, 64), &drive = rig.open(0x84, Type::bulk, 64);
    auto &write = rig.open(4, Type::bulk, 64), &zero = rig.open(0, Type::control, 64);
    g.control = [](const uint8_t *, Bytes &data) { return data = pattern(18), true; };
    auto &key = add(keys, bulk(Bytes(64)));
    add(note, bulk(Bytes(64)));
    add(serial, bulk(Bytes(64)));
    auto &read = add(drive, bulk(Bytes(20000)));
    auto &written = add(write, bulk(pattern(20000, 7)));
    auto &asked = add(zero, control(0x80, 6, 0x100, Bytes(18)));
    const Bytes disk = pattern(20000, 3);
    g.ep[0x84].in = packets(disk, 64);
    g.ep[0x81].in = {pattern(16, 1)};
    rig.finish(asked);
    rig.finish(key);
    rig.finish(read);
    rig.finish(written);
    assert(asked.data == pattern(18) && key.actual == 16 && read.data == disk && g.ep[4].out == written.data);
}

// Control and bulk through a hub, for a device of each speed.
void test_split() {
    for (auto speed : {Speed::low, Speed::full}) {
        Rig rig;
        Gadget hub, g{.speed = speed};
        rig.connect_hub(hub, {&g});
        const unsigned packet = speed == Speed::low ? 8 : 64;
        const Bytes descriptor = pattern(200);
        Bytes got;
        g.control = [&](const uint8_t *s, Bytes &data) {
            if (s[1] == 6) data = descriptor;
            else if (s[1] == 9) got = data;
            else return s[1] == 5;
            return true;
        };
        auto &zero = rig.open(g, 0, Type::control, packet);
        auto all = control(0x80, 6, 0x200, Bytes(200)), less = control(0x80, 6, 0x200, Bytes(1000));
        auto exact = control(0x80, 6, 0x200, Bytes(packet)), none = control(0, 5, 3, {});
        auto out = control(0, 9, 0, pattern(500, 9)), refused = control(0x80, 7, 0, Bytes(4)), last = none;
        for (auto *r : {&all, &less, &exact, &none, &out, &refused, &last}) rig.submit(zero, *r);
        rig.finish(last);
        assert(is(all, Result::done) && all.data == descriptor && is(less, Result::done) && less.actual == 200);
        assert(is(exact, Result::done) && exact.actual == packet && is(none, Result::done));
        assert(is(out, Result::done) && got == out.data && is(refused, Result::stalled) && is(last, Result::done));

        // Lost answers of the hub: twice is fine, and nothing is sent or read twice.
        rig.bus.lose_starts = 2;
        rig.bus.lose_completes = 2;
        auto again = control(0x80, 6, 0x200, Bytes(200));
        rig.submit(zero, again);
        rig.finish(again);
        assert(is(again, Result::done) && again.data == descriptor);
        rig.bus.lose_completes = 3;
        auto lost = control(0x80, 6, 0x200, Bytes(200));
        rig.submit(zero, lost);
        rig.finish(lost);
        assert(is(lost, Result::no_response));
    }

    Rig rig;
    Gadget hub, g, fast{.speed = Speed::high};
    rig.connect_hub(hub, {&g, &fast});
    auto &out = rig.open(g, 2, Type::bulk, 64), &in = rig.open(g, 0x81, Type::bulk, 64);
    auto &third = rig.open(g, 3, Type::bulk, 64), &direct = rig.open(fast, 0x81, Type::bulk, 512);
    auto a = bulk(pattern(20000, 1)), b = bulk(Bytes(20000)), c = bulk(pattern(5000, 2)), d = bulk(Bytes(100000));
    const Bytes read = pattern(20000, 3), quick = pattern(100000, 4);
    g.ep[0x81].in = packets(read, 64);
    fast.ep[0x81].in = packets(quick, 512);
    const uint64_t begin = rig.bus.time;
    for (auto [p, r] : {std::pair{&out, &a}, {&in, &b}, {&third, &c}, {&direct, &d}}) rig.submit(*p, *r);
    rig.finish(d);
    assert(rig.bus.time - begin < 40000 && !a.finished); // slow devices don't slow down the others
    for (auto *r : {&a, &b, &c}) rig.finish(*r);
    assert(g.ep[2].out == a.data && b.data == read && g.ep[3].out == c.data && d.data == quick);
    // Three endpoints share the two buffers of the hub.
    assert(rig.bus.translator.no_room && rig.bus.time - begin < 150000);

    // Short packets, too much data, a halt, and a device that doesn't answer
    auto e = bulk(Bytes(1000)), f = bulk(Bytes(10)), h = bulk(Bytes(64));
    g.ep[0x81].in = {pattern(64), pattern(20)};
    rig.submit(in, e);
    rig.finish(e);
    assert(is(e, Result::done) && e.actual == 84);
    g.ep[0x81].in = {pattern(30)};
    rig.submit(in, f);
    rig.finish(f);
    assert(is(f, Result::overrun) && f.actual == 10);
    rig.host.clear_halt(in);
    g.ep[0x81].toggle = false;
    for (auto answer : {Answer::stall, Answer::silence}) {
        g.ep[0x81].script = {answer};
        h.finished = 0;
        rig.submit(in, h);
        rig.finish(h);
        assert(is(h, Result::stalled));
        rig.host.clear_halt(in);
    }

    // Idle: few tries, and an abort waits for the hub, so no packet gets lost.
    g.ep[0x81].tries = 0;
    h.finished = 0;
    rig.submit(in, h);
    rig.run(300000);
    assert(g.ep[0x81].tries > 90 && g.ep[0x81].tries < 200);
    for (unsigned i = 0; i < 200; ++i) {
        const Bytes one = pattern(64, i), two = pattern(64, i + 100);
        g.ep[0x81].in = {one, two};
        rig.run(i * 3);
        const Bytes before = h.data;
        rig.host.abort(in, Result::aborted, [](const Request &) { return true; });
        rig.work();
        assert(h.finished == 1);
        size_t have = h.actual / 64;
        auto next = bulk(Bytes(64 * (2 - have)));
        if (have < 2) {
            if (h.actual) assert(h.data == one);
            rig.submit(in, next);
            rig.finish(next);
            assert(is(next, Result::done));
            assert(std::equal(two.begin(), two.end(), next.data.end() - 64));
        }
        h = bulk(Bytes(64));
        g.ep[0x81].in.clear();
        rig.submit(in, h);
    }
}

// Keyboards, mice and the like through a hub
void test_split_interrupt() {
    for (const unsigned lag : {0u, 5u, 30u})
        for (const unsigned late : {0u, 60u, 112u}) { // a low speed control packet can be in the way that long
            Rig rig;
            rig.bus.quiet = lag & 1;
            rig.bus.lag = lag;
            rig.bus.translator.late = late;
            Gadget hub, keyboard{.speed = Speed::low}, mouse, pad;
            rig.connect_hub(hub, {&keyboard, &mouse, &pad});
            auto &keys = rig.open(keyboard, 0x81, Type::interrupt, 8, 80); // every 10 ms, so 8
            auto &moves = rig.open(mouse, 0x81, Type::interrupt, 64, 8);
            auto &sticks = rig.open(pad, 0x82, Type::interrupt, 64, 16), &rumble = rig.open(pad, 2, Type::interrupt, 64, 8);
            rig.open(hub, 0x81, Type::interrupt, 1, 2048);
            const Bytes motion = pattern(64 * 100, 1), stick = pattern(50 * 30, 2);
            auto a = bulk(Bytes(8)), b = bulk(Bytes(motion.size())), d = bulk(pattern(64 * 100, 3));
            std::vector<Request> c(30, bulk(Bytes(64)));
            mouse.ep[0x81].in = packets(motion, 64);
            pad.ep[0x82].in = packets(stick, 50); // shorter than the endpoint allows
            rig.submit(keys, a);
            rig.submit(moves, b);
            for (auto &r : c) rig.submit(sticks, r);
            rig.submit(rumble, d);
            // A drive and a serial port next to them, while the hub is quick enough
            const Bytes disk = pattern(30000, 6);
            auto read = bulk(Bytes(disk.size())), written = bulk(pattern(10000, 7));
            pad.ep[0x83].in = packets(disk, 64);
            auto &drive = rig.open(pad, 0x83, Type::bulk, 64), &serial = rig.open(pad, 4, Type::bulk, 64);
            if (!late) {
                rig.submit(drive, read);
                rig.submit(serial, written);
            }
            const uint64_t begin = rig.bus.time;
            rig.finish(b);
            rig.finish(d);
            assert(rig.bus.time - begin < 110000); // a packet in every frame
            for (unsigned i = 0; i < 30; ++i) {
                rig.finish(c[i]);
                assert(is(c[i], Result::done) && c[i].actual == 50);
                assert(std::equal(c[i].data.begin(), c[i].data.begin() + 50, stick.begin() + i * 50));
            }
            assert(is(b, Result::done) && b.data == motion && is(d, Result::done) && pad.ep[2].out == d.data);
            if (!late) {
                rig.finish(read);
                rig.finish(written);
                assert(read.data == disk && pad.ep[4].out == written.data);
            }
            assert(!rig.bus.translator.aborted && (rig.bus.translator.parts || !late));
            keyboard.ep[0x81].when.clear();
            rig.run(400000);
            const auto &when = keyboard.ep[0x81].when;
            assert(when.size() >= 48 && when.size() <= 51);
            for (size_t i = 1; i < when.size(); ++i) assert(when[i] - when[i - 1] >= 62 && when[i] - when[i - 1] <= 66);
            keyboard.ep[0x81].in = {pattern(8, 5)};
            rig.finish(a);
            assert(is(a, Result::done) && a.data == pattern(8, 5));
        }

    // Halts and silence
    Rig rig;
    Gadget hub, g;
    rig.connect_hub(hub, {&g});
    auto &in = rig.open(g, 0x81, Type::interrupt, 16, 8);
    auto &e = g.ep[0x81];
    auto a = bulk(Bytes(16)), b = a, c = a;
    e.script = {Answer::silence, Answer::nak, Answer::silence, Answer::silence, Answer::ack};
    e.in = {pattern(16)};
    rig.submit(in, a);
    rig.finish(a);
    assert(is(a, Result::done) && a.data == pattern(16));
    e.script = {Answer::stall};
    rig.submit(in, b);
    rig.finish(b);
    assert(is(b, Result::stalled));
    rig.host.clear_halt(in);
    e.toggle = false;
    e.script.assign(3, Answer::silence);
    rig.submit(in, c);
    rig.finish(c);
    assert(is(c, Result::no_response) && e.script.empty());
}

// The plan never fills a hub's frame beyond what USB allows, and says no when it is full.
void test_plan() {
    Rig rig;
    Gadget hub, g;
    rig.connect_hub(hub, {&g});
    std::vector<Core::Pipe *> open;
    std::vector<std::unique_ptr<Request>> requests;
    for (unsigned i = 1; i < 16; ++i) {
        const auto t = rig.target(g, uint8_t(0x80 | i), Type::interrupt, 64, 8);
        g.ep[uint8_t(0x80 | i)].packet = 64;
        auto *p = rig.try_open(t);
        assert(!!p == (i <= 12)); // 12 of them take 972 bytes, and pauses at the starts of microframes the rest
        if (p) open.push_back(p);
    }
    for (auto *p : open) {
        requests.push_back(std::make_unique<Request>(bulk(Bytes(64))));
        rig.submit(*p, *requests.back());
    }
    rig.run(50000);
    for (unsigned i = 1; i <= open.size(); ++i) assert(g.ep[uint8_t(0x80 | i)].when.size() >= 48);
    // One that asks less often still fits once another one is gone.
    rig.host.close(*open[5]);
    assert(rig.try_open(rig.target(g, 0x8f, Type::interrupt, 64, 16)));
    assert(rig.try_open(rig.target(g, 0x8e, Type::interrupt, 64, 16)));
    assert(!rig.try_open(rig.target(g, 0x8d, Type::interrupt, 64, 128)));
    rig.pipes.clear();
}

// A full speed hub doesn't translate, and passes low speed on.
void test_slow_hub() {
    Rig rig;
    Gadget hub, mouse{.speed = Speed::low};
    rig.connect(hub);
    mouse.address = 21;
    mouse.hub = 5;
    mouse.port = 1;
    rig.bus.behind.push_back(&mouse);
    auto &in = rig.open(mouse, 0x81, Type::interrupt, 8, 64);
    auto a = bulk(Bytes(8));
    mouse.ep[0x81].in = {pattern(5)};
    rig.submit(in, a);
    rig.finish(a);
    assert(is(a, Result::done) && a.actual == 5);
}

// More endpoints with nothing to say than channels
void test_sharing() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    for (uint8_t i = 1; i < 11; ++i) g.ep[0x80 | i].packet = 512;
    g.ep[1].packet = 512;
    g.control = [](const uint8_t *, Bytes &data) { return data = pattern(18), true; };
    rig.connect(g);
    std::vector<Request> idle(10, bulk(Bytes(512)));
    for (uint8_t i = 0; i < 10; ++i) rig.submit(rig.open(uint8_t(0x81 + i), Type::bulk, 512), idle[i]);
    auto &zero = rig.open(0, Type::control, 64), &out = rig.open(1, Type::bulk, 512);
    auto a = bulk(pattern(500000));
    rig.submit(out, a);
    for (unsigned i = 0; i < 20; ++i) {
        auto r = control(0x80, 6, 0x100, Bytes(18));
        const uint64_t begin = rig.bus.time;
        rig.submit(zero, r);
        rig.finish(r);
        assert(is(r, Result::done) && rig.bus.time - begin < 40000);
    }
    for (uint8_t i = 0; i < 10; ++i) {
        const uint64_t begin = rig.bus.time;
        g.ep[uint8_t(0x81 + i)].in = {pattern(512, i)};
        rig.finish(idle[i]);
        assert(idle[i].data == pattern(512, i) && rig.bus.time - begin < 20000);
    }
    rig.finish(a);
    assert(is(a, Result::done) && g.ep[1].out == a.data);
}

Request timed(size_t count, uint32_t each, unsigned seed = 0) {
    Request r;
    r.length = count;
    r.data = pattern(count * each, seed);
    for (size_t i = 0; i < count; ++i) r.list.push_back({uint32_t(i * each), each, 0, -1, 0});
    return r;
}

// Sound and pictures of a device in the port
void test_isochronous() {
    struct Case {
        Speed speed;
        unsigned packet, burst;
        uint32_t interval;
    };
    for (const auto [speed, packet, burst, interval] :
         {Case{Speed::full, 192, 1, 8}, Case{Speed::full, 1023, 1, 16}, Case{Speed::high, 1024, 3, 1},
          Case{Speed::high, 1024, 2, 2}, Case{Speed::high, 200, 1, 8}})
        for (const unsigned lag : {0u, 20u}) {
            Rig rig;
            rig.bus.lag = lag;
            Gadget g{.speed = speed};
            for (uint8_t n : {0x81, 2}) g.ep[n].packet = packet, g.ep[n].burst = burst;
            rig.connect(g);
            const uint32_t most = packet * burst, count = 80 / interval;
            auto &in = rig.open(0x81, Type::isochronous, packet, interval, burst);
            std::vector<Request> list(4, timed(count, most));
            for (auto &r : list) std::fill(r.data.begin(), r.data.end(), 0);
            std::vector<Bytes> sent;
            for (size_t i = 0; i < count * list.size(); ++i) sent.push_back(pattern(i % 3 ? most : i % most, unsigned(i)));
            g.ep[0x81].in = sent;
            const uint64_t first = rig.host.microframes() / 8 + 5;
            for (size_t i = 0; i < list.size(); ++i) {
                // Without a pause between them, whether the client counts itself or not
                const auto result = rig.host.submit(in, list[i], i ? (i & 1 ? first + (i * count * interval + 7) / 8 : 0) : first);
                assert(result == Result::done);
            }
            rig.work();
            rig.finish(list.back());
            size_t at = 0;
            for (auto &r : list) {
                assert(is(r, Result::done) && r.actual == count);
                for (auto &t : r.list) {
                    const Bytes &expected = sent[at++];
                    assert(t.result == int(Result::done) && t.actual == expected.size());
                    assert(std::equal(expected.begin(), expected.end(), r.data.begin() + t.offset));
                }
            }
            const auto &when = g.ep[0x81].when;
            const uint32_t unit = speed == Speed::high ? 1 : 8;
            assert(when.size() == sent.size());
            const uint64_t passed = (list[1].start - list[0].start) / unit;
            assert(when[count] - when[0] == passed);
            for (size_t i = 1; i < count; ++i) assert(when[i] - when[i - 1] == interval / unit);

            // Data for the device may change until shortly before its time.
            auto &out = rig.open(2, Type::isochronous, packet, interval, burst);
            auto sound = timed(count, most, 1);
            sound.list[1].length = 7;
            sound.list[2].length = 0;
            assert(rig.host.submit(out, sound, 0) == Result::done);
            rig.work();
            std::fill(sound.data.begin(), sound.data.end(), 0x55);
            rig.finish(sound);
            assert(g.ep[2].sizes[1] == 7 && g.ep[2].sizes[2] == 0 && g.ep[2].out == Bytes(g.ep[2].out.size(), 0x55));
            assert(g.ep[2].out.size() == size_t(count - 2) * most + 7);

            // Too early
            auto old = timed(count, most);
            assert(rig.host.submit(in, old, rig.host.microframes() / 8) == Result::late);
        }
}

// Held up for longer than the slots last, aborted, and unplugged
void test_isochronous_trouble() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    g.ep[0x81].packet = 1024;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::isochronous, 1024, 1);
    auto a = timed(400, 1024), b = timed(80, 1024), c = timed(80, 1024), d = timed(80, 1024);
    assert(rig.host.submit(in, a, 0) == Result::done);
    rig.work();
    rig.run(5000);
    rig.bus.delay(15000); // the thread doesn't run
    rig.finish(a);
    unsigned late = 0;
    for (auto &t : a.list) {
        late += t.result == int(Result::late);
        assert(t.result == int(Result::late) || t.result == int(Result::done));
    }
    assert(late > 60 && late < 130 && a.list.back().result == int(Result::done));

    b.client = 1;
    for (auto *r : {&b, &c}) assert(rig.host.submit(in, *r, 0) == Result::done);
    rig.work();
    rig.run(3000);
    rig.host.abort(in, Result::aborted, [](const Request &r) { return r.client == 1; });
    rig.work();
    assert(is(b, Result::aborted) && b.actual < 80 && b.list.back().result < 0);
    rig.finish(c);
    assert(is(c, Result::done) && c.list.back().result == int(Result::done));
    assert(rig.host.submit(in, d, 0) == Result::done);
    rig.work();
    rig.run(3000);
    rig.bus.unplug();
    rig.run(1000);
    assert(is(d, Result::no_response) && rig.host.submit(in, a, 0) == Result::no_response);
}

// Headsets and webcams through a hub, next to a keyboard and a drive
void test_split_isochronous() {
    for (const unsigned lag : {0u, 20u})
        for (const unsigned size : {48u, 188u, 200u, 400u, 640u}) {
            Rig rig;
            rig.bus.lag = lag;
            Gadget hub, set, mouse{.speed = Speed::low}, drive;
            rig.connect_hub(hub, {&set, &mouse, &drive});
            auto &moves = rig.open(mouse, 0x81, Type::interrupt, 8, 64);
            auto &speaker = rig.open(set, 1, Type::isochronous, size, 8);
            auto &microphone = rig.open(set, 0x82, Type::isochronous, 96, 8);
            auto &disk = rig.open(drive, 0x81, Type::bulk, 64);
            auto move = bulk(Bytes(8)), read = bulk(Bytes(6400));
            const Bytes files = pattern(6400, 9);
            drive.ep[0x81].in = packets(files, 64);
            rig.submit(disk, read);
            rig.submit(moves, move);
            auto sound = timed(100, size, 3), voice = timed(100, 96);
            sound.list[5].length = 0;
            sound.list[6].length = size / 2;
            std::vector<Bytes> said;
            for (size_t i = 0; i < 100; ++i) said.push_back(pattern(i % 5 ? 96 : i, unsigned(i)));
            set.ep[0x82].in = said;
            assert(rig.host.submit(speaker, sound, 0) == Result::done);
            assert(rig.host.submit(microphone, voice, 0) == Result::done);
            rig.work();
            rig.run(50000);
            mouse.ep[0x81].in = {pattern(4)};
            rig.finish(sound);
            rig.finish(voice);
            rig.finish(move);
            rig.finish(read);
            Bytes heard;
            for (auto &t : sound.list) {
                assert(t.result == int(Result::done) && t.actual == t.length);
                heard.insert(heard.end(), sound.data.begin() + t.offset, sound.data.begin() + t.offset + t.length);
            }
            assert(set.ep[1].out == heard);
            for (size_t i = 0; i < 100; ++i) {
                const auto &t = voice.list[i];
                assert(t.result == int(Result::done) && t.actual == said[i].size());
                assert(std::equal(said[i].begin(), said[i].end(), voice.data.begin() + t.offset));
            }
            assert(!rig.bus.translator.aborted && read.data == files && is(move, Result::done));
        }
    // The largest packet takes almost the whole frame.
    for (const unsigned size : {600u, 1023u}) {
        Rig rig;
        Gadget hub, camera;
        rig.connect_hub(hub, {&camera});
        auto &in = rig.open(camera, 0x81, Type::isochronous, size, 8);
        assert(!rig.try_open(rig.target(camera, 0x82, Type::isochronous, 1023, 8)));
        auto a = timed(60, size);
        std::vector<Bytes> sent;
        for (size_t i = 0; i < 60; ++i) sent.push_back(pattern(i % 4 == 3 ? i * 7 : size, unsigned(i)));
        camera.ep[0x81].in = sent;
        camera.ep[0x81].script = {Answer::ack, Answer::silence}; // one gets lost
        assert(rig.host.submit(in, a, 0) == Result::done);
        rig.work();
        rig.finish(a);
        for (size_t i = 0, at = 0; i < 60; ++i) {
            if (i == 1) {
                assert(a.list[i].result == int(Result::no_response) && !a.list[i].actual);
                continue;
            }
            const auto &expected = sent[at++];
            assert(a.list[i].result == int(Result::done) && a.list[i].actual == expected.size());
            assert(std::equal(expected.begin(), expected.end(), a.data.begin() + a.list[i].offset));
        }
        assert(!rig.bus.translator.aborted && rig.bus.translator.parts > 60);
    }
}

void test_suspend() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    e.packet = 8;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::interrupt, 8, 64);
    auto a = bulk(Bytes(8), 100);
    rig.submit(in, a);
    rig.run(2000);
    rig.host.pause(in, true);
    rig.host.suspend();
    assert(rig.host.port().suspended);
    const unsigned interrupts = rig.bus.interrupts;
    rig.run(500000); // a paused request has all the time
    assert(!a.finished && rig.bus.interrupts == interrupts);
    const uint64_t before = rig.host.microframes();
    assert(rig.host.resume());
    rig.host.pause(in, false);
    rig.work();
    assert(!rig.host.port().suspended && rig.host.microframes() >= before);
    e.in = {pattern(8)};
    rig.finish(a);
    assert(is(a, Result::done) && !rig.host.take_wake());

    // The device asks to go on.
    auto b = bulk(Bytes(8), 100);
    rig.submit(in, b);
    rig.host.pause(in, true);
    rig.host.suspend();
    rig.run(2000);
    e.in = {pattern(8, 1)};
    rig.bus.remote_wake();
    rig.run(3000);
    assert(rig.host.waking() && rig.host.take_wake() && !rig.host.waking());
    assert(rig.bus.at(reg::port) & bit::resume && !b.finished);
    assert(rig.host.resume() && !(rig.bus.at(reg::port) & bit::resume));
    rig.host.pause(in, false);
    rig.work();
    rig.finish(b);
    assert(is(b, Result::done) && b.data == pattern(8, 1));

    // It can also leave.
    rig.host.suspend();
    rig.bus.unplug();
    rig.run(100);
    assert(rig.host.take_change() && !rig.host.take_wake() && !rig.host.resume());
}

// One video transaction has completed without its interrupt. The next
// still owns DMA past the 3 ms halt timeout. Preserve the first, discard
// the second and hold its allocation until the controller releases it.
void test_iso_late_halt() {
    for (bool close : {false, true}) for (bool irq : {false, true}) {
        Rig rig;
        Gadget g{.speed = Speed::high};
        rig.connect(g);
        auto &ep = g.ep[0x81];
        ep.packet = 1024;
        ep.burst = 3;
        ep.in = {pattern(3072, 1)};
        auto &pipe = rig.open(0x81, Type::isochronous, 1024, 1, 3);
        const auto where = pipe.where();
        auto old = timed(16, 3072);
        std::fill(old.data.begin(), old.data.end(), 0x5a);
        assert(rig.host.submit(pipe, old, 0) == Result::done);
        rig.work();
        for (unsigned us = 0; us < 3000 && !rig.bus.used; ++us) rig.run(1);
        assert(rig.bus.used == 1 && ep.when.empty());
        rig.bus.handler = nullptr;
        rig.bus.delay(125);
        rig.work();
        assert(rig.bus.used == 2 && ep.when.size() == 1);
        unsigned channel = 0;
        while (channel < 8 && !(rig.bus.ch(channel, reg::ch_control) & bit::ch_enable)) ++channel;
        assert(channel < 8);
        rig.bus.frozen = true;
        rig.host.pause(pipe, true);
        rig.host.suspend();
        rig.work();
        assert(old.actual == 2 && old.list[0].result == int(Result::done) && old.list[0].actual == 3072);
        assert(old.list[1].result == int(Result::late) && !old.list[1].actual);
        if (close) {
            rig.host.close(pipe);
        } else {
            // Resume well past the original retry window with CHHLTD
            // still outstanding and its interrupt masked.
            rig.bus.time += 250000;
            assert(rig.host.resume());
            rig.host.pause(pipe, false);
            rig.work();
            assert(rig.alarm && rig.bus.used == 2);
        }
        assert(!rig.host.dma_idle(pipe));
        const auto offset = rig.bus.ch(channel, reg::ch_dma) - Bus::address;
        assert(offset <= rig.bus.memory.size() - 3072);
        std::fill_n(rig.bus.memory.data() + offset, 3072, 0x71);
        rig.bus.halt(channel, bit::ch_done | bit::ch_ack);
        if (irq) rig.host.interrupt();
        else if (!close) {
            rig.run(2100);
            assert(old.finished);
        }
        assert(rig.host.dma_idle(pipe));
        rig.bus.frozen = false;
        rig.bus.handler = [&] { rig.wake |= rig.host.interrupt(); };
        if (close) {
            assert(rig.host.resume());
            assert(rig.host.open(pipe, where, {rig.bus.memory.data(), Bus::address}));
        }
        rig.work();
        rig.run(2000);
        assert(is(old, close ? Result::aborted : Result::done));
        const auto first = pattern(3072, 1);
        assert(std::equal(first.begin(), first.end(), old.data.begin()));
        assert(std::all_of(old.data.begin() + 3072, old.data.end(), [](uint8_t b) { return b == 0x5a; }));
        auto fresh = timed(8, 3072);
        const auto data = pattern(3072, 2);
        ep.in.assign(8, data);
        assert(rig.host.submit(pipe, fresh, 0) == Result::done);
        rig.work();
        rig.finish(fresh, 10000);
        assert(is(fresh, Result::done) && pipe.idle() && ep.in.empty());
        for (const auto &t : fresh.list) {
            assert(t.result == int(Result::done) && t.actual == 3072);
            assert(std::equal(data.begin(), data.end(), fresh.data.begin() + t.offset));
        }
    }
}

// Aborting a write cannot release its storage to a new write. The
// retry window can expire without hardware ever returning the channel.
void test_dma_fence_reset() {
    for (unsigned fault : {0u, 1u, 2u}) {
        Rig rig;
        Gadget g{.speed = Speed::high};
        rig.connect(g);
        auto &pipe = rig.open(1, Type::bulk, 512);
        auto old = bulk(pattern(512, 11)), fresh = bulk(pattern(512, 37));
        rig.submit(pipe, old);
        rig.bus.frozen = true;
        rig.host.abort(pipe, Result::aborted, [](const auto &) { return true; });
        assert(is(old, Result::aborted) && !rig.host.dma_idle(pipe));
        rig.submit(pipe, fresh);
        rig.run(105000);
        assert(!rig.alarm && rig.bus.used == 1 && !fresh.finished && !rig.host.dma_idle(pipe));
        assert(std::equal(old.data.begin(), old.data.end(), rig.bus.memory.begin()));
        rig.host.close(pipe);
        assert(is(fresh, Result::aborted) && !rig.host.dma_idle(pipe));
        if (fault == 1) rig.bus.at(reg::reset) = 0; // AHB never idle
        if (fault == 2) rig.bus.trace_write = [&](uint32_t off, uint32_t v) {
            if (off == reg::reset && (v & bit::flush_receive))
                rig.bus.ch(0, reg::ch_control) = bit::ch_enable; // survived core reset
        };
        rig.bus.frozen = fault != 0;
        assert(rig.host.reset(50) == !fault);
        assert(rig.host.dma_idle(pipe) == !fault);
    }
}

// Slots retain a 576-byte pitch. Indexing split scratch solely by
// the new 320-byte packet size puts it in slot five (9*320 == 5*576).
void test_split_adjust() {
    Rig rig;
    Gadget hub, g;
    rig.connect_hub(hub, {&g});
    auto &pipe = rig.open(g, 0x81, Type::isochronous, 576, 8);
    auto next = pipe.where();
    next.packet = g.ep[0x81].packet = 320;
    rig.host.adjust(pipe, next);
    auto audio = timed(16, 320);
    const auto data = pattern(320, 41);
    g.ep[0x81].in.assign(16, data);
    assert(rig.host.submit(pipe, audio, 0) == Result::done);
    rig.work();
    rig.finish(audio);
    for (const auto &t : audio.list) {
        assert(t.actual == 320 && t.result == int(Result::done));
        assert(std::equal(data.begin(), data.end(), audio.data.begin() + t.offset));
    }
}

// A USB-only suspension can span a wrap of HFNUM while uptime advances.
// The first post-resume slot can fall on or before the new frame origin.
void test_iso_resume_time() {
    struct Path { Speed speed; bool split; uint8_t ep; };
    for (const auto [speed, split, ep] : {Path{Speed::high, false, 0x81}, Path{Speed::full, false, 0x81},
                                         Path{Speed::full, true, 0x81}, Path{Speed::full, true, 1}}) {
        for (unsigned extra : {0u, 1u, 5000u}) {
            Rig rig;
            rig.bus.count = 0;
            Gadget hub, g{.speed = speed};
            if (split) rig.connect_hub(hub, {&g});
            else rig.connect(g);
            // First periodic endpoint on the hub starts at byte zero.
            auto &pipe = rig.open(g, ep, Type::isochronous, 192, speed == Speed::high ? 1 : 8);
            auto old = timed(24, 192);
            assert(rig.host.submit(pipe, old, rig.host.microframes() / 8 + 3) == Result::done);
            rig.work();
            rig.host.pause(pipe, true);
            rig.host.suspend();
            assert(!rig.bus.frames() && !rig.bus.used);
            const unsigned unit = speed == Speed::full && !split ? 8 : 1;
            rig.bus.time += (2048 * unit + 3 + extra) * 1000;
            assert(rig.host.resume());
            const uint64_t origin = (rig.host.microframes() & ~uint64_t{unit - 1}) -
                                    (0x4000 + rig.bus.count) * unit;
            assert(origin == old.start + 8 * extra);
            rig.host.pause(pipe, false);
            rig.work();
            rig.run(2000);
            assert(is(old, Result::done) && old.actual == old.length && !rig.bus.used);
            for (const auto &t : old.list) assert(t.result == int(Result::late) && t.actual == 0);

            auto next = timed(8, 192, 3);
            if (ep & 0x80) g.ep[ep].in.assign(8, pattern(192, 9));
            assert(rig.host.submit(pipe, next, 0) == Result::done);
            rig.work();
            rig.finish(next, 20000);
            rig.run(1000);
            assert(is(next, Result::done) && pipe.idle());
            for (const auto &t : next.list) {
                assert(t.result == int(Result::done) && t.actual == 192);
                const auto sent = pattern(192, 9);
                if (ep & 0x80) assert(std::equal(sent.begin(), sent.end(), next.data.begin() + t.offset));
            }
            if (!(ep & 0x80)) assert(g.ep[ep].out == next.data);
        }
    }
}

void test_delayed_suspend_irq() {
    for (bool sof : {false, true}) {
        Rig rig;
        Gadget hub, camera{.speed = Speed::high};
        rig.connect_hub(hub, {&camera});
        rig.run(5); // consume the port-enable change
        auto &device = sof ? camera : hub;
        auto &pipe = rig.open(device, 0, Type::control, 64);
        camera.control = [](const uint8_t *setup, Bytes &data) {
            data = pattern(setup[6] | setup[7] << 8);
            return true;
        };
        auto request = sof ? control(0x80, 6, 0x0301, Bytes(32)) : control(0x23, 3, 8, {});
        request.setup[4] = 1;
        rig.bus.handler = nullptr;
        rig.submit(pipe, request);
        // Hold off the filter across a frame boundary or the end of SETUP.
        rig.bus.delay(sof ? 130 : 4);
        auto pending = [&] { return rig.bus.rd32(reg::events) & rig.bus.at(reg::mask); };
        assert(pending() == (sof ? bit::start_of_frame : bit::channel_event));
        const auto start = rig.bus.time;
        rig.host.suspend();
        assert(!pending() && rig.bus.time - start < 3000);
        assert(!(rig.bus.at(reg::mask) & bit::start_of_frame));
        assert(rig.bus.at(reg::mask) & bit::woken);

        rig.bus.remote_wake();
        assert(rig.host.interrupt() && rig.host.waking());
        rig.host.suspend(); // a repeated power callback must not lose the wake
        assert(rig.host.take_wake() && !rig.host.take_wake());
        rig.bus.handler = [&] { rig.wake |= rig.host.interrupt(); };
        assert(rig.host.resume());
        rig.work();
        rig.finish(request);
        assert(is(request, Result::done) && device.setups == 1 && device.statuses == 1);
        assert(rig.host.reset(50) && rig.bus.resets == 1);
    }
}

void test_late_channel_halt() {
    for (unsigned late = 0; late < 3; ++late) {
        Rig rig;
        Gadget device{.speed = Speed::high};
        rig.connect(device);
        auto &pipe = rig.open(device, 0x81, Type::bulk, 512);
        auto request = bulk(Bytes(512));
        rig.submit(pipe, request);
        rig.bus.frozen = true;
        rig.host.abort(pipe, Result::aborted, [](const Request &) { return true; });
        assert(is(request, Result::aborted));
        rig.bus.frozen = false;
        // 0 stays stuck until reset. 1 delivers the late halt by IRQ.
        // 2 has halted in hardware with the interrupt still pending.
        if (late == 2) rig.bus.handler = nullptr;
        if (late) rig.bus.delay(1);
        assert(rig.host.reset(50));
        assert(rig.bus.resets == (late ? 1u : 2u));
        assert(request.finished == 1);
    }

    // Repeated late halts with no interrupt delivery must not exhaust the
    // channel pool before a reset. Leave the last one pending to exercise reset.
    Rig rig;
    Gadget device{.speed = Speed::high};
    rig.connect(device);
    rig.bus.handler = nullptr;
    auto &pipe = rig.open(device, 0x81, Type::bulk, 512);
    for (unsigned i = 0; i < 10; ++i) {
        auto request = bulk(Bytes(512));
        rig.submit(pipe, request);
        assert(rig.bus.used == i + 1);
        rig.bus.frozen = true;
        rig.host.abort(pipe, Result::aborted, [](const Request &) { return true; });
        assert(is(request, Result::aborted));
        rig.bus.frozen = false;
        rig.bus.delay(1);
    }
    assert(rig.host.reset(50) && rig.bus.resets == 1);
}

void test_hub_startup() {
    auto device = control(0x80, 6, 0x100, Bytes(18));
    Bytes d{18, 1, 0, 2, 9, 0, 1, 64, 0x86, 0x1a, 0x9e, 0x80, 0, 1, 0, 0, 0, 1};
    assert(oneup_hub(device.setup, d.data(), 18));
    assert(!oneup_hub(device.setup, nullptr, 0));
    assert(!oneup_hub(device.setup, d.data(), 8));
    for (unsigned i : {0, 1, 4, 8, 9, 10, 11}) {
        d[i] ^= 1;
        assert(!oneup_hub(device.setup, d.data(), 18));
        d[i] ^= 1;
    }
    device.setup[3] = 2;
    assert(!oneup_hub(device.setup, d.data(), 18));
    Rig rig;
    Gadget hub{.speed = Speed::high};
    rig.connect(hub);
    auto &ep = rig.open(hub, 0, Type::control, 64);
    rig.host.pause(ep, true);
    assert(!rig.host.prepare_hub(ep));
    rig.host.pause(ep, false);
    auto &extra = rig.open(hub, 0x81, Type::interrupt, 1, 16);
    assert(!rig.host.prepare_hub(ep) && !rig.host.prepare_hub(extra));
    rig.host.close(extra);
    hub.control = [&](const uint8_t *setup, Bytes &data) {
        if (setup[1] == 6) data = d;
        return true;
    };
    device.setup[3] = 1;
    rig.submit(ep, device);
    rig.finish(device);
    assert(is(device, Result::done) && oneup_hub(device.setup, device.data.data(), unsigned(device.actual)));
    uint64_t suspended = 0, resumed = 0, recovered = 0;
    rig.bus.trace_write = [&](uint32_t off, uint32_t value) {
        if (off != reg::port) return;
        assert((value & bit::power) && !(value & (bit::port_reset | bit::enabled)));
        if (value & bit::suspended) suspended = rig.bus.time;
        else if (value & bit::resume) resumed = rig.bus.time;
        else recovered = rig.bus.time;
    };
    const uint64_t before = rig.host.microframes();
    assert(rig.host.prepare_hub(ep));
    assert(suspended && resumed == suspended + 100000 && recovered == resumed + 20000);
    assert(rig.bus.time == recovered + 10000 && hub.address == 5 && rig.bus.resets == 1);
    assert(rig.host.port().enabled && !rig.host.port().suspended && rig.host.microframes() > before);
    auto config = control(0, 9, 1, {});
    rig.submit(ep, config);
    assert(!rig.host.prepare_hub(ep));
    rig.finish(config);
    assert(is(config, Result::done) && hub.setups == 2 && hub.statuses == 2);
    rig.bus.trace_write = {};
    rig.host.close(ep);
    hub.address = 0;
    auto &zero = rig.open(hub, 0, Type::control, 64);
    assert(!rig.host.prepare_hub(zero));
}

void test_hub_wake() {
    enum Mode { normal, remote, no_irq, still_paused };
    for (Mode mode : {normal, remote, no_irq, still_paused}) {
        Rig rig;
        Gadget hub, camera{.speed = Speed::high};
        rig.connect_hub(hub, {&camera});
        camera.port = 4;
        auto &hub_pipe = rig.open(hub, 0, Type::control, 64);
        auto &camera_pipe = rig.open(camera, 0, Type::control, 64);
        camera.control = [](const uint8_t *setup, Bytes &data) {
            data = pattern(setup[6] | setup[7] << 8);
            return true;
        };
        rig.host.pause(hub_pipe, true);
        rig.host.pause(camera_pipe, true);
        rig.host.suspend();
        if (mode == remote) {
            rig.bus.remote_wake();
            rig.run(100);
            assert(rig.host.take_wake() && !(rig.bus.at(reg::port) & bit::suspended));
        }
        assert(rig.host.port().suspended);
        if (mode == no_irq) rig.bus.handler = nullptr;

        // A string descriptor and seven synchronous SET_FEATURE(PORT_POWER)
        // calls can arrive before macOS has resumed individual pipes.
        auto descriptor = control(0x80, 6, 0x0301, Bytes(32));
        Request ports[7];
        const auto start = rig.bus.time;
        assert(rig.host.submit(camera_pipe, descriptor));
        for (unsigned i = 0; i < 7; ++i) {
            ports[i] = control(0x23, 3, 8, {});
            ports[i].setup[4] = uint8_t(i + 1);
            ports[i].timeout = 500;
            assert(rig.host.submit(hub_pipe, ports[i]));
        }
        rig.work();
        assert(rig.client.order.empty() && rig.alarm);
        if (mode != still_paused) {
            assert(rig.host.resume());
            rig.work();
            assert(!rig.host.port().suspended);
        }
        const auto budget = mode == still_paused ? 5100000u : 250000u;
        while (rig.client.order.size() < 8 && rig.bus.time - start < budget) {
            rig.bus.delay(1);
            const bool timer = rig.alarm && rig.bus.time >= rig.alarm;
            if (timer) rig.host.interrupt(); // timer_action also checks pending hardware events
            if (rig.wake || timer) rig.work();
        }
        const auto result = mode == still_paused ? Result::timeout : Result::done;
        for (const auto &port : ports) assert(is(port, result));
        assert(is(descriptor, result) && camera_pipe.idle() && hub_pipe.idle() && !rig.alarm);
        if (mode == still_paused) assert(rig.bus.time - start >= 5000000);
        else assert(descriptor.data == pattern(32) && hub.statuses == 7);
    }
}

// macOS gave up on a device and turned the port off. The next one still counts.
void test_replaced() {
    Rig rig;
    Gadget g{.speed = Speed::full}, next{.speed = Speed::high};
    rig.connect(g);
    rig.host.disable();
    rig.run(100);
    assert(rig.host.port().connected && !rig.host.port().enabled && !rig.host.take_change());
    rig.bus.unplug();
    rig.run(100);
    assert(rig.host.take_change() && !rig.host.port().connected);
    rig.connect(next);
}

void test_time() {
    for (auto speed : {Speed::full, Speed::high}) {
        Rig rig;
        Gadget g{.speed = speed};
        rig.connect(g);
        uint64_t last = rig.host.microframes();
        const uint64_t first = last, start = rig.bus.time;
        for (unsigned wait : {1u, 125u, 900u, 1000u, 50000u, 7000000u, 100u, 20000000u}) {
            rig.bus.delay(wait); // far longer than the controller's counter lasts
            const uint64_t now = rig.host.microframes();
            assert(now >= last);
            last = now;
            const int64_t off = int64_t(now - first) - int64_t((rig.bus.time - start) / 125);
            assert(off >= -8 && off <= 8);
        }
    }
}

void test_oneup_pad() {
    static_assert(OneUpPad::matches(0x6080, 0x8061, 6, 0x82, 8));
    static_assert(!OneUpPad::matches(0x6080, 0x8060, 7, 0x82, 8)); // keyboard media keys
    static_assert(!OneUpPad::matches(0x6080, 0x8061, 6, 0x81, 8)); // boot keyboard
    static_assert(!OneUpPad::matches(0x6080, 0x8061, 7, 0x82, 8));
    static_assert(!OneUpPad::matches(0x6080, 0x8061, 6, 0x82, 16));
    static_assert(!OneUpPad::matches(0, 0x8061, 6, 0x82, 8));
    OneUpPad pad{};
    uint8_t out[6]{};
    uint64_t now = 1000000;
    // Independent hand-packed coordinates x=0x345, y=0x123 and a physical click.
    const uint8_t raw[8] = {9, 0x53, 0x21, 0x45, 0x33, 0x12, 0x34, 0x12};
    assert(!pad.translate(raw, 8, now, out));
    pad.enabled = true;
    for (unsigned i = 0; i < 8; ++i) assert(!pad.translate(raw, i, now, out));
    const uint8_t mouse[8] = {1, 1, 1, 1, 1, 1};
    assert(!pad.translate(mouse, 8, now, out));
    assert(pad.translate(raw, 8, now, out));
    assert(pad.x == 0x345 && pad.y == 0x123 && out[0] == 1 && out[1] == 1 && !out[2] && !out[3]);
    auto packet = [&](unsigned tip, unsigned count, unsigned x, unsigned y, unsigned stamp = 1) {
        uint8_t data[8] = {9, uint8_t(tip), uint8_t(count), uint8_t(x), uint8_t((x >> 8) | (y << 4)),
                           uint8_t(y >> 4), uint8_t(stamp), uint8_t(stamp >> 8)};
        now += 8000;
        assert(pad.translate(data, 8, now, out));
        assert(out[0] == 1);
    };
    packet(0x53, 0x21, 0x34a, 0x120); // drag
    assert(out[1] == 1 && out[2] == 5 && out[3] == 253);
    packet(0x52, 1, 0x34a, 0x120); // release
    assert(!out[1] && !out[2] && !out[3]);
    packet(0x23, 1, 1600, 1000);
    assert(!out[2] && !out[3]);
    packet(0x23, 1, 0, 1088);
    assert(out[2] == 129 && out[3] == 88);
    packet(0x13, 1, 700, 500); // finger change
    assert(!out[2] && !out[3]);
    packet(0x13, 2, 700, 520, 0xffff);
    packet(0x23, 0, 400, 900, 0xffff); // second contact, same scan
    assert(!out[2] && !out[3] && !out[4]);
    packet(0x13, 2, 700, 540, 0); // timer wrap
    assert(!out[4]);
    packet(0x13, 2, 736, 556, 1);
    assert(!out[2] && !out[3] && out[4] == 255 && out[5] == 1);
    packet(0x13, 1, 900, 200);
    assert(!out[2] && !out[3] && !out[4] && !out[5]);
    now += 200000;
    packet(0x13, 1, 1400, 800);
    assert(!out[2] && !out[3]);
    packet(0x11, 1, 1100, 300); // palm
    assert(!out[2] && !out[3]);
    packet(0x13, 1, 4095, 4095);
    assert(!out[2] && !out[3]);
    packet(0, 0x40, 0, 0);
    assert(out[1] == 2);
    packet(0, 0, 0, 0);
    assert(!out[1]);
}

void test_camera_control_registers() {
    // A high-speed device on port 4 of a high-speed hub uses no splits.
    // Exercise both directions on the same host channel, then a missed
    // status handshake without replaying the data or setup stages.
    Rig rig;
    Gadget hub, camera{.speed = Speed::high};
    rig.connect_hub(hub, {&camera});
    camera.port = 4;
    camera.address = 0;
    camera.control = [](const uint8_t *setup, Bytes &data) {
        data = pattern(setup[6] | setup[7] << 8);
        return true;
    };
    struct Write { uint32_t offset, value; };
    std::vector<Write> writes;
    rig.bus.trace_write = [&](uint32_t offset, uint32_t value) {
        if (offset >= 0x500 && offset < 0x600 && (offset & 31) != reg::ch_mask && (offset & 31) != reg::ch_events)
            writes.push_back({offset, value});
    };
    unsigned cursor = 0;
    auto packet = [&](uint32_t flags, uint32_t size) {
        assert(cursor + 5 <= writes.size());
        const auto *w = &writes[cursor];
        const auto base = w[0].offset;
        const uint32_t endpoint = uint32_t(camera.address) << 22 | flags;
        assert(!(base & 31) && w[0].value == endpoint);
        assert(w[1].offset == base + reg::ch_split && !w[1].value);
        assert(w[2].offset == base + reg::ch_size && w[2].value == size);
        assert(w[3].offset == base + reg::ch_dma && !(w[3].value & 3));
        assert(w[4].offset == base && w[4].value == (endpoint | bit::ch_enable | (1u << 20)));
        cursor += 5;
    };
    auto &zero = rig.open(camera, 0, Type::control, 64);
    auto address = control(0, 5, 21, {});
    rig.submit(zero, address);
    rig.finish(address);
    assert(is(address, Result::done));
    packet(8, 0x60080008);                  // SETUP, 8 bytes
    packet(bit::ch_in | 64, 0x40080000);    // DATA1 IN, status ZLP
    rig.host.close(zero);
    camera.address = 21;
    auto &ep = rig.open(camera, 0, Type::control, 64);
    auto device = control(0x80, 6, 0x100, Bytes(18));
    camera.ep[0].script = {Answer::ack, Answer::silence, Answer::ack};
    rig.submit(ep, device);
    rig.finish(device);
    assert(is(device, Result::done) && device.data == pattern(18));
    assert((ep.fault() & 0xffff) == 0x2082); // status, halted, transaction error
    packet(8, 0x60080008);
    packet(bit::ch_in | 64, 0x40080040);    // DATA1 IN, one 64-byte slot
    packet(64, 0x40080000);                 // DATA1 OUT, status ZLP
    packet(64, 0x40080000);                 // status retry
    for (unsigned length : {2u, 9u, 127u}) {
        auto desc = control(0x80, 6, length == 2 ? 0x303 : 0x200, Bytes(length));
        rig.submit(ep, desc);
        rig.finish(desc);
        assert(is(desc, Result::done) && desc.data == pattern(length) && !ep.fault());
        packet(8, 0x60080008);
        packet(bit::ch_in | 64, length > 64 ? 0x40100080 : 0x40080040);
        packet(64, 0x40080000);
    }
    assert(cursor == writes.size());
}

void test_camera_nak() {
    // At most one extra packet is in flight after requesting a halt.
    // A continuous IN retry train must yield before the end of a microframe.
    for (unsigned lag : {0u, 8u, 30u}) {
        Rig rig;
        Gadget hub, camera{.speed = Speed::high};
        rig.connect_hub(hub, {&camera});
        rig.bus.lag = lag;
        auto &pipe = rig.open(camera, 0, Type::control, 64);
        camera.control = [](const uint8_t *setup, Bytes &data) {
            data = pattern(setup[6] | setup[7] << 8);
            return true;
        };
        auto &reply = camera.ep[0x80];
        unsigned stops = 0;
        rig.bus.trace_write = [&](uint32_t off, uint32_t value) {
            if (off < 0x500 || off >= 0x600 || (off & 31) != reg::ch_control || !(value & bit::ch_disable)) return;
            const auto mask = rig.bus.at(off + reg::ch_mask);
            assert((value & bit::ch_in) && (value & bit::ch_enable));
            assert(mask == (bit::ch_halted | bit::ch_bus_error));
            ++stops;
        };
        auto device = control(0x80, 6, 0x100, Bytes(18));
        reply.script.assign(180, Answer::nak);
        rig.submit(pipe, device);
        rig.finish(device);
        assert(stops && reply.when.size() == 181 && !pipe.fault());
        assert(is(device, Result::done) && device.data == pattern(18));
        assert(camera.setups == 1 && camera.statuses == 1);
        unsigned consecutive = 0, previous = ~0u;
        for (auto frame : reply.when) {
            if (frame != previous) consecutive = 0;
            previous = frame;
            assert(++consecutive <= lag + 2);
        }
        // Partial transfers keep the completed packets, DMA offset and PID.
        auto config = control(0x80, 6, 0x200, Bytes(149));
        reply.script.assign(75, Answer::nak);
        reply.script.insert(reply.script.begin(), Answer::ack);
        rig.submit(pipe, config);
        rig.finish(config);
        assert(is(config, Result::done) && config.data == pattern(149));
        assert(camera.setups == 2 && camera.statuses == 2 && !pipe.fault());
        // A final packet may already have completed as CHDIS takes effect.
        auto ready = control(0x80, 6, 0x300, Bytes(2));
        reply.script = {Answer::nak, Answer::ack};
        rig.submit(pipe, ready);
        rig.finish(ready);
        assert(is(ready, Result::done) && ready.data == pattern(2));
        assert(camera.setups == 3 && camera.statuses == 3 && !pipe.fault());
        // The hardware also latches NAK with XACTERR if the last try failed.
        auto retry = control(0x80, 6, 0x100, Bytes(18));
        reply.script = {Answer::nak, Answer::silence, Answer::ack};
        rig.submit(pipe, retry);
        rig.finish(retry);
        assert(is(retry, Result::done) && retry.data == pattern(18));
        assert(camera.setups == 4 && camera.statuses == 4 && (pipe.fault() & 0xffff) == 0x1092);
    }
}

void test_camera_enumeration() {
    Rig rig;
    Gadget hub, camera{.speed = Speed::high};
    rig.connect_hub(hub, {&camera});
    assert((rig.bus.rd32(reg::frame_interval) & 0xffff) == 7499);
    auto &pipe = rig.open(camera, 0, Type::control, 64);
    ControlMemory pool{};
    const auto t = pipe.where();
    assert(t.memory_bytes() == ControlMemory::stride);
    assert(!pool.take(rig.target(camera, 0x81, Type::interrupt, 8, 1)));
    for (unsigned i = 1; i <= ControlMemory::count; ++i) assert(pool.take(t) == i);
    assert(!pool.take(t));
    pool.release(4);
    assert(pool.take(t) == 4 && !pool.take(t));
    camera.control = [](const uint8_t *setup, Bytes &data) {
        data = pattern(setup[6] | setup[7] << 8);
        return true;
    };
    auto &reply = camera.ep[0x80];
    reply.script = {Answer::silence, Answer::silence};
    const auto before = rig.bus.time;
    auto device = control(0x80, 6, 0x100, Bytes(18));
    rig.submit(pipe, device);
    rig.finish(device);
    assert(is(device, Result::done) && device.data == pattern(18));
    assert(rig.bus.time - before >= 2000 && reply.when.size() == 3);
    assert(reply.when[0] < reply.when[1] && reply.when[1] < reply.when[2]);
    // An unresponsive EP0 must release the synchronous hub-port waiter
    // even if the request has no timeout and no interrupts ever arrive.
    auto absent = control(0, 5, 6, {});
    absent.timeout = 0;
    rig.bus.frozen = true;
    const auto start = rig.bus.time;
    rig.submit(pipe, absent);
    rig.finish(absent, 5100000);
    assert(is(absent, Result::timeout) && pipe.idle() && rig.bus.time - start >= 5000000);
    rig.bus.frozen = false;
    auto cfg = control(0x80, 6, 0x200, Bytes(9));
    rig.submit(pipe, cfg);
    rig.finish(cfg);
    assert(is(cfg, Result::done) && cfg.data == pattern(9));
    // Suspending pipes must not indefinitely extend the address lock.
    for (bool resume : {true, false}) {
        rig.bus.frozen = true;
        auto address = control(0, 5, 6, {});
        address.timeout = 20;
        const auto began = rig.bus.time;
        rig.submit(pipe, address);
        rig.run(10000);
        rig.host.pause(pipe, true);
        rig.work();
        rig.run(2000);
        if (resume) rig.host.pause(pipe, false);
        rig.work();
        rig.finish(address, 10000);
        assert(is(address, Result::timeout) && rig.bus.time - began < 22000);
        if (!resume) rig.host.pause(pipe, false);
        rig.bus.frozen = false;
    }
}

void test_camera_alternate() {
    for (bool reduce : {true, false}) {
        Rig rig;
        Gadget camera{.speed = Speed::high};
        rig.connect(camera);
        auto &pipe = rig.open(0x81, Type::isochronous, reduce ? 512 : 1024, 1, reduce ? 3 : 1);
        auto next = pipe.where();
        auto &ep = camera.ep[0x81];
        next.packet = reduce ? 1024 : 512;
        next.burst = reduce ? 1 : 2;
        ep.packet = next.packet;
        ep.burst = next.burst;
        assert(next.memory_bytes() <= pipe.where().memory_bytes());
        rig.host.adjust(pipe, next);
        assert(pipe.where().capacity() == 1024 && pipe.where().burst == next.burst);
        auto rx = timed(8, 1024);
        ep.in.assign(8, pattern(1024));
        assert(rig.host.submit(pipe, rx, 0) == Result::done);
        rig.work();
        rig.finish(rx);
        assert(is(rx, Result::done));
        for (const auto &part : rx.list) assert(part.result == int(Result::done) && part.actual == 1024);
    }
}

// SET_INTERFACE closes the streaming pipe. Reuse its DMA reservation for
// the next quality while the same camera's stereo mic and call audio run.
void test_camera_reopen(unsigned interval) {
    using Pool = IsochronousMemory;
    Rig rig;
    rig.bus.lag = 30;
    Gadget hub, codec, camera{.speed = Speed::high};
    rig.connect_hub(hub, {&codec, &camera});
    camera.port = 4;
    auto &ep = camera.ep[0x81];
    ep.packet = 1024;
    Pool pool{};
    const Memory page{rig.bus.memory.data(), Bus::address};
    std::fill_n(page.bytes, Pool::bytes + 64, 0xa5);
    rig.memory = Pool::bytes + 64;
    auto &control_pipe = rig.open(camera, 0, Type::control, 64);
    auto select = [&](unsigned alternate) {
        auto change = control(1, 11, uint16_t(alternate), {});
        change.setup[4] = 1; // video streaming interface
        rig.submit(control_pipe, change);
        rig.finish(change);
        assert(is(change, Result::done));
    };
    // At 48 kHz, stereo S16 has six frames per microframe. Vary the
    // packet length by one stereo frame on either side of nominal.
    constexpr unsigned duration = 192;
    const unsigned nominal = 24 * interval;
    const auto voice = [](unsigned n, unsigned i) { return pattern(n - 4 + 4 * (i % 3), i); };
    auto &mic = rig.open(camera, 0x83, Type::isochronous, nominal + 4, interval);
    auto &out = rig.open(codec, 1, Type::isochronous, 192, 8);
    auto speech = timed(8 * duration / interval, nominal + 4), sound = timed(duration, 192, 7);
    auto &source = camera.ep[0x83];
    for (unsigned i = 0; i < speech.length; ++i) source.in.push_back(voice(nominal, i));
    assert(rig.host.submit(mic, speech, 0) == Result::done);
    assert(rig.host.submit(out, sound, 0) == Result::done);
    rig.work();
    rig.run(5000);
    for (unsigned burst : {3u, 1u, 2u, 3u}) {
        select(burst);
        auto where = rig.target(camera, 0x81, Type::isochronous, ep.packet, 1);
        ep.burst = where.burst = uint8_t(burst);
        const auto slot = pool.take(where);
        assert(slot == Pool::count);
        const auto dma = Pool::slice(page, slot);
        std::fill_n(dma.bytes, Pool::widest.memory_bytes(), 0xa5);
        Core::Pipe pipe{};
        assert(rig.host.open(pipe, where, dma));
        const auto cap = where.capacity();
        auto rx = timed(264, cap), queued = timed(264, cap);
        std::fill(rx.data.begin(), rx.data.end(), 0x5a);
        ep.when.clear();
        for (unsigned i = 0; i < rx.length; ++i)
            ep.in.push_back(pattern(i % 5 ? cap : i, i + burst));
        assert(rig.host.submit(pipe, rx, 0) == Result::done);
        assert(rig.host.submit(pipe, queued, 0) == Result::done);
        rig.work();
        rig.finish(rx);
        assert(is(rx, Result::done) && rx.actual == rx.length);
        assert(ep.in.empty() && ep.when.size() == rx.length);
        for (unsigned i = 0; i < rx.length; ++i) {
            const auto &t = rx.list[i];
            const auto sent = pattern(i % 5 ? cap : i, i + burst);
            assert(t.result == int(Result::done) && t.actual == sent.size());
            assert(ep.when[i] == ep.when[0] + i);
            const auto at = rx.data.begin() + t.offset;
            assert(std::equal(sent.begin(), sent.end(), at));
            assert(std::all_of(at + t.actual, at + cap, [](uint8_t b) { return b == 0x5a; }));
        }
        rig.run(1500);
        rig.host.close(pipe);
        select(0);
        assert(!speech.finished && !sound.finished);
        assert(is(queued, Result::aborted) && queued.actual < queued.length);
        assert(std::all_of(page.bytes, dma.bytes, [](uint8_t b) { return b == 0xa5; }));
        const auto end = page.bytes + Pool::bytes + 64;
        assert(std::all_of(dma.bytes + where.memory_bytes(), end, [](uint8_t b) { return b == 0xa5; }));
        pool.release(slot);
        assert(!pool.used);
    }
    rig.finish(speech);
    rig.finish(sound);
    assert(is(speech, Result::done) && is(sound, Result::done) && codec.ep[1].out == sound.data);
    assert(source.in.empty() && source.when.size() == speech.length);
    for (unsigned i = 0; i < speech.length; ++i) {
        const auto &t = speech.list[i];
        const auto sent = voice(nominal, i);
        assert(t.result == int(Result::done) && t.actual == sent.size());
        assert(source.when[i] == source.when[0] + i * interval);
        assert(std::equal(sent.begin(), sent.end(), speech.data.begin() + t.offset));
    }
}

void test_isochronous_reservation() {
    using Pool = IsochronousMemory;
    static_assert(cm5_host(0xc04181) && cm5_host(0xc041a1)); // 4 GiB models still need hub startup and suspend
    static_assert(!cm5_host(0xe04171) && !cm5_host(0xe04191) && !cm5_host(0x604181) && !cm5_host(0xe03181));
    static_assert(Pool::needed(0xe04181) && Pool::needed(0xd041a1)); // 16 GiB CM5, 8 GiB CM5 Lite
    static_assert(!Pool::needed(0xc04181) && !Pool::needed(0xe04171)); // 4 GiB CM5, 16 GiB Pi 5
    static_assert(!Pool::needed(0x604181) && !Pool::needed(0xe03181)); // old format or other processor
    static_assert(Pool::bytes == 160 * 1024 && Pool::count == 5);
    Pool pool{};
    auto video = Pool::widest, small = video;
    small.packet = 12;
    small.burst = 1;
    assert(!pool.take(Target{}));
    auto invalid = video;
    invalid.in = false;
    assert(!pool.take(invalid)); // keep the large slot for input
    invalid = video;
    invalid.burst = 4;
    assert(!pool.take(invalid));
    invalid = video;
    invalid.type = Type::interrupt;
    assert(!pool.take(invalid));
    for (unsigned i = 1; i < Pool::count; ++i) assert(pool.take(small) == i);
    assert(!pool.take(small) && pool.take(video) == Pool::count && !pool.take(video));
    pool.release(0);
    pool.release(Pool::count + 1);
    assert(!pool.take(video) && !pool.take(small));
    pool.release(2);
    assert(!pool.take(video) && pool.take(small) == 2);
    pool.release(Pool::count);
    assert(!pool.take(small) && pool.take(video) == Pool::count);

    // A full-speed hub's IN endpoint can need more than a page as well.
    pool.release(Pool::count);
    Rig rig;
    Gadget hub, camera;
    rig.connect(hub);
    camera.hub = hub.address;
    camera.port = 4;
    camera.address = 21;
    rig.bus.behind.push_back(&camera);
    auto &ep = camera.ep[0x81];
    ep.packet = 512;
    const auto fs = rig.target(camera, 0x81, Type::isochronous, ep.packet, 8);
    assert(fs.memory_bytes() == 5120);
    const auto slot = pool.take(fs);
    assert(slot == Pool::count);
    Core::Pipe pipe{};
    const auto buffer = Pool::slice({rig.bus.memory.data(), Bus::address}, slot);
    assert(rig.host.open(pipe, fs, buffer));
    auto frames = timed(16, 512);
    ep.in.assign(16, pattern(512));
    assert(rig.host.submit(pipe, frames, 0) == Result::done);
    rig.work();
    rig.finish(frames);
    assert(is(frames, Result::done));
    for (auto &t : frames.list) assert(t.result == int(Result::done) && t.actual == 512);
    rig.host.close(pipe);
    pool.release(slot);
}

void test_oneup_streams(unsigned interval) {
    using Pool = IsochronousMemory;
    for (unsigned burst : {1u, 2u, 3u}) {
        Rig rig;
        rig.bus.lag = 25;
        Gadget hub, codec, camera{.speed = Speed::high}, pad{.speed = Speed::low}, keys{.speed = Speed::low};
        rig.connect_hub(hub, {&codec, &camera, &pad, &keys});
        camera.port = 4;
        pad.port = 6;
        keys.port = 7;
        Pool pool{};
        Memory page{rig.bus.memory.data(), Bus::address};
        rig.memory = Pool::bytes + 64;
        std::fill_n(page.bytes, rig.memory, 0xa5);

        Core::Pipe pipes[4]{};
        unsigned slots[4]{};
        auto open = [&](unsigned i, Gadget &g, uint8_t ep, unsigned packet, uint32_t interval, unsigned mult) {
            auto t = rig.target(g, ep, Type::isochronous, packet, interval);
            g.ep[ep].packet = packet;
            g.ep[ep].burst = t.burst = uint8_t(mult);
            slots[i] = pool.take(t);
            assert(slots[i] == (i == 3 ? Pool::count : i + 1));
            const auto part = Pool::slice(page, slots[i]);
            assert(part.address - page.address == part.bytes - page.bytes);
            assert(rig.host.open(pipes[i], t, part));
        };
        open(0, codec, 1, 192, 8, 1);
        open(1, codec, 0x82, 96, 8, 1);
        // 48 kHz stereo, signed 16-bit. Exercise both USB Audio service intervals.
        const unsigned mic_packet = 24 * interval;
        open(2, camera, 0x83, mic_packet, interval, 1);
        open(3, camera, 0x81, 1024, 1, burst);

        auto audio = timed(32, 192, 1), line = timed(32, 96);
        auto mic = timed(256 / interval, mic_packet), video = timed(256, 1024 * burst);
        codec.ep[0x82].in.assign(32, pattern(96, 2));
        camera.ep[0x83].in.assign(256 / interval, pattern(mic_packet, 3));
        camera.ep[0x81].in.assign(256, pattern(1024 * burst, 4));
        Request *requests[] = {&audio, &line, &mic, &video};
        for (unsigned i = 0; i < 4; ++i) assert(rig.host.submit(pipes[i], *requests[i], 0) == Result::done);
        rig.work();
        Request hid[4];
        for (unsigned i = 0; i < 4; ++i) {
            Gadget &g = i < 2 ? pad : keys;
            const uint8_t ep = 0x81 + (i & 1);
            auto &p = rig.open(g, ep, Type::interrupt, 8, 80);
            hid[i] = bulk(Bytes(8));
            rig.submit(p, hid[i]);
            g.ep[ep].in = {pattern(8, i)};
        }
        for (unsigned i = 0; i < 4; ++i) {
            auto &r = *requests[i];
            rig.finish(r);
            assert(is(r, Result::done));
            for (const auto &t : r.list) {
                assert(t.result == int(Result::done) && t.actual == t.length);
                if (i) {
                    const auto expected = pattern(t.length, i + 1);
                    assert(std::equal(expected.begin(), expected.end(), r.data.begin() + t.offset));
                }
            }
            const auto start = Pool::slice(page, slots[i]).bytes + pipes[i].where().memory_bytes();
            const auto end = page.bytes + (i == 3 ? Pool::bytes + 64 : (i + 1) * Pool::stride);
            assert(start <= end);
            assert(std::all_of(start, end, [](uint8_t b) { return b == 0xa5; }));
            rig.host.close(pipes[i]);
            pool.release(slots[i]);
            rig.finish(hid[i]);
            assert(is(hid[i], Result::done) && hid[i].data == pattern(8, i));
        }
        assert(!pool.used && !rig.bus.translator.aborted && codec.ep[1].out == audio.data);
    }
}

void test_oneup_hub() {
    Rig rig;
    Gadget hub, audio, kb{.speed = Speed::low}, pad{.speed = Speed::low};
    rig.connect_hub(hub, {&audio, &kb, &pad});
    kb.port = 6;
    pad.port = 7;
    InterruptMemory pool{};
    rig.memory = InterruptMemory::bytes;
    Memory page{rig.bus.memory.data(), Bus::address};
    rig.open(hub, 0x81, Type::interrupt, 1, 2048);
    auto &speaker = rig.open(audio, 1, Type::isochronous, 192, 8);
    rig.open(audio, 0x82, Type::isochronous, 96, 8);
    assert(!pool.take(Target{}));
    assert(!pool.take(rig.target(audio, 1, Type::isochronous, 192, 8)));
    assert(!pool.take(rig.target(audio, 1, Type::bulk, 64)));
    assert(!pool.take(rig.target(hub, 0x82, Type::interrupt, 1024, 8)));
    Core::Pipe pipes[4]{};
    Request rx[4]{};
    for (unsigned i = 0; i < 4; ++i) {
        Gadget &g = i < 2 ? kb : pad;
        const uint8_t ep = 0x81 + (i & 1);
        g.ep[ep].packet = 8;
        auto t = rig.target(g, ep, Type::interrupt, 8, 80);
        auto slot = pool.take(t);
        assert(slot == i + 1);
        assert(rig.host.open(pipes[i], t, InterruptMemory::slice(page, slot)));
        rx[i] = bulk(Bytes(8));
        rig.submit(pipes[i], rx[i]);
    }
    auto sound = timed(100, 192, 3);
    assert(rig.host.submit(speaker, sound, 0) == Result::done);
    rig.work();
    rig.run(50000);
    for (unsigned i = 0; i < 4; ++i)
        (i < 2 ? kb : pad).ep[0x81 + (i & 1)].in = {pattern(8, i + 1)};
    rig.finish(sound);
    for (auto &frame : sound.list) assert(frame.result == int(Result::done) && frame.actual == frame.length);
    for (unsigned i = 0; i < 4; ++i) {
        rig.finish(rx[i]);
        assert(is(rx[i], Result::done) && rx[i].data == pattern(8, i + 1));
        rig.host.close(pipes[i]);
        pool.release(i + 1);
    }
    assert(!rig.bus.translator.aborted);
    const auto t = rig.target(kb, 0x81, Type::interrupt, 8, 80);
    for (unsigned i = 1; i <= pool.count; ++i) assert(pool.take(t) == i);
    assert(!pool.take(t));
    pool.release(2);
    assert(pool.take(t) == 2 && !pool.take(t));
}

void test_hardware() {
    Bus bus;
    const auto hw = probe(bus);
    assert(hw.usable && hw.channels == 8 && hw.fifo_words == 4080);
    assert(hw.receive_words + hw.transmit_words + hw.periodic_words <= hw.dma_words());
    bus.at(reg::hardware2) |= 1u << 5; // one device, no hub
    assert(!probe(bus).usable);
    bus.at(reg::id) = 0;
    assert(!probe(bus).usable);
}
} // namespace

int main() {
    StreamCounts counts{};
    for (unsigned i = 0; i < 3000; ++i) counts.add(Result::done, 192, false);
    counts.add(Result::late, 0, false, 8);
    counts.add(Result::late, 0, false);
    counts.add(Result::done, 188, true);
    counts.add(Result::bus_error, 0, false);
    counts.add(Result::no_response, 0, false);
    counts.add(Result::aborted, 0, false);
    assert(counts.completed == 3000 && counts.bytes == 576000 && counts.missed == 9 &&
           counts.failed == 3 && counts.cancelled == 1);
    test_hardware();
    test_control();
    test_bulk();
    test_short();
    test_halt();
    test_toggle();
    test_interrupt();
    test_refusal();
    test_camera_nak();
    test_timeout();
    test_abort();
    test_unplug();
    test_together();
    test_split();
    test_split_interrupt();
    test_oneup_hub();
    test_camera_enumeration();
    test_camera_control_registers();
    test_camera_alternate();
    test_camera_reopen(1);
    test_camera_reopen(8);
    test_isochronous_reservation();
    test_oneup_streams(1);
    test_oneup_streams(8);
    test_oneup_pad();
    test_plan();
    test_slow_hub();
    test_sharing();
    test_isochronous();
    test_isochronous_trouble();
    test_split_isochronous();
    test_suspend();
    test_iso_late_halt();
    test_dma_fence_reset();
    test_split_adjust();
    test_iso_resume_time();
    test_delayed_suspend_irq();
    test_late_channel_halt();
    test_hub_wake();
    test_hub_startup();
    test_replaced();
    test_time();
    std::puts("USB host controller: ok");
}
