#pragma once
#include "oneup_contacts.hpp"

namespace pectin::usb::oneup {

// The virtual endpoint speaks the embedded Top Case contact protocol. These
// identifiers select its 26B131 parser only. No AMIRA descriptors are edited.
constexpr unsigned parser_vendor = 0x05ac, parser_product = 0x0281;
constexpr uint8_t descriptor[] = {
    // Primary application: relative pointer, three buttons, four reserved bytes.
    0x05,1, 0x09,2, 0xa1,1, 0x85,2, 0x09,1, 0xa1,0,
    0x05,9, 0x19,1, 0x29,3, 0x15,0, 0x25,1, 0x75,1, 0x95,3, 0x81,2,
    0x95,5, 0x81,3, 0x05,1, 0x09,0x30, 0x09,0x31, 0x15,0x81, 0x25,127,
    0x75,8, 0x95,2, 0x81,6, 0x95,4, 0x81,3, 0xc0, 0xc0,
    // Touch pad and vendor input collections permit the extended scan data.
    0x05,0x0d, 0x09,5, 0xa1,1, 0x85,0x3f, 0x06,0,0xff, 0x09,0x0c,
    0x15,0, 0x26,0xff,0, 0x75,8, 0x95,16, 0x81,0x22, 0xc0,
    0x06,0,0xff, 0x09,0x0c, 0xa1,1, 0x85,0x44, 0x09,0x0c, 0x75,8,
    0x96,0x6b,5, 0x81,0, 0xc0,
};

// Fixed fields of the device information protocol. The geometry is that of
// the ONE UP in hundredths of a millimetre. See docs/oneup.md for references.
struct Features {
    static constexpr uint8_t id[] = {0, 1};
    static constexpr uint8_t mode[] = {2, 1};
    static constexpr uint8_t family[] = {0xd1, 0x81};
    static constexpr uint8_t version[] = {0xd3, 1, 22, 30, 3, 149, 0, 20, 30, 98, 5, 0, 0};
    static constexpr uint8_t sensor[] = {0xd0, 2, 1, 0, 20, 1, 0, 30, 0, 2, 20, 2, 1, 14, 2, 0};
    static constexpr uint8_t flags[] = {0xa1, 0, 0, 5, 0, 0xfc, 1};
    static constexpr uint8_t surface[] = {0xd9, uint8_t(width_10um), width_10um >> 8, 0, 0,
        uint8_t(height_10um), height_10um >> 8, 0, 0, 0x44, 0xe3, 0x52, 0xff, 0xbd, 0x1e, 0xe4, 0x26};
    static constexpr uint8_t status[] = {0x7f, 0, 0, 0, 0};
    static constexpr uint8_t interval[] = {0xc8, 8};
    struct Field { const uint8_t *bytes; uint8_t length; };
    static constexpr Field fields[] = {
        {family, sizeof family}, {version, sizeof version}, {sensor, sizeof sensor},
        {flags, sizeof flags}, {surface, sizeof surface}, {status, sizeof status},
        {id, sizeof id}, {mode, sizeof mode}, {interval, sizeof interval}
    };
    static constexpr unsigned grouped = 6;
    static constexpr unsigned total = 2 + 2 * grouped + sizeof family + sizeof version +
                                      sizeof sensor + sizeof flags + sizeof surface + sizeof status;
    static_assert(total == 74);
    uint8_t bytes[total];
    unsigned size{};

    // Report 1 selects an entry and returns the payload length excluding its
    // identifier. Report DB is a sequence of length-prefixed complete entries.
    bool get(uint8_t requested, uint8_t selected) noexcept {
        const auto key = requested == 1 ? selected : requested;
        unsigned length = key == 0xdb ? total : 0;
        const uint8_t *value = nullptr;
        for (const auto &f : fields)
            if (f.bytes[0] == key) { length = f.length; value = f.bytes; break; }
        size = 0;
        if (!length) return false;
        if (requested == 1) {
            bytes[0] = 1; bytes[1] = key; bytes[2] = 0;
            bytes[3] = uint8_t(length - 1); bytes[4] = 0;
            size = 5;
        } else if (key == 0xdb) {
            bytes[size++] = key;
            bytes[size++] = 1;
            for (unsigned i = 0; i < grouped; ++i) {
                const auto &f = fields[i];
                bytes[size++] = f.length;
                bytes[size++] = 0;
                for (unsigned k = 0; k < f.length; ++k) bytes[size++] = f.bytes[k];
            }
        } else {
            for (; size < length; ++size) bytes[size] = value[size];
        }
        return true;
    }
};

} // namespace pectin::usb::oneup
