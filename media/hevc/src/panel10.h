// Progressive Main 10 SAND, 3840 x 2160, to left-sited x420, 1920 x 1080.
// Each 128-byte stripe holds 32 triples of ten-bit samples. Lane arithmetic
// matches the PiSP panel filter, including the low two fractional bits.
#ifndef MHE_PANEL10_H
#define MHE_PANEL10_H
#include "engine.h"
#include <arm_neon.h>

enum { panel_pitch = 3240 * 128, panel_chroma = 2160 * 128, panel_bytes = 40 * panel_pitch };
struct panel_triple { uint16x8_t a, b, c; };

static inline struct panel_triple panel_unpack(const uint8_t *src) {
    const uint16x8_t mask = vdupq_n_u16(1023);
    const uint32x4_t lo = vreinterpretq_u32_u8(vld1q_u8(src));
    const uint32x4_t hi = vreinterpretq_u32_u8(vld1q_u8(src + 16));
    const uint16x8_t a = vuzp1q_u16(vreinterpretq_u16_u32(lo), vreinterpretq_u16_u32(hi));
    const uint16x8_t b = vshrn_high_n_u32(vshrn_n_u32(lo, 10), hi, 10);
    const uint16x8_t c = vshrq_n_u16(vuzp2q_u16(vreinterpretq_u16_u32(lo), vreinterpretq_u16_u32(hi)), 4);
    return (struct panel_triple){vandq_u16(a, mask), vandq_u16(b, mask), vandq_u16(c, mask)};
}
static inline struct panel_triple panel_vertical(const uint8_t *src) {
    const struct panel_triple u = panel_unpack(src), v = panel_unpack(src + 128);
    return (struct panel_triple){vaddq_u16(u.a, v.a), vaddq_u16(u.b, v.b), vaddq_u16(u.c, v.c)};
}
static inline uint16x8_t panel_box(uint16x8_t a, uint16x8_t b) {
    return vshlq_n_u16(vaddq_u16(a, b), 4);
}
static inline uint32x4_t panel_left(uint16x8_t a, uint16x8_t b) {
    // a and b are each a vertical sum. Horizontal weights 3/4 and 1/4
    // preserve chroma siting. Round half up on PiSP's quarter-code grid.
    return vreinterpretq_u32_u16(vshlq_n_u16(vrhaddq_u16(vmulq_n_u16(a, 3), b), 4));
}
static inline void panel_samples(const uint8_t *src, uint8_t *dst, bool uv) {
    const struct panel_triple p = panel_vertical(src), q = panel_vertical(src + 32);
    const uint16x8_t ae = vuzp1q_u16(p.a, q.a), ao = vuzp2q_u16(p.a, q.a);
    const uint16x8_t be = vuzp1q_u16(p.b, q.b), bo = vuzp2q_u16(p.b, q.b);
    const uint16x8_t ce = vuzp1q_u16(p.c, q.c), co = vuzp2q_u16(p.c, q.c);
    if (!uv) {
        const uint16x8x3_t y = {{panel_box(ae, be), panel_box(ce, ao), panel_box(bo, co)}};
        vst3q_u16((uint16_t *)dst, y);
    } else {
        const uint32x4x3_t cbcr = {{
            panel_left(vtrn1q_u16(ae, be), vtrn1q_u16(ce, ao)),
            panel_left(vtrn1q_u16(bo, co), vtrn2q_u16(ae, be)),
            panel_left(vtrn2q_u16(ce, ao), vtrn2q_u16(bo, co))}};
        vst3q_u32((uint32_t *)dst, cbcr);
    }
}
static inline void panel_plane(const uint8_t *base, uint8_t *out, size_t stride, unsigned rows, bool uv) {
    for (unsigned y = 0; y < rows; ++y) {
        for (unsigned x = 0; x < 40; ++x) {
            const uint8_t *s = base + x * panel_pitch + y * 256;
            uint8_t *d = out + y * stride + x * 96;
            if (rows - y > 3) {
                for (unsigned off = 0; off < 256; off += 64) __builtin_prefetch(s + 3 * 256 + off, 0, 1);
            }
            panel_samples(s, d, uv);
            panel_samples(s + 64, d + 48, uv);
        }
    }
}

struct panel_output {
    uint8_t *base, *plane[2];
    size_t size, stride[2];
};
static bool panel_input(const struct mhe_info *i, const struct mhe_columns *c) {
    return i && c && c->base && !c->x && !c->y && i->width == 1920 && i->height == 1080 &&
        i->depth == 10 && !i->full_range && c->pitch == panel_pitch && c->chroma == panel_chroma &&
        c->bytes == panel_bytes && !((uintptr_t)c->base & 63) && (uintptr_t)c->base <= UINTPTR_MAX - panel_bytes;
}
static bool panel_write(const struct mhe_info *i, const struct mhe_columns *c, const struct panel_output *o) {
    if (!panel_input(i, c) || !o || !o->base) return false;
    const uintptr_t start = (uintptr_t)o->base, src = (uintptr_t)c->base;
    if ((start & 63) || !o->size || o->size > UINTPTR_MAX - start ||
        (src < start + o->size && start < src + panel_bytes)) return false;
    size_t end = 0;
    for (unsigned k = 0; k < 2; ++k) {
        const uintptr_t dst = (uintptr_t)o->plane[k];
        const size_t stride = o->stride[k];
        if (dst < start || ((dst | stride) & 63) || stride < 3840 || stride > 4096) return false;
        const size_t off = dst - start;
        if ((!k && off && off != 512) || off < end || off > o->size) return false;
        const size_t span = stride * (1080u >> k);
        if (span > o->size - off) return false;
        end = off + span;
    }
    panel_plane(c->base, o->plane[0], o->stride[0], 1080, false);
    panel_plane(c->base + panel_chroma, o->plane[1], o->stride[1], 540, true);
    return true;
}
#endif
