#include "isp_tiles.hpp"
namespace pectin::hevc::isp {
namespace {
// Full 8-bit columns can use all 640 pixels. A 576-pixel step preserves
// 64-byte output alignment at both depths and leaves room for margins
// when the input is cropped. The hardware limits the height to 3072.
constexpr uint32_t max_width=640, wide=576, tall=3008, around=16, least=16;
struct Span { uint32_t begin,size; };
constexpr Span widen(uint32_t from,uint32_t size,uint32_t limit,uint32_t step) noexcept {
    const uint32_t begin=from>around ? (from-around)/step*step : 0u, end=from+size+around;
    return {begin,(end<limit ? end : limit)-begin};
}
// No tile may be smaller than 16 pixels, so the one before gives some away.
constexpr uint32_t next(uint32_t left,uint32_t most) noexcept {
    return left<=most ? left : left-most<least ? most-64u : most;
}
static_assert(wide+2u*around+15u<=max_width && tall+2u*around+1u<=3072u);
static_assert(wide%96u==0 && max_width%128u==0 && least<=96u);

// PiSP specification 7.4 and 7.5.41. On BCM2712 the only downscaler
// is on branch 1. Every tile here spans whole 96-pixel columns, an
// integral number of 2x2 groups and an integral number of chroma pairs.
// Both axes start exactly at a group boundary. As in Raspberry Pi
// libpisp backend_prepare.cpp, the first pixel contributes one complete
// sample (4096) minus the fractional part of the source position (zero).
uint32_t split_half(const Picture &p,Tile (&out)[max_tiles]) noexcept {
    if (p.depth!=10u || p.width!=3840u || p.height!=2160u || p.x || p.y ||
        p.shown_width!=1920u || p.shown_height!=1080u || p.pitch!=3240u*128u) return 0;
    for (const auto stride : p.stride) if (stride%64u || stride<3840u || stride>4096u) return 0;
    static_assert(wide==576u && wide%96u==0 && wide%64u==0 && max_tiles>=7);
    uint32_t n=0;
    for (uint32_t x=0;x<p.width;x+=wide) {
        const auto w=p.width-x<wide ? p.width-x : wide;
        Tile t{};
        // PiSP table 107. Each tile is a complete image to the six-tap
        // resampler. There is no overlap for the unused outer taps.
        // The last retained chroma pair still ends inside this tile.
        t.edge=15u;
        t.input[0]=t.input[1]=x/96u*p.pitch;
        t.input_x=uint16_t(x);
        t.input_width=uint16_t(w);
        t.input_height=uint16_t(p.height);
        for (auto c=0u;c<3u;++c) t.phase_x[c][1]=t.phase_y[c][1]=4096u;
        // PiSP doubles Cb and Cr on input. After downscale there is one
        // original chroma pair per luma sample. Filter only those pairs
        // before selecting every other column and row for 4:2:0.
        for (auto c=1u;c<3u;++c) {
            // Preserve left-sited progressive chroma. In source luma
            // units each output luma centre is at 2*x + 1/2. For Cb/Cr
            // that is 1/4 of a chroma step right and 1/2 a step down.
            t.filter_x[c][1]=1024u;
            t.filter_y[c][1]=2048u;
        }
        // Unity resampling does not change the post-downscale size.
        t.cut_width[1]=t.output_width[1]=uint16_t(w/2u);
        t.cut_height[1]=t.output_height[1]=uint16_t(p.shown_height);
        t.output_x[1]=uint16_t(x/2u);
        t.output[0][1]=t.output[1][1]=x;   // x/2 16-bit samples
        out[n++]=t;
    }
    return n;
}
}
uint32_t split(const Picture &p,Tile (&out)[max_tiles]) noexcept {
    if (p.half) return split_half(p,out);
    const bool deep=p.depth==10u;
    // 16 bytes hold 12 samples of 10 bits. Tiles start only at such a boundary.
    const uint32_t bytes=deep ? 2u : 1u, step=deep ? 12u : 16u, column=deep ? 96u : 128u;
    if ((!deep && p.depth!=8u) || p.width>4096u || p.height>4096u || p.pitch%128u ||
        ((p.width|p.height|p.x|p.y|p.shown_width|p.shown_height)&1u) ||
        p.shown_width<least || p.shown_height<least || p.x>p.width || p.shown_width>p.width-p.x ||
        p.y>p.height || p.shown_height>p.height-p.y) return 0;
    for (const auto stride : p.stride) if (stride%16u || stride<p.shown_width*bytes) return 0;
    // The converter enables only input and output 0. No filter needs a
    // neighbouring column. A full-width tile can use five whole 8-bit
    // columns or six 10-bit ones. The final tile is also an exact number
    // of columns. Keep the original margins for partial and cropped inputs.
    const bool columns=p.shown_width==p.width && p.width%column==0;
    const uint32_t span=columns && !deep ? max_width : wide;
    uint32_t n=0;
    for (uint32_t y=0,h;y<p.shown_height;y+=h) {
        h=next(p.shown_height-y,tall);
        const auto v=widen(p.y+y,h,p.height,2u);
        for (uint32_t x=0,w;x<p.shown_width;x+=w) {
            w=next(p.shown_width-x,span);
            const auto u=columns ? Span{x,w} : widen(p.x+x,w,p.width,step);
            const uint32_t from=u.begin/column*p.pitch+(deep ? u.begin%column/3u*4u : u.begin%column);
            const uint32_t left=p.x+x-u.begin, top=p.y+y-v.begin;
            Tile t{};
            t.edge=uint8_t((x ? 0u : 1u)|(x+w<p.shown_width ? 0u : 2u)|(y ? 0u : 4u)|(y+h<p.shown_height ? 0u : 8u));
            t.input[0]=from+v.begin*128u;
            t.input[1]=from+v.begin/2u*128u;
            t.input_x=uint16_t(u.begin);
            t.input_y=uint16_t(v.begin);
            t.input_width=uint16_t(u.size);
            t.input_height=uint16_t(v.size);
            t.cut_left[0]=uint16_t(left);
            t.cut_right[0]=uint16_t(u.size-left-w);
            t.cut_top[0]=uint16_t(top);
            t.cut_bottom[0]=uint16_t(v.size-top-h);
            t.cut_width[0]=t.output_width[0]=uint16_t(w);
            t.cut_height[0]=t.output_height[0]=uint16_t(h);
            t.output_x[0]=uint16_t(x);
            t.output_y[0]=uint16_t(y);
            t.output[0][0]=y*p.stride[0]+x*bytes;
            t.output[1][0]=y/2u*p.stride[1]+x*bytes;
            out[n++]=t;
        }
    }
    return n;
}
uint32_t split(const Raw &p,Tile (&out)[max_tiles]) noexcept {
    // Both sides have two bytes for each pixel, and start on a 64-byte boundary.
    constexpr uint32_t bytes=2u, step=64u/bytes;
    if (p.width>4096u || p.height>tall || ((p.width|p.height)&1u) || p.width<least || p.height<least ||
        p.input_stride%64u || p.input_stride<p.width*bytes || p.output_stride%64u || p.output_stride<p.width*bytes) return 0;
    uint32_t n=0;
    for (uint32_t x=0,w;x<p.width;x+=w) {
        w=next(p.width-x,wide);
        const auto u=widen(x,w,p.width,step);
        Tile t{};
        t.edge=uint8_t(12u|(x ? 0u : 1u)|(x+w<p.width ? 0u : 2u));
        t.input[0]=u.begin*bytes;
        t.input_x=uint16_t(u.begin);
        t.input_width=uint16_t(u.size);
        t.input_height=t.cut_height[0]=t.output_height[0]=uint16_t(p.height);
        t.cut_left[0]=uint16_t(x-u.begin);
        t.cut_right[0]=uint16_t(u.size-(x-u.begin)-w);
        t.cut_width[0]=t.output_width[0]=uint16_t(w);
        t.output_x[0]=uint16_t(x);
        t.output[0][0]=x*bytes;
        out[n++]=t;
    }
    return n;
}
}
