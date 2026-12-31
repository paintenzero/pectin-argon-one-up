// Hardware-free PiSP test. Spatial coverage and initial phase are checked
// separately from the quality of the actual filter on a CM5.
#include "isp.cpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <vector>
namespace pectin::hevc::isp {
namespace {
using namespace test;
constexpr Picture picture={10,3840,2160,3240*128,0,0,1920,1080,{3840,3840},true};
void geometry(const Picture &p) {
    Tile tiles[max_tiles]{};
    const auto n=split(p,tiles);
    assert(n==7);
    for (unsigned plane=0;plane<2;plane++) {
        const unsigned in_h=2160>>plane, out_h=1080>>plane;
        std::vector<uint8_t> in(in_h*3840);
        std::vector<uint8_t> out(out_h*p.stride[plane]);
        for (unsigned i=0;i<n;++i) {
            const auto &t=tiles[i];
            assert(t.edge==15u);
            assert(!t.output[plane][0] && t.input_x==576u*i && t.input_y==0u);
            assert(t.input_width==(i==6u ? 384u : 576u) && t.input_height==2160u);
            assert(!t.cut_left[1] && !t.cut_right[1] && !t.cut_top[1] && !t.cut_bottom[1]);
            assert(t.cut_width[1]==t.output_width[1] && t.cut_height[1]==t.output_height[1]);
            assert(t.output_x[1]*2u==t.input_x && !t.output_y[1] && !(t.output_x[1]%32));
            assert(t.output_width[1]*2u==t.input_width && t.output_height[1]==1080);
            assert(!(t.input[plane]%128) && !(t.output[plane][1]%64));
            for (unsigned c=0;c<3;c++) {
                assert(!t.phase_x[c][0] && !t.phase_y[c][0]);
                assert(!t.filter_x[c][0] && !t.filter_y[c][0]);
                assert(t.filter_x[c][1]==(c ? 1024u : 0u));
                assert(t.filter_y[c][1]==(c ? 2048u : 0u));
                assert(t.phase_x[c][1]==4096 && t.phase_y[c][1]==4096);
                const auto *raw=reinterpret_cast<const unsigned char *>(&t);
                assert(raw[70+c*4]==0 && raw[71+c*4]==16);
                assert(raw[82+c*4]==0 && raw[83+c*4]==16);
            }
            // Reconstruct source sample positions from the actual byte offsets.
            // Each chroma pair has independent Cb and Cr components.
            for (unsigned y=0;y<out_h;++y) for (unsigned x=0;x<t.output_width[1];++x) {
                unsigned dx=t.output_x[1]+x;
                size_t d=t.output[plane][1]+y*p.stride[plane]+2*x;
                assert(d==y*p.stride[plane]+2*dx && d+1<out.size());
                assert(!out[d]++ && !out[d+1]++);
                for (unsigned q=0;q<4;q++) {
                    const unsigned k=plane ? (x/2*4+(q%2)*2+x%2) : 2*x+q%2;
                    const unsigned r=2*y+q/2;
                    const unsigned a=t.input[plane]+k/96*p.pitch+r*128+k%96/3*4;
                    const unsigned actual_x=a/p.pitch*96+a%128/4*3+k%3;
                    const unsigned actual_y=a%p.pitch/128;
                    assert(actual_x==(plane ? dx/2*4+(q%2)*2+dx%2 : dx*2+q%2));
                    assert(actual_y==r && r<in_h && actual_x<3840);
                    assert(!in[actual_y*3840+actual_x]++);
                }
            }
        }
        for (auto c:in) assert(c==1);
        for (unsigned i=0;i<out.size();++i) assert(out[i]==(i%p.stride[plane]<3840));
    }
}
// Check the enabled taps at every output chroma pair, including the
// last one in each tile. The PiSP expands a 4:2:0 channel by pixel
// doubling, so an exact 2:1 box maps it back to its original samples.
void chroma(const Job &j) {
    Tile tiles[max_tiles]{};
    const auto count=split(j.picture,tiles);
    assert(count==7);
    auto sample=[](unsigned x,unsigned y,unsigned c) -> uint64_t {
        return ((x*59u+y*41u+x*y*3u+c*227u)&1023u)*64u;
    };
    for (unsigned i=0;i<count;i++) {
        const auto &t=tiles[i];
        assert(t.edge==15u && t.output_width[1]==t.cut_width[1] && t.output_height[1]==t.cut_height[1]);
        for (auto c:{1u,2u}) {
            const unsigned h=sim.at(0x1838+(t.filter_x[c][1]>>8)*12);
            const unsigned v=sim.at(0x1838+(t.filter_y[c][1]>>8)*12);
            for (unsigned y=0;y<t.output_height[1];y+=2) for (unsigned x=0;x<t.output_width[1];x+=2) {
                assert(x+1<t.cut_width[1] && y+1<t.cut_height[1]);
                const unsigned column=t.input_x/2+x;
                assert(column==t.output_x[1]+x);
                const auto a=sample(column,y,c),b=sample(column+1,y,c);
                const auto d=sample(column,y+1,c),e=sample(column+1,y+1,c);
                const auto top=(a*(h&0xffffu)+b*(h>>16))/1024;
                const auto bottom=(d*(h&0xffffu)+e*(h>>16))/1024;
                const auto value=(top*(v&0xffffu)+bottom*(v>>16))/1024;
                // Progressive HEVC type 0, left on each luma pair and
                // midway between the rows. The new chroma centre is at
                // (1/4, 1/2) in the four original chroma samples.
                assert(value==(3*a+b+3*d+e)/8);
            }
        }
    }
}
void registers() {
    Job j{picture,{0x1000,0x31000},{0xb0000,0x600000},0x1000000,7};
    for (unsigned rev=0;rev<2;++rev) {
        line={}; regs={}; sim={}; sim.tiles=7;
        sim.at(0)=0x02252700+rev;
        assert(start());
        uint32_t us=0;
        assert(run(j,us) && us==9000u);
        assert(sim.at(0xb4)==0x92001 && sim.at(0xb0)==0);
        assert(sim.at(0x1830)==0x10001000);
        for (unsigned n=0;n<16;n++) {
            assert(!sim.at(0x1834+12*n) && !sim.at(0x183c+12*n));
            const uint32_t center=sim.at(0x1838+12*n);
            assert((center&0xffffu)==64*(16-n));
            assert((center>>16)==64*n);
        }
        assert(sim.at(0x1764)==0x20002000 && sim.at(0x1768)==0x08000800);
        chroma(j);
        assert(sim.at(0xbc)==(2160u<<16|3840u) && sim.at(0xc0)==0x60000211);
        assert(sim.at(0x1910)==(1080u<<16|1920u) && sim.at(0x1914)==0x40000213);
        assert(sim.at(0x1918)==3840u && sim.at(0x191c)==3840u);
        assert(!sim.at(0x1920) && sim.at(0x1924)==0xffff0000 && sim.at(0x1928)==0xffff0000);
        assert(is(0x90,j.output[0]) && is(0x98,j.output[1]) && is(0xa0,0));
        assert(is(0x78,0) && is(0x80,0) && is(0x88,0));
        for (auto index:{0x90u,0x98u,0x1764u,0x1768u,0x1830u,0x1838u,0x1868u,0x1898u,0x1910u,0x1914u,0x1918u,0x191cu,0xb4u,0x78u}) {
            sim.corrupt_at=index; sim.corrupt=true;
            assert(!run(j,us) && sim.submitted==1);
        }
        sim.corrupt=false;
        auto native=j;
        native.picture.half=false;
        native.picture.shown_width=3840; native.picture.shown_height=2160;
        native.picture.stride[0]=native.picture.stride[1]=7680;
        assert(run(native,us) && us==9000);
        assert(sim.at(0xb4)==0x40001 && sim.at(0x18f4)==(2160u<<16|3840u));
        assert(is(0x78,j.output[0]) && is(0x80,j.output[1]) && is(0x90,0) && is(0x98,0));
    }
}
}
void half_checks() {
    geometry(picture);
    auto extra=picture;
    extra.stride[0]=3968; extra.stride[1]=4096;
    geometry(extra);
    Tile out[max_tiles];
    auto p=picture;
    for (auto *value:{&p.depth,&p.width,&p.height,&p.pitch,&p.x,&p.y,&p.shown_width,&p.shown_height,
                      &p.stride[0],&p.stride[1]}) {
        const auto old=*value;
        for (auto bad:{old-1,old+1,0xffffffffu}) {
            *value=bad;
            assert(!split(p,out));
        }
        *value=old;
    }
    registers();
}
}
int main() {
    pectin::hevc::isp::half_checks();
    std::puts("PASS exact half-size geometry, 24,883,200 source samples, even chroma pairs, padding, branch and register checks");
}
