// Compare every active output word with independently unpacked scalar 10-bit samples.
#include "../../media/hevc/src/panel10.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned read10(const uint8_t *base, unsigned row, unsigned x) {
    const size_t index = (x / 96u) * 414720u + row * 128u + ((x % 96u) / 3u) * 4u;
    uint32_t v;
    memcpy(&v, base + index, 4);
    return (v >> ((x % 3u) * 10u)) & 1023;
}
static void same(const uint8_t *b, size_t n) {
    for (size_t j=0;j<n;j++) assert(b[j]==0x55);
}
static size_t test(struct mhe_info i, struct mhe_columns c, struct panel_output o) {
    memset(o.base, 0x55, o.size);
    assert(panel_write(&i, &c, &o));
    size_t count=0;
    for (unsigned p=0; p<2; ++p) {
        const uint8_t *base=c.base+(p?c.chroma:0);
        const uint8_t *prior = p ? o.plane[0]+1080u*o.stride[0] : o.base;
        same(prior, o.plane[p]-prior);
        for (unsigned row=0;row<(1080u>>p);++row) {
            uint8_t *out=o.plane[p]+row*o.stride[p];
            for (unsigned x=0;x<1920;++x) {
                unsigned l=2*x-(p&x),r=l+1+p;
                unsigned left=read10(base,2*row,l)+read10(base,2*row+1,l);
                unsigned right=read10(base,2*row,r)+read10(base,2*row+1,r);
                unsigned v=(p?(3*left+right+1)/2:left+right)*16;
                assert(((const uint16_t*)out)[x]==v);
                ++count;
            }
            same(out+3840,o.stride[p]-3840);
        }
    }
    const uint8_t *last=o.plane[1]+540u*o.stride[1];
    same(last,o.base+o.size-last);
    return count;
}

int main(void) {
    uint8_t *raw=aligned_alloc(64,panel_bytes);
    const size_t n=512+4096*1620+128;
    uint8_t *out=aligned_alloc(64,n);
    assert(raw && out);
    const struct mhe_columns input={raw,panel_bytes,panel_pitch,panel_chroma,0,0};
    const struct mhe_info info={1920,1080,10,0};
    const struct panel_output output={out,{out+512,out+512+3840*1080},n,{3840,3840}};
    size_t count=0;
    unsigned s=120;
    for (unsigned iv=0;iv<7;iv++) {
        for (size_t j=0;j<panel_bytes;j+=4) {
            s=s*1664525u+1013904223u;
            uint32_t v=iv?iv==1?~0u:s^(s>>13):0;
            memcpy(raw+j,&v,4);
        }
        struct panel_output p=output;
        p.stride[0]=3840+(iv%5)*64;
        p.stride[1]=3840+((4+iv)%5)*64;
        p.plane[0]=out+((iv&1)?512:0);
        p.plane[1]=p.plane[0]+p.stride[0]*1080+(iv%3)*64;
        count+=test(info,input,p);
    }
    memset(out,0x55,n);
    unsigned bad=0;
#define REFUSE(condition) do { struct mhe_info i=info;struct mhe_columns c=input;struct panel_output p=output;condition;assert(!panel_write(&i,&c,&p));++bad; }while(0)
    REFUSE(i.width=1921); REFUSE(i.height=1079); REFUSE(i.depth=8); REFUSE(i.full_range=1);
    REFUSE(c.base=0); REFUSE(c.base++); REFUSE(c.pitch++); REFUSE(c.chroma--);
    REFUSE(c.bytes--); REFUSE(c.bytes++); REFUSE(c.x=2); REFUSE(c.y=2);
    REFUSE(c.base=out); REFUSE(c.base=(void*)(UINTPTR_MAX-63));
    REFUSE(p.base=0); REFUSE(p.base++); REFUSE(p.size=SIZE_MAX);
    REFUSE(p.plane[0]=out+64); REFUSE(p.plane[0]=NULL); REFUSE(p.plane[1]=NULL);
    REFUSE(p.plane[1]-=64); REFUSE(p.plane[1]+=1); REFUSE(p.size=6221311);
    REFUSE(p.stride[0]=3839); REFUSE(p.stride[1]=4160); REFUSE(p.stride[1]=SIZE_MAX);
    REFUSE(p.plane[1]=(void*)(UINTPTR_MAX-63));
    same(out,n);
    printf("PASS %zu exact words over both offsets, five aligned strides, padding and %u rejected layouts\n",count,bad);
    free(out);
    free(raw);
}
