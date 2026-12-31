/* mfws.h - GPU back end for the Metal stand-in's WindowServer compositor
 * (graphics/metal/device.m, _rvDraw).
 *
 * The stand-in decodes every WindowServer draw itself (pipeline class,
 * vertices in window pixels, textures, blend state, clip) and rasterises it
 * on the CPU. mfws takes the same decoded draw and runs it on the V3D
 * instead: draws to one target are batched into one binning/render job,
 * which is submitted when the target changes, when a draw has to go to the
 * CPU, or at the end of the render encoder.
 *
 * Header kept free of system includes beyond <stdint.h>: it is included by
 * the stand-in, which builds with -nostdinc and its own minimal headers. */
#ifndef MFWS_H
#define MFWS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fragment kinds; the values equal the stand-in's RV_FS_*. Shorthands for
 * the stage model below (mfws_draw.fs != 0 selects them). */
enum {
   MFWS_FS_COLOR = 1,         /* vertex colour */
   MFWS_FS_TEX = 2,           /* texture0 * colour */
   MFWS_FS_TEX_ALPHA = 3,     /* texture0.a (broadcast) * colour */
   MFWS_FS_TEX_MASK = 4,      /* texture0 * texture1.a * colour */
   MFWS_FS_SHADOW_ALPHA = 5,  /* (0, 0, 0, texture0.a) */
};

/* Stage model (QuartzCore texture stages, the stand-in's RV_FS_QC):
 *   COLOR   colour
 *   IMG     in0 * colour
 *   MUA     in0 * colour * in1.a
 *   M1A     in0 * colour * (1 - in1.a)
 *   SHADOW  (0, 0, 0, in0.a)
 * Stage s reads texture s at texcoords (u_s, v_s). */
enum {
   MFWS_OP_COLOR = 0, MFWS_OP_IMG = 1, MFWS_OP_MUA = 2, MFWS_OP_M1A = 3, MFWS_OP_SHADOW = 4,
   MFWS_OP_PNC = 5,           /* colour * in0.a * (1 - in1.a) */
   MFWS_OP_BDS = 6,           /* mix(in1, destination, in0.a) */
   MFWS_OP_GLASS = 7,         /* the stand-in's Liquid Glass fallback (RV_FS_GLASS), shape in glass[] */
   MFWS_OP_BVC = 8,           /* vibrant_color_matrix(in0, in1): vcm of in1 weighted by in0.a * colour.a */
   MFWS_OP_VCM = 9,           /* vcm of the destination weighted by in0.a * colour.a */
   MFWS_OP_LRP = 10,          /* mix(in1, in0, colour.a) */
   MFWS_OP_ADD = 11,          /* in1 + in0 */
   MFWS_OP_SPL = 12,          /* colour * in0.a */
   MFWS_OP_S1A = 13,          /* colour * (1 - in0.a) */
   MFWS_OP_BLUR = 14,         /* multi-tap blur on tex[0]: blur_off/blur_w/blur_edr/blur_taps/blur_div_a */
   MFWS_OP_VBLUR = 15,        /* variable_blur_frag using summed-area table in tex[0], optional mask in tex[1] */
   MFWS_OP_SDF_OUT = 16,      /* float SDF pass: write raw (d, nx, ny, 1) to RGBA16F (+ optional MFWS_BLEND_SDFU) */
   MFWS_OP_SDF_RIM = 17,      /* sdf_rim (RV_TF_RIM): anti-aliased band 0..hk[0] of field/SDF * colour */
   MFWS_OP_SDF_DKF = 18,      /* sdf_diffuse_kf_highlight (RV_TF_DKF): 4-band glass rim highlight (hk[28]) */
   MFWS_OP_COPY_CLAMP = 19,   /* raw copy / blit / clamped or mirrored backdrop capture from tex[0] */
   MFWS_OP_GLASS_TEX = 20,    /* texture-backed Liquid Glass (RV_FS_GLASS_TEX): tex[1]=SDF, optional tex[0]=backdrop */
   MFWS_OP_CS_CAP_DS = 21,    /* Kbdsd_TimgXh_Isrc downsampled backdrop capture (1 / 4 / 16 zero-OOB bilinear taps) */
   MFWS_OP_CS_BLUR = 22,      /* QuartzCore compute blur/copy/downsample (blur_copy, narrow_blur_N, downsample_N) */
   MFWS_OP_HDR_BACKDROP_QUARTER = 23, /* RGBA16F capture with four ordered quarter-weight taps */
   MFWS_OP_COUNT
};
/* Stage inputs; t = the texel as the stand-in decodes it (premultiplied RGBA) */
enum {
   MFWS_IN_TEX = 0,   /* t */
   MFWS_IN_XRG,       /* (t.rgb, 1) */
   MFWS_IN_AAAA,      /* t.aaaa */
   MFWS_IN_RRRR,      /* t.rrrr */
   MFWS_IN_RRRG,      /* t.rrrg */
   MFWS_IN_BLK,       /* (0, 0, 0, 1) */
   MFWS_IN_WHT,       /* (1, 1, 1, 1) (also: textured input with no texture) */
   MFWS_IN_ZERO,      /* (0, 0, 0, 0) */
   MFWS_IN_CIR,       /* anti-aliased unit disc coverage at (u, v) */
   MFWS_IN_SQR,       /* anti-aliased [-1,1]^2 square coverage */
   MFWS_IN_DST,       /* the destination pixel (framebuffer fetch) */
   MFWS_IN_RRG,       /* rr_gaussian_image coverage, params st[s][0..6] */
   MFWS_IN_RSD,       /* rect_sdf_image coverage, params st[s][0..1] */
   MFWS_IN_GGGG,      /* t.gggg */
   MFWS_IN_BBBB,      /* t.bbbb */
   MFWS_IN_INV,       /* 1 - t */
   MFWS_IN_AAA1,      /* (t.aaa, 1) */
   MFWS_IN_RRR1,      /* (t.rrr, 1) */
   MFWS_IN_REF,       /* rect_field_image coverage */
   MFWS_IN_DFR,       /* texture-encoded SDF from RGB, params st[s][0..3] */
   MFWS_IN_DFA,       /* texture-encoded SDF from Alpha, params st[s][0..1] */
   MFWS_IN_SXR,       /* (t.gra, 1) */
   MFWS_IN_SAR,       /* t.grab */
   MFWS_IN_ARA,       /* t.abgr */
   MFWS_IN_ARX,       /* (t.abg, 1) */
   MFWS_IN_COUNT
};
/* Surface formats, decoded like the stand-in's pectin_read_px_bgra_a */
enum {
   MFWS_FMT_BGRA8 = 0,        /* MTLPixelFormatBGRA8Unorm(_sRGB) 80/81 */
   MFWS_FMT_RGBA8 = 1,        /* RGBA8Unorm(_sRGB) 70/71 */
   MFWS_FMT_R8 = 2,           /* A8 (1), R8 (10/11): (v, v, v, v); textures only */
   MFWS_FMT_RG8 = 3,          /* RG8 (30/31): gray and alpha, read as (r, r, r, g); textures only */
   MFWS_FMT_XR10 = 4,         /* BGR10_XR(_sRGB) 554/555: 10:10:10 extended range, no alpha */
   MFWS_FMT_RGBA16F = 5,      /* RGBA16Float 115, linear -> sRGB 8-bit; textures only */
   MFWS_FMT_RGBA16F_RAW = 6,  /* RGBA16Float 115, raw linear fp16 (rv_sample_h4 / blur); textures only */
   MFWS_FMT_RGBA32F = 7,      /* RGBA32Float (16 bpp): summed-area table for MFWS_OP_VBLUR; textures only */
   MFWS_FMT_XR10_2P = 8,      /* RGB10A8_2P_XR10 (550/551) with plane-1 A8 alpha at alpha_off/alpha_pitch */
   MFWS_FMT_XR10_1P = 9,      /* RGB10A8_2P_XR10 (550/551) without plane-1 alpha (black -> transparent) */
   MFWS_FMT_RGBA16U = 10,     /* RGBA16Unorm (110, 8 bpp): high byte of each 16-bit channel; textures only */
   MFWS_FMT_BGR10A2 = 11,     /* BGR10A2Unorm (94): textures; an HDR display as target of COPY_CLAMP and clears */
   /* 8-bit 4:2:2 Y'CbCr, one plane, 2 bytes per pixel, one 32-bit word per pixel pair; textures only.
    * Each texel is converted first - its own Y', chroma interpolated at the texel centre between the
    * pair centres, RGB = sat(ycc * (Y', Cb, Cr, 1)) (struct mfws_surface.ycc), alpha 1 - and the
    * filter then runs on RGB (mfws.c fetch_ycc; matches Apple GPUs, host-verify/ycc_oracle). */
   MFWS_FMT_YCC422 = 12,      /* Cb Y'0 Cr Y'1: '2vuy', BGRG422 (241), YCBCR8_422_1P_REV (562) */
   MFWS_FMT_YCC422_YF = 13,   /* Y'0 Cb Y'1 Cr: 'yuvs'/'yuvf', GBGR422 (240), YCBCR8_422_1P (501) */
   /* 8-bit Y'CbCr, two planes (QuartzCore's textures of '420v'/'420f' = YCBCR8_420_2P (500), '422v' =
    * YCBCR8_422_2P (502), '444v' = YCBCR8_444_2P (503) surfaces); textures only. Plane 0: Y', 1 byte per
    * pixel at pitch. Plane 1: Cb Cr byte pairs, c_width x c_height samples, at alpha_off / alpha_pitch
    * in the same memory. Each texel is converted first - its own Y', chroma bilinear on plane 1 at the
    * texel centre ((x + 0.5) * c_width / width - 0.5, the same vertically), clamped to the edge - then
    * the filter runs on RGB (mfws.c fetch_ycc2p; host-verify/ycc2p_oracle vs M5 Max). */
   MFWS_FMT_YCC_2P = 14,
   MFWS_FMT_X420 = 15, /* 10-bit video range in high bits of little-endian 16-bit words */
   MFWS_FMT_RG16U = 16, /* RG16Uint (63, 4 bpp): zero clears for AIR targets; never a texture (the pipeline key has 4 bits) */
};
static inline int mfws_fmt_ycc_planes(int fmt)
{
   return fmt == MFWS_FMT_YCC_2P || fmt == MFWS_FMT_X420;
}
static inline int mfws_fmt_is_ycc(int fmt)
{
   return fmt == MFWS_FMT_YCC422 || fmt == MFWS_FMT_YCC422_YF || mfws_fmt_ycc_planes(fmt);
}
/* formats with a second plane (struct mfws_surface alpha_off / alpha_pitch / alpha_cpu) */
static inline int mfws_fmt_has_plane1(int fmt)
{
   return fmt == MFWS_FMT_XR10_2P || mfws_fmt_ycc_planes(fmt);
}
/* struct mfws_surface.ycc for an 8-bit Y'CbCr texture.
 * raw: the Metal 4:2:2 formats GBGR422 / BGRG422 (no conversion: R = Cr, G = Y', B = Cb).
 * Else the conversion Apple GPUs apply to the YCBCR8 formats: luma/chroma coefficients kr, kb
 * (BT.601 0.299/0.114, BT.709 0.2126/0.0722, SMPTE 240M 0.212/0.087, BT.2020 0.2627/0.0593) and
 * video range (Y' 16..235, C 16..240 around 128) or full range (Y' 0..255, C around 128). */
static inline void mfws_ycc_matrix(float m[12], int raw, double kr, double kb, int full)
{
   if (raw) {
      static const float id[12] = { 0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0 };
      for (int i = 0; i < 12; i++) m[i] = id[i];
      return;
   }
   const double kg = 1.0 - kr - kb;
   /* Y' = ys * Y + yo, C' = cs * C + co with Y, C the stored byte / 255 */
   const double ys = full ? 1.0 : 255.0 / 219.0, yo = full ? 0.0 : -16.0 / 219.0;
   const double cs = full ? 1.0 : 255.0 / 224.0, co = full ? -128.0 / 255.0 : -128.0 / 224.0;
   const double rcr = 2.0 * (1.0 - kr), bcb = 2.0 * (1.0 - kb);
   const double gcb = -2.0 * kb * (1.0 - kb) / kg, gcr = -2.0 * kr * (1.0 - kr) / kg;
   const double row[3][2] = { { 0.0, rcr }, { gcb, gcr }, { bcb, 0.0 } }; /* (cb, cr) per output */
   for (int r = 0; r < 3; r++) {
      const double a = row[r][0], c = row[r][1];
      m[r * 4 + 0] = (float)ys;
      m[r * 4 + 1] = (float)(a * cs);
      m[r * 4 + 2] = (float)(c * cs);
      m[r * 4 + 3] = (float)(yo + (a + c) * co);
   }
}
/* Texture functions on stage 0 (op IMG only; the stand-in's RV_TF_*) */
enum { MFWS_TF_NONE = 0, MFWS_TF_LUMC = 1, MFWS_TF_CM3 = 2, MFWS_TF_SDRN = 3, MFWS_TF_MIX = 4,
       MFWS_TF_GAIN = 5, MFWS_TF_CMA = 6, MFWS_TF_CM3NB = 7, MFWS_TF_CM4 = 8 };
/* Blend modes (mfws_draw.blend) */
enum { MFWS_BLEND_NONE = 0, MFWS_BLEND_SOVER = 1, MFWS_BLEND_STATE = 2, MFWS_BLEND_PLUS_DARKER = 3,
       MFWS_BLEND_VCM = 4 /* vibrant_color_matrix_sover of the destination ("Bvcm") */,
       MFWS_BLEND_CDG = 5 /* ColorDodge premultiplied ("Bcdg") */,
       MFWS_BLEND_SDFU = 6 /* ShaderUtils::sdf_union smooth min ("Bdfu", MFWS_OP_SDF_OUT only) */,
       MFWS_BLEND_DRK = 7 /* UberShader Darken premultiplied ("Bdrk", blend_function 30) */,
       MFWS_BLEND_ADC = 8 /* peak-limited addition ("Badc", blend_function 61) */ };

/* Same layout as the stand-in's RvVert. */
struct mfws_vertex {
   float x, y;                /* window pixels, y down */
   float u0, v0, u1, v1;
   float r, g, b, a;          /* premultiplied */
};

struct mfws_surface {
   uint32_t handle;           /* kernel BO handle on the shared connection (0 = CPU-only staging upload) */
   uint32_t surface_id;       /* the IOSurface it belongs to, which can have several handles (0 = none) */
   uint32_t va;               /* GPU address of BO byte 0 */
   uint32_t bo_offset;        /* byte offset within the BO (e.g. buffer-backed texture) */
   uint32_t width, height, pitch, len;
   uint32_t bpp;              /* 1, 2, 4 or 8 (1 with fmt BGRA8 means R8: old callers) */
   int fmt;                   /* MFWS_FMT_* */
   int normalized;            /* textures: texcoords 0..1 (else texels) */
   int linear;                /* textures: bilinear */
   /* textures: the next smaller mip level, next_offset bytes after this image, and how much of it to take (0 .. 1) */
   uint32_t next_width, next_height, next_pitch, next_offset;
   float next_mix;
   const void *cpu;           /* textures: CPU pointer for staging upload when handle == 0 */
   uint32_t alpha_off;        /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 byte offset from plane 0 (in same BO) */
   uint32_t alpha_pitch;      /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 row pitch in bytes */
   const void *alpha_cpu;     /* MFWS_FMT_XR10_2P / YCC_2P: plane-1 CPU pointer when handle == 0 */
   uint32_t c_width, c_height; /* MFWS_FMT_YCC_2P: plane-1 size in chroma samples (2 bytes each) */
   float ycc[12];             /* MFWS_FMT_YCC422* / YCC_2P: rows R, G, B of the 3x4 affine map from (Y', Cb, Cr, 1),
                               * each component as stored / 255 (range offsets and matrix folded in) */
   /* QuartzCore's colour program for this image (CA::ColorProgram, "N3Oc3mtc4..." in the pipeline name), applied
    * to the filtered RGB: up to six opcodes of 5 bits, the first in bits 0-4; 0 = none. For Y'CbCr and gradients.
    * cparams: 7 float4 per opcode, valid during the call. cclamp: saturate afterwards (fc_clamp_color).
    * COPY_CLAMP takes the texture as opaque. */
   uint32_t cprog;
   const float *cparams;
   uint8_t cclamp;
   uint8_t gpu_clean;         /* 1 = no CPU writes since last V3D write/sync (skip pre-sync) */
   uint8_t no_post_sync;      /* 1 = WindowServer will not read on CPU next (skip post-sync) */
   uint64_t gen;              /* textures: content generation (changes on every CPU or GPU write; 0 = unknown).
                               * once a submit has cache-synced the BO at this generation, later jobs
                               * treat it as GPU-clean until the generation changes */
};

/* Blend factors/operations use Metal's MTLBlendFactor / MTLBlendOperation values */
struct mfws_draw {
   struct mfws_surface dst;   /* BGRA8 or RGBA8 raster */
   int fs;                    /* MFWS_FS_*, or 0: use op/in */
   int op;                    /* MFWS_OP_* */
   int in[2];                 /* MFWS_IN_* per stage */
   struct mfws_surface tex[2];
   int blend;                 /* MFWS_BLEND_* */
   uint8_t blend_state[6];    /* src rgb, dst rgb, op rgb, src a, dst a, op a (Metal enums) */
   float st[2][12];           /* per-stage image parameters (MFWS_IN_RRG / RSD) */
   float glass[3];            /* MFWS_OP_GLASS: half extents x, y, corner radius */
   int glass_ok;
   float glass_cm[12];        /* MFWS_OP_GLASS_TEX: GlassBackgroundUniforms face_cm0..2 (3x4 rows) */
   float glass_op, glass_mlc; /* MFWS_OP_GLASS_TEX: face_opacity, max_luma_complement */
   int glass_cm_ok;           /* MFWS_OP_GLASS_TEX: face_cm valid */
   int texfn;                 /* MFWS_TF_* (op IMG) */
   float tf[12];              /* texture function parameters */
   int vcm_ok;                /* op BVC / VCM matrix (4x5, column per input channel + bias) */
   float vcm[20], vcm_p[2];
   int bvcm_ok;               /* blend MFWS_BLEND_VCM matrix */
   float bvcm[20], bvcm_p[2];
   float blur_off[16];        /* MFWS_OP_BLUR: up to 8 (du, dv) tap offsets */
   float blur_w[8];           /* MFWS_OP_BLUR: per-tap weights */
   float blur_edr;            /* MFWS_OP_BLUR: RGB EDR scale */
   int blur_taps;             /* MFWS_OP_BLUR: 1..8 */
   int blur_div_a;            /* MFWS_OP_BLUR: divide RGBA by max(a, 0.001) before edr */
   int blur_sym;              /* MFWS_OP_BLUR: 0 = taps as given; 1 = each tap also at -offset;
                               * 2 = each tap at all four (+-du, +-dv) (QuartzCore downsample_8) */
   float vb[14];              /* MFWS_OP_VBLUR: VariableBlurUniforms */
   float vb_edr;              /* MFWS_OP_VBLUR: edr_scale */
   float hk[28];              /* Uniform union @208, SDF parameters or 4 RGBA columns + bias */
   float sdf_k;               /* MFWS_BLEND_SDFU smoothing width */
   float copy_rc[4];          /* MFWS_OP_COPY_CLAMP / CS_BLUR: clamp or inside rect (x0, y0, x1, y1) */
   int copy_edge;             /* COPY_CLAMP: 0=transp, 1=int-clamp, 2=mirror, 3=fclamp-nn, 4=fclamp-bilin; CS_BLUR: outside!=0 */
   uint8_t write_mask;        /* MTLColorWriteMask (R 8, G 4, B 2, A 1); 0 = all */
   int unbounded;             /* RGBA16F target of an unbounded-range ("Xhfcu") QuartzCore pipeline: the
                               * destination is read and written without clamping RGB to [0, 1] */
   int clip_x0, clip_y0, clip_x1, clip_y1;
   const struct mfws_vertex *verts;
   const uint8_t *vok;        /* per-vertex "valid" flags (may be NULL) */
   uint32_t count;
   int strip;                 /* 0 = triangle list, 1 = triangle strip */
};

/* True when the vertex mapping is a translation by whole pixels, optionally
 * reflected. With no perspective, that maps every destination pixel centre
 * to an exact texel centre. Use double for the proof: rounding u * width
 * to float first could hide a fractional offset. */
static inline int mfws_stage_centres(const struct mfws_draw *d, unsigned t)
{
   const struct mfws_surface *s = &d->tex[t];
   if (s->next_mix || s->cparams || d->texfn || d->count < 3 || d->count > 512 ||
       !(((s->fmt == MFWS_FMT_BGRA8 || s->fmt == MFWS_FMT_RGBA8) && s->bpp == 4) ||
         (s->fmt == MFWS_FMT_R8 && s->bpp == 1) || (s->fmt == MFWS_FMT_RG8 && s->bpp == 2)))
      return 0;
   int x = 0, y = 0, u = 0, v = 0;
   int right = 1, left = 1, down = 1, up = 1;
   for (uint32_t i = 0; i < d->count; ++i) {
      if (d->vok && !d->vok[i])
         return 0;
      const struct mfws_vertex *p = &d->verts[i];
      const double a = (double)(t ? p->u1 : p->u0) * (s->normalized ? s->width : 1);
      const double b = (double)(t ? p->v1 : p->v0) * (s->normalized ? s->height : 1);
      if (!(p->x >= -16384 && p->x <= 16384 && p->y >= -16384 && p->y <= 16384 &&
            a >= -16384 && a <= 16384 && b >= -16384 && b <= 16384) ||
          (int)p->x != p->x || (int)p->y != p->y || (int)a != a || (int)b != b)
         return 0;
      if (!i) {
         x = (int)p->x; y = (int)p->y; u = (int)a; v = (int)b;
         continue;
      }
      right &= (int)a - u == (int)p->x - x;
      left  &= (int)a - u == x - (int)p->x;
      down  &= (int)b - v == (int)p->y - y;
      up    &= (int)b - v == y - (int)p->y;
      if (!(left || right) || !(up || down))
         return 0;
   }
   return 1;
}

/* Interpolated normalized coordinates can carry a rounding error into a
 * later multiply by colour or alpha. For those passes only trust a complete
 * power-of-two quad. Each step in the interpolation is exactly representable. */
static inline int mfws_exact_quad(const struct mfws_draw *d, unsigned t)
{
   const struct mfws_surface *s = &d->tex[t];
   const uint32_t w = s->width, h = s->height;
   if (!d->strip || d->count != 4 || !w || !h || w > 4096 || h > 4096 || (w & (w - 1)) || (h & (h - 1)))
      return 0;
   for (unsigned i = 0; i < 4; ++i) {
      const struct mfws_vertex *p = &d->verts[i];
      const float u = t ? p->u1 : p->u0, v = t ? p->v1 : p->v0;
      if (p->x != d->verts[0].x + (i & 1 ? w : 0) || p->y != d->verts[0].y + (i & 2 ? h : 0) ||
          (u != 0 && u != (s->normalized ? 1 : w)) || (v != 0 && v != (s->normalized ? 1 : h)))
         return 0;
   }
   return 1;
}

/* Keep the one-fetch filter for a whole, upright window shifted partially
 * outside a small display. The V3D 7.1 viewport is centred on the target.
 * Stay within 1536 pixels of that centre on both axes to keep these exact
 * integer vertices well inside the hardware guard band. Do not alter the
 * original vertices, UV interpolation, scissor, colour or blend state. */
static inline int mfws_window_translation(const struct mfws_draw *d)
{
   const struct mfws_surface *s = &d->tex[0];
   if (d->count != 4 || !d->strip || !s->normalized || s->cprog ||
       !s->width || !s->height || s->width > 1536 || s->height > 1536 ||
       s->fmt != MFWS_FMT_BGRA8 || d->dst.fmt != MFWS_FMT_BGRA8 ||
       !d->dst.width || !d->dst.height || d->dst.width > 2048 || d->dst.height > 2048 ||
       (d->write_mask && d->write_mask != 15))
      return 0;
   const struct mfws_vertex *v = d->verts;
   for (unsigned i = 0; i < 4; ++i) {
      const struct mfws_vertex *p = &v[i];
      const float x = 2 * p->x - d->dst.width, y = 2 * p->y - d->dst.height;
      if (x < -3072 || x > 3072 || y < -3072 || y > 3072 ||
          p->x != v->x + ((i & 1) ? s->width : 0) || p->y != v->y + ((i & 2) ? s->height : 0) ||
          p->u0 != (i & 1) || p->v0 != (i >> 1) ||
          p->r != 1 || p->g != 1 || p->b != 1 || p->a != 1)
         return 0;
   }
   return 1;
}

/* A floating-point target retains very small filter errors. Preserve
 * bilinear filtering except on a complete power-of-two tile. Like the
 * direct BGRA path, require an identical V3D 1/64-pixel grid. Only
 * exact endpoints on either boundary, and no clip-plane crossings. */
static inline int mfws_tile_axis(float x, unsigned edge, unsigned extent)
{
   if (!edge || edge >= extent)
      return x == edge && (!edge || !(extent & (extent - 1)));
   const float drift = x - edge;
   return drift >= -0x1p-12f && drift <= 0x1p-12f;
}

static inline int mfws_float_tile(const struct mfws_draw *d, unsigned t, int input)
{
   const struct mfws_surface *s = &d->tex[t];
   const uint32_t w = s->width, h = s->height, dw = d->dst.width, dh = d->dst.height;
   if (!d->strip || d->count != 4 || !dw || !dh || dw > 4096 || dh > 4096 ||
       !w || !h || w > dw || h > dh || (w & (w - 1)) || (h & (h - 1)) ||
       s->next_mix || s->cparams || s->cprog || d->texfn ||
       (d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SOVER) ||
       (input != MFWS_IN_TEX && input != MFWS_IN_AAAA && input != MFWS_IN_RRRR) ||
       (s->fmt != MFWS_FMT_BGRA8 && s->fmt != MFWS_FMT_RGBA8 && s->fmt != MFWS_FMT_R8 && s->fmt != MFWS_FMT_RG8))
      return 0;
   unsigned x = 0, y = 0, corner = 0;
   const float right = s->normalized ? 1 : w, bottom = s->normalized ? 1 : h;
   for (unsigned i = 0; i < 4; ++i) {
      const struct mfws_vertex *p = &d->verts[i];
      if ((d->vok && !d->vok[i]) || !(p->x >= 0 && p->x <= dw && p->y >= 0 && p->y <= dh))
         return 0;
      const float u = t ? p->u1 : p->u0, v = t ? p->v1 : p->v0;
      if (!i) {
         x = (unsigned)(p->x + .5f);
         y = (unsigned)(p->y + .5f);
         corner = (u == right) | ((v == bottom) << 1);
      }
      if (!mfws_tile_axis(p->x, x + (i & 1 ? w : 0), dw) || !mfws_tile_axis(p->y, y + (i & 2 ? h : 0), dh) ||
          u != ((corner ^ i) & 1 ? right : 0) || v != ((corner ^ i) & 2 ? bottom : 0))
         return 0;
   }
   return 1;
}

static inline int mfws_single_fetch(const struct mfws_draw *d, unsigned t, int op, int input)
{
   const int image = !t && op == MFWS_OP_IMG;
   if (!image && op != MFWS_OP_MUA && op != MFWS_OP_M1A)
      return 0;
   if (d->dst.fmt == MFWS_FMT_RGBA16F)
      return mfws_float_tile(d, t, input);
   const struct mfws_surface *s = &d->tex[t];
   const int colour = s->fmt == MFWS_FMT_BGRA8 || s->fmt == MFWS_FMT_RGBA8;
   const int coverage = (s->fmt == MFWS_FMT_R8 || s->fmt == MFWS_FMT_RG8) && input == MFWS_IN_AAAA;
   const int eligible = image ? (colour && (input == MFWS_IN_TEX || input == MFWS_IN_XRG)) || coverage
                              : (t && coverage) || (!t && colour && input == MFWS_IN_TEX);
   if (!eligible || (d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SOVER) || !mfws_stage_centres(d, t))
      return 0;
   /* Clipping can introduce new vertices whose interpolated UVs are
    * no longer exactly aligned. Preserve the requested filter then. */
   for (unsigned i = 0; i < d->count; ++i) {
      const struct mfws_vertex *v = &d->verts[i];
      if (v->x < 0 || v->y < 0 || v->x > d->dst.width || v->y > d->dst.height)
         return image && input == MFWS_IN_TEX && mfws_window_translation(d);
   }
   if (mfws_exact_quad(d, t))
      return 1;
   /* Repeated alpha modulation can accumulate a rounding error at each
    * layer. Outside an exact quad only plain, white-modulated colour
    * textures can also use source-over. Check all four channels below. */
   if (!image || (d->blend != MFWS_BLEND_NONE && !(colour && input == MFWS_IN_TEX)) ||
       s->width > 4096 || s->height > 4096)
      return 0;
   for (unsigned i = 0; i < d->count; ++i) {
      const struct mfws_vertex *p = &d->verts[i];
      if (p->r != 1 || p->g != 1 || p->b != 1 || p->a != 1)
         return 0;
   }
   return 1;
}

/* For an upright image translation, the fragment's pixel coordinates
 * address the BGRA words directly. Keep the final legal word as a hard
 * bound, including for helper invocations outside the covered quad. */
struct mfws_bgra_copy {
   uint32_t last, reserved, pitch, bias;
};

/* QuartzCore's viewport transform can put an integer edge one float away.
 * The GPU sees x*s-1 and 1-y*s. Accept only equal clip coordinates with
 * either fused or separate multiply and add. Never change a vertex. */
static inline int mfws_same_clip(float x, uint32_t pixel, uint32_t extent)
{
   if (x == pixel)
      return 1;
   /* Very small products can round twice when subtracting one. Require
    * exact zero at the origin, including on targets without fused math. */
   if (!pixel)
      return 0;
   const float scale = 2.0f / extent;
   const double a = (double)x * scale, b = (double)pixel * scale;
   return (float)(a - 1.0) == (float)(b - 1.0) && (float)a - 1.0f == (float)b - 1.0f;
}

/* A scrolling tile may arrive clipped to a subrectangle of the original
 * texture. Accept only exact texel edges and geometry inside the viewport.
 * The scissor and raster geometry stay intact. */
static inline int mfws_rect_offset(const struct mfws_draw *d, uint32_t *bias)
{
   const struct mfws_surface *s = &d->tex[0];
   if (d->count != (d->strip ? 4u : 6u))
      return 0;
   /* Name the two endpoints from the first corner. Either order is valid. */
   int left = -1, right = -1, top = -1, bottom = -1, dx = 0, dy = 0;
   unsigned corners[6];
   int interior = d->dst.width <= 4096 && d->dst.height <= 4096;
   int use_grid = 0;
   for (unsigned i = 0; i < d->count; ++i) {
      const struct mfws_vertex *q = &d->verts[i];
      const double u = (double)q->u0 * (s->normalized ? s->width : 1);
      const double v = (double)q->v0 * (s->normalized ? s->height : 1);
      if ((d->vok && !d->vok[i]) || !(q->x >= 0 && q->x <= d->dst.width && q->y >= 0 && q->y <= d->dst.height) ||
          !(u >= 0 && u <= s->width && v >= 0 && v <= s->height) || (int)u != u || (int)v != v ||
          q->r != 1 || q->g != 1 || q->b != 1 || q->a != 1)
         return 0;
      const int x = (int)(q->x + .5f), y = (int)(q->y + .5f);
      interior &= x > 0 && (uint32_t)x < d->dst.width && y > 0 && (uint32_t)y < d->dst.height;
      if (!mfws_same_clip(q->x, (uint32_t)x, d->dst.width) ||
          !mfws_same_clip(q->y, (uint32_t)y, d->dst.height)) {
         const float ex = q->x - x, ey = q->y - y;
         if (ex < -0x1p-12f || ex > 0x1p-12f || ey < -0x1p-12f || ey > 0x1p-12f)
            return 0;
         use_grid = 1;
      }
      if (!i) {
         dx = x - (int)u; dy = y - (int)v;
         left = (int)u; top = (int)v;
      }
      if (x - (int)u != dx || y - (int)v != dy)
         return 0;
      if (u != left && right < 0) right = (int)u;
      if (v != top && bottom < 0) bottom = (int)v;
      if ((u != left && u != right) || (v != top && v != bottom))
         return 0;
      corners[i] = 1u << ((u != left) + 2 * (v != top));
   }
   /* Our V3D 7.1 vertex shader rounds (clip * extent * 32) to an integer.
    * For extents up to 4096 a 1/4096 px drift and viewport rounding
    * together cost less than 1/8 of one such 1/64 px step. Restrict
    * this test to interior rectangles where the clipper cannot run. */
   if (use_grid && !interior)
      return 0;
   /* Two complete triangles meeting on a diagonal omit opposite corners.
    * Their missing-bit masks must be 1 and 8 or 2 and 4, in either order. */
   const int j = d->strip ? 1 : 3;
   const unsigned a = 15u ^ (corners[0] | corners[1] | corners[2]);
   const unsigned b = 15u ^ (corners[j] | corners[j + 1] | corners[j + 2]);
   if (a * b != 8u)
      return 0;
   /* Adding the bias to y * pitch + 4 * x gives the source byte offset
    * relative to the bound texture. Either translation can be negative. */
   *bias = 0u - (uint32_t)dy * s->pitch - (uint32_t)dx * 4;
   return 1;
}

static inline int mfws_plan_bgra_copy(const struct mfws_draw *d, int op, int input, struct mfws_bgra_copy *p)
{
   const struct mfws_surface *s = &d->tex[0];
   if (op != MFWS_OP_IMG || (input != MFWS_IN_TEX && input != MFWS_IN_XRG) ||
       (d->blend != MFWS_BLEND_NONE && !(d->blend == MFWS_BLEND_SOVER && input == MFWS_IN_TEX)) ||
       (d->write_mask && d->write_mask != 15) ||
       d->dst.fmt != MFWS_FMT_BGRA8 || d->dst.bpp != 4 || !d->dst.width || !d->dst.height || d->dst.width > 8192 || d->dst.height > 8192 ||
       !s->handle || !s->va || s->fmt != MFWS_FMT_BGRA8 || s->bpp != 4 ||
       !s->width || !s->height || s->width > 4096 || s->height > 4096 ||
       ((s->pitch | s->bo_offset | s->va) & 3u) || s->pitch < 4 * s->width || s->pitch > 65536 ||
       (uint64_t)s->bo_offset + (uint64_t)s->height * s->pitch > s->len ||
       !d->verts || d->texfn || s->next_mix || s->cparams || s->cprog)
      return 0;
   if (!mfws_rect_offset(d, &p->bias))
      return 0;
   p->last = (s->height - 1) * s->pitch + (s->width - 1) * 4;
   p->reserved = 0;
   p->pitch = s->pitch;
   return 1;
}

/* Only a whole, upright 4:2:0 picture reduced by exactly two maps an
 * output pixel to its aligned 2 x 2 luma block here. Preserve the general
 * sampler for crops, odd sizes, mipmaps, transformed and subpixel images. */
static inline int mfws_half_420(const struct mfws_draw *d, int op, int input)
{
   const struct mfws_surface *s = &d->tex[0];
   if (op != MFWS_OP_IMG || (input != MFWS_IN_TEX && input != MFWS_IN_XRG) ||
       (d->dst.fmt != MFWS_FMT_BGRA8 && d->dst.fmt != MFWS_FMT_RGBA8 && d->dst.fmt != MFWS_FMT_RGBA16F) ||
       (d->blend != MFWS_BLEND_NONE && d->blend != MFWS_BLEND_SOVER) ||
       !mfws_fmt_ycc_planes(s->fmt) || !s->linear || !s->normalized || s->next_mix || d->texfn ||
       !d->strip || d->count != 4 || s->width > 4096 || s->height > 4096 || s->width < 8 || s->height < 8 ||
       ((s->width | s->height) & 1u) || ((s->pitch | s->alpha_pitch | s->alpha_off) & 3u) ||
       s->c_width != s->width / 2 || s->c_height != s->height / 2 ||
       s->bpp != (s->fmt == MFWS_FMT_X420 ? 2u : 1u))
      return 0;
   unsigned left = 0, top = 0;
   for (unsigned i = 0; i < 4; ++i) {
      const struct mfws_vertex *p = &d->verts[i];
      if ((d->vok && !d->vok[i]) || !(p->x >= 0 && p->x <= 8192 && p->y >= 0 && p->y <= 8192) ||
          p->x > d->dst.width || p->y > d->dst.height || p->u0 != (i & 1) || p->v0 != (i >> 1))
         return 0;
      /* A letterbox edge can drift on the trip from clip to pixel
       * coordinates. Keep the vertices and require the exact same
       * clip coordinates again for both forms of the transform. */
      if (!i) {
         left = (unsigned)(p->x + 0.5f);
         top = (unsigned)(p->y + 0.5f);
      }
      const unsigned x = left + (i & 1 ? s->c_width : 0), y = top + (i & 2 ? s->c_height : 0);
      if (p->x == x && p->y == y)
         continue;
      if (d->dst.width > 4096 || d->dst.height > 4096 || !mfws_same_clip(p->x, x, d->dst.width) ||
          !mfws_same_clip(p->y, y, d->dst.height))
         return 0;
   }
   return 1;
}

#define MFWS_CPROG_OPS 6
#define MFWS_CPROG_FLOATS (MFWS_CPROG_OPS * 7 * 4)
#define MFWS_CP_TONE 31   /* not one of QuartzCore's: c * p0.x + p0.y, cut off below 0 and above 1 */
/* What macOS makes of a display's colours: contrast (0 to 1) and inversion of the sRGB signal, then a matrix by rows in
 * linear light. */
struct mfws_tint { float matrix[9], contrast; int inverted; };
/* The colour program that turns a finished desktop picture into what a display gets. For an HDR display WindowServer
 * draws in BT.2020 with the sRGB curve, so only the curve changes. white: nits of 1.0 in HDR10, 0 for SDR.
 * tint: NULL for the colours as they are. The target clamps to [0, 1]. */
static inline void mfws_display_colors(struct mfws_surface *tex, float white, const struct mfws_tint *tint,
                                       float params[MFWS_CPROG_FLOATS])
{
   static const float same[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
   static const float decode[5] = { 2.4f, 1.0f / 1.055f, 0.055f / 1.055f, 1.0f / 12.92f, 0.04045f };
   /* 1.055 ^ 2.4 */
   static const float encode[7] = { 1.0f / 2.4f, 1.13711902f, 0.0f, 12.92f, 0.0031308f, -0.055f, 0.0f };
   for (int i = 0; i < MFWS_CPROG_FLOATS; i++)
      params[i] = 0.0f;
   tex->cprog = 0;
   tex->cparams = params;
   int step = 0, matrix = 0;
   if (tint) {
      for (int i = 0; i < 9; i++)
         matrix |= tint->matrix[i] != same[i];
      if (tint->contrast > 0.0f || tint->inverted) {
         /* macOS cuts off half of the contrast at either end and stretches the rest, in a table of 256 steps */
         const float rest = 1.0f - tint->contrast, scale = 1.0f / (rest > 1.0f / 256.0f ? rest : 1.0f / 256.0f);
         params[0] = tint->inverted ? -scale : scale;
         params[1] = 0.5f - 0.5f * params[0];
         tex->cprog = MFWS_CP_TONE;
         step = 1;
         if (!matrix && white <= 0.0f)
            return;
      }
   }
   for (int i = 0; i < 5; i++)
      for (int c = 0; c < 3; c++)
         params[28 * step + 4 * i + c] = decode[i];
   tex->cprog |= 5u << (5 * step++);
   if (matrix) {
      for (int row = 0; row < 3; row++)
         for (int c = 0; c < 3; c++)
            params[28 * step + 4 * c + row] = tint->matrix[3 * row + c];
      tex->cprog |= 1u << (5 * step++);
   }
   if (white > 0.0f) {
      params[28 * step] = white / 10000.0f;
      tex->cprog |= 16u << (5 * step);
   } else {
      for (int i = 0; i < 7; i++)
         for (int c = 0; c < 3; c++)
            params[28 * step + 4 * i + c] = encode[i];
      tex->cprog |= 6u << (5 * step);
   }
}
/* Can mfws run this colour program? The opcodes that read curves or cubes from textures are not done. */
static inline int mfws_cprog_ok(uint32_t prog)
{
   for (int k = 0; k < MFWS_CPROG_OPS; k++) {
      const unsigned op = (prog >> (5 * k)) & 31u;
      if (!(op <= 6 || (op >= 13 && op <= 17) || op == 20 || op == MFWS_CP_TONE))
         return 0;
   }
   return 1;
}

/* Would a stage input read texture s? */
static inline int mfws_in_textured(int in)
{
   return in == MFWS_IN_TEX || in == MFWS_IN_XRG || in == MFWS_IN_SXR || in == MFWS_IN_SAR || in == MFWS_IN_ARA ||
          in == MFWS_IN_ARX || in == MFWS_IN_AAAA || in == MFWS_IN_RRRR ||
          in == MFWS_IN_RRRG || in == MFWS_IN_GGGG || in == MFWS_IN_BBBB || in == MFWS_IN_INV ||
          in == MFWS_IN_AAA1 || in == MFWS_IN_RRR1 || in == MFWS_IN_DFR || in == MFWS_IN_DFA;
}

/* Is the GPU path on? (env PECTIN_WS_GPU=0 turns it off; several GPU failures in
 * a row pause it.) */
int mfws_enabled(void);

/* Queue one draw. 1 = queued (the caller must not draw it); 0 = declined:
 * pending GPU work has been flushed, so the caller can draw on the CPU.
 * 'conn' is the stand-in's io_connect_t to the V3D user client. */
int mfws_draw(uint32_t conn, const struct mfws_draw *d);
/* Draw as a job of its own, from a thread beside the one that draws the desktop. MFWS_OPEN: that one has a job open,
 * which is left alone, and nothing has happened. Otherwise like mfws_draw, and the job is with the GPU. *seq: its
 * number for mfws_wait_job, 0 if it is done. */
enum { MFWS_OPEN = -1 };
int mfws_draw_alone(uint32_t conn, const struct mfws_draw *d, uint64_t *seq);
/* onepass: every display surface is also written to a BGRA8 scanout buffer of the same size. With the pair
 * known, mfws_onepass does that in the open batch, from the tile buffer, instead of a second job that reads the surface
 * back. An RGBA16F batch carries 'bgra' as a second render target and converts. A BGRA8 batch stores its tiles twice.
 * mfws_onepass_pair: remember the second target for RGBA16F at batch creation. BGRA8 can take the
 * current scanout buffer at the end of the batch. mfws_onepass_forget: before a BGRA copy goes.
 * mfws_onepass: the rectangles {x0, y0, x1, y1} that changed, converted when the batch is flushed. 0: not done, nothing
 * has happened, convert the old way. */
void mfws_onepass_pair(const struct mfws_surface *src, const struct mfws_surface *bgra);
void mfws_onepass_forget(uint32_t bgra_handle);
int mfws_onepass(const struct mfws_surface *src, const struct mfws_surface *bgra, int (*rects)[4], int n);
/* The same between two BGRA8 surfaces when the last batch is gone: a job of its own that copies tiles without a
 * shader. 0: not done, draw the copy. */
int mfws_copy_tiles(const struct mfws_surface *src, const struct mfws_surface *bgra, int (*rects)[4], int n);

/* Queue one fullscreen clear (fuses with following draws on the same target).
 * 1 = queued; 0 = declined (pending GPU work has been flushed). */
int mfws_clear(uint32_t conn, const struct mfws_surface *dst, const float rgba[4]);
/* Hands over a clear of 'dst' to transparent black that is not submitted yet. 1: the caller's next
 * pass on 'dst' must start with that clear. */
int mfws_take_clear(const struct mfws_surface *dst);

/* Submit any active batch asynchronously (uAPI v2) without draining inflight slots.
 * Returns 1 if GPU work remains pending asynchronously, 0 if GPU is idle. */
int mfws_submit_async(void);

/* Submit pending GPU work and wait for it. */
void mfws_flush(void);
/* Hands everything drawn so far to the GPU without waiting. GPU work submitted later sees the result, as
 * the kernel runs the jobs in order. Before the CPU touches the memory, mfws_flush is still needed. */
void mfws_submit(void);
/* After mfws_draw or mfws_clear: the content generation that the target has now */
void mfws_wrote(uint32_t handle, uint64_t gen);
/* The same, but a job that draws to 'dst' stays open, for mfws_call. */
void mfws_submit_others(const struct mfws_surface *dst);
/* The same before GPU work that writes 'dst' (width * height pixels) and reads 'reads'. The job on a much larger
 * target stays open when that work can run before it. */
struct mfws_ref { uint32_t handle, surface_id; };
void mfws_submit_before(struct mfws_ref dst, uint64_t pixels, const struct mfws_ref *reads, unsigned n);
/* Adds the recorded draws of 'part' (mf_job_call) to the open job on 'dst', or to a new one. The part's memory
 * must stay until '*receipt' names the submission (MF_PART_*, or a queue number) and that is done.
 * 0: not added, submit the part itself. */
struct mf_job;
int mfws_call(const struct mfws_surface *dst, struct mf_job *part, uint64_t *receipt);
/* clearkeep: submit and wait for everything, like mfws_flush, except a held clear (clearfold) whose
 * target is none of 'handles': the caller runs GPU work that uses exactly these BOs. */
void mfws_flush_for(const uint32_t *handles, unsigned n);

/* One-line statistics (static buffer). */
const char *mfws_stats(void);

#ifdef __cplusplus
}
#endif

#endif
