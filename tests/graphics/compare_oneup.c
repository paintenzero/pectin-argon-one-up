/* Synthetic comparison of the WindowServer compositor and V3D job encoder.
 * Each implementation is compiled in full. The hardware run shares one
 * private IOKit connection and waits for completion before switching. */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mfv3d.h"
#include "mfv3d_iokit.h"
#include "mfv3d_offline.h"
#include "mfws.h"

int mfws_init_backend(const struct mf_backend_ops *, void *, const char *, const char *);

#define DECLARE(name)                                                                                                  \
   extern __typeof__(mfws_draw) name##_mfws_draw;                                                                      \
   extern __typeof__(mfws_submit) name##_mfws_submit;                                                                  \
   extern __typeof__(mfws_flush) name##_mfws_flush;                                                                    \
   extern __typeof__(mfws_init_backend) name##_mfws_init_backend;                                                      \
   extern const struct mf_backend_ops name##_mf_iokit_ops, name##_mf_offline_ops

DECLARE(published);
extern __typeof__(mfws_clear) published_mfws_clear;
extern __typeof__(mfws_onepass_pair) published_mfws_onepass_pair;
extern int published_mfws_onepass(const struct mfws_surface *, uint32_t, int (*)[4], int);
#if COMPARE_PREVIOUS
DECLARE(previous);
extern __typeof__(mfws_onepass) previous_mfws_onepass;
#endif

struct renderer {
   const char *name;
   __typeof__(mfws_init_backend) *init;
   __typeof__(mfws_draw) *draw;
   __typeof__(mfws_submit) *submit;
   __typeof__(mfws_flush) *flush;
   __typeof__(mfws_onepass) *copy;
   const struct mf_backend_ops *hardware, *offline;
};

static const struct renderer code[] = {
    {"2cbd981", published_mfws_init_backend, published_mfws_draw, published_mfws_submit, published_mfws_flush, NULL,
     &published_mf_iokit_ops, &published_mf_offline_ops},
#if COMPARE_PREVIOUS
    {"previous", previous_mfws_init_backend, previous_mfws_draw, previous_mfws_submit, previous_mfws_flush,
     previous_mfws_onepass, &previous_mf_iokit_ops, &previous_mf_offline_ops},
#endif
    {"current", mfws_init_backend, mfws_draw, mfws_submit, mfws_flush, mfws_onepass, &mf_iokit_ops, &mf_offline_ops}};

enum { NPATHS = sizeof(code) / sizeof(code[0]), ACTIVE = NPATHS - 1, ROUNDS = 12 };
static struct mf_device g_dev;
static unsigned current;
static bool hardware;
static uint32_t conn;

static unsigned
order(int round, unsigned step)
{
#if COMPARE_PREVIOUS
   const unsigned permutation[6][3] = {{0, 1, 2}, {2, 1, 0}, {1, 2, 0}, {0, 2, 1}, {2, 0, 1}, {1, 0, 2}};
   return permutation[(round + 6) % 6][step];
#else
   return (round + step) & 1;
#endif
}

static struct mfws_surface
surf(struct mf_bo *bo, unsigned w, unsigned h, unsigned pitch, unsigned unit)
{
   return (struct mfws_surface){
       .handle = bo->handle, .va = bo->offset, .width = w, .height = h, .pitch = pitch, .len = pitch * h, .bpp = unit};
}

static void
rect(struct mfws_vertex q[4], float left, float top, float right, float bottom, float u0, float v0, float u1, float v1,
     const float c[4])
{
   for (unsigned i = 0; i < 4; i++) {
      const float u = i & 1 ? u1 : u0, v = i & 2 ? v1 : v0;
      q[i] = (struct mfws_vertex){i & 1 ? right : left, i & 2 ? bottom : top, u, v, u, v, c[0], c[1], c[2], c[3]};
   }
}

static bool
sync_bo(struct mf_bo *bo)
{
   return !hardware || code[current].hardware->bo_sync(g_dev.backend, bo);
}

struct times {
   uint64_t ns[ROUNDS];
};
static void
record_time(struct times *series, int round, uint64_t elapsed)
{
   if (round < 0)
      return;
   unsigned i = round;
   while (i && series->ns[i - 1] > elapsed) {
      series->ns[i] = series->ns[i - 1];
      --i;
   }
   series->ns[i] = elapsed;
}

static double
milliseconds(const struct times *t)
{
   return (t->ns[ROUNDS / 2 - 1] + t->ns[ROUNDS / 2]) / 2.e6;
}

struct changes {
   unsigned count, peak, large;
};
static void
compare(struct changes *result, const uint32_t *a, const uint32_t *b, unsigned bytes)
{
   if (!memcmp(a, b, bytes))
      return;
   for (unsigned i = 0; i < bytes / 4; i++)
      if (a[i] != b[i]) {
         ++result->count;
         unsigned largest = 0;
         for (unsigned shift = 0; shift < 32; shift += 8) {
            unsigned diff = abs((int)((a[i] >> shift) & 255) - (int)((b[i] >> shift) & 255));
            if (diff > largest)
               largest = diff;
         }
         if (largest > result->peak)
            result->peak = largest;
         if (largest > 2)
            ++result->large;
      }
}

/* A reused 2cbd981 BGRA stage already has a registered pair. A fresh stage
 * follows its original full-surface clear and copy. The current compositor
 * accepts either destination when the draw batch is still open. */
static bool
copy_for_display(const struct mfws_surface *src, const struct mfws_surface *dst, bool fresh)
{
   int all[1][4] = {{0, 0, (int)src->width, (int)src->height}};
   if (code[current].copy)
      return code[current].copy(src, dst, all, 1);
   if (!fresh)
      return published_mfws_onepass(src, dst->handle, all, 1);
   published_mfws_submit();
   const float black[] = {0, 0, 0, 1}, white[] = {1, 1, 1, 1}, w = src->width, h = src->height;
   struct mfws_vertex v[4];
   rect(v, 0, 0, w, h, 0, 0, w, h, white);
   const struct mfws_vertex triangles[] = {v[0], v[1], v[2], v[1], v[3], v[2]};
   struct mfws_draw d = {.dst = *dst,
                         .op = MFWS_OP_COPY_CLAMP,
                         .in = {MFWS_IN_TEX},
                         .tex = {*src},
                         .write_mask = 15,
                         .copy_edge = 1,
                         .copy_rc = {0, 0, w - 1, h - 1},
                         .verts = triangles,
                         .count = 6,
                         .clip_x1 = (int)w,
                         .clip_y1 = (int)h};
   d.tex[0].linear = d.tex[0].normalized = 0;
   return published_mfws_clear(conn, dst, black) && published_mfws_draw(conn, &d);
}
enum { BW = 1920, BH = 1200, FRAMES = 3 };
struct mix_surface {
   struct mf_bo *bo;
   struct mfws_surface s;
};
static struct mix_surface desk, panel, words, short_words, thumb, icon, popup, glow, plain, glyph;
static struct mix_surface target[FRAMES], scan[FRAMES];

static bool
mix_alloc(struct mix_surface *q, unsigned w, unsigned h, int fmt)
{
   const unsigned unit = fmt == MFWS_FMT_R8 ? 1u : fmt == MFWS_FMT_RG8 ? 2u : 4u;
   const unsigned pitch = (w * unit + 63) & ~63u;
   q->bo = mf_bo_create(&g_dev, pitch * h, "synthetic UI");
   if (!q->bo)
      return false;
   q->s = surf(q->bo, w, h, pitch, unit);
   q->s.fmt = fmt;
   q->s.normalized = q->s.linear = q->s.gpu_clean = q->s.no_post_sync = 1;
   for (unsigned y = 0; y < h; ++y)
      for (unsigned x = 0; x < w; ++x) {
         uint8_t *row = (uint8_t *)q->bo->map + y * pitch;
         const unsigned ink = ((x / 11) * 131 + 19 * (y / 24)) % 31;
         const unsigned dx = x < w - x - 1 ? x : w - x - 1, dy = y < h - y - 1 ? y : h - y - 1;
         const unsigned edge = dx < dy ? dx : dy;
         const uint8_t coverage =
             h <= 64     ? ((x % 11) < ink % 8 && y > 5 && y < h - 5 ? (uint8_t)(191 + ((x * 13 + y * 71) & 63))
                                                                     : (uint8_t)(x % 11 == 8 ? 64 : 0))
             : edge >= 4 ? 255u
                         : (uint8_t)(edge * 64);
         if (unit == 1)
            row[x] = coverage;
         else if (unit == 2) {
            row[2 * x] = (uint8_t)(x ^ y);
            row[2 * x + 1] = coverage;
         } else {
            uint32_t v = 0xff000000u | ((x * 1571u + y * 13571093u) & 0xffffff);
            if (q == &panel)
               v = y % 52 < 2 ? 0xffe6e9eau : y % 104 < 52 ? 0xfff8f9fau : 0xfff0f3f5u;
            else if (q == &desk)
               v = 0xff102034u + ((x / 24) << 16) + ((y / 17) << 8) + ((x + y) / 23);
            else if (q == &popup)
               v = 0xffc7d9deu + ((x / 64) << 16) + ((y / 32) << 8) + (x + y) / 32;
            ((uint32_t *)row)[x] = v;
         }
      }
   return !g_dev.ops->bo_sync || g_dev.ops->bo_sync(g_dev.backend, q->bo);
}

static bool
mix_draw(struct mfws_surface dst, const struct mix_surface *a, const struct mix_surface *b, int input, int op, int x,
         int y, const float rgba[4], int blend, int fraction)
{
   struct mfws_vertex v[4];
   const float f = fraction ? .25f / a->s.width : 0;
   rect(v, x, y, x + a->s.width, y + a->s.height, f, 0, 1 + f, 1, rgba);
   struct mfws_draw d = {.dst = dst,
                         .tex = {a->s},
                         .op = op,
                         .in = {input, MFWS_IN_WHT},
                         .verts = v,
                         .count = 4,
                         .strip = 1,
                         .blend = blend,
                         .clip_x1 = (int)dst.width,
                         .clip_y1 = (int)dst.height};
   if (b) {
      d.tex[1] = b->s;
      d.in[1] = MFWS_IN_AAAA;
   }
   return code[current].draw(conn, &d);
}

static bool
mix_scene(unsigned scene, unsigned frame, unsigned t)
{
   const float white[4] = {1, 1, 1, 1}, text[4] = {.09f, .14f, .22f, .92f}, light[4] = {.89f, .89f, .89f, .89f};
   const struct mfws_surface dst = target[t].s;
   const int x = 238 + (int)(frame % 37), y = 134 + (int)(frame % 21);
   const bool control = scene == 0, compact = scene == 1, opaque = scene == 2 || scene >= 4;
   if (!mix_draw(dst, &desk, NULL, MFWS_IN_TEX, MFWS_OP_IMG, 0, 0, white, MFWS_BLEND_NONE, 0) ||
       !mix_draw(dst, &panel, NULL, opaque ? MFWS_IN_XRG : MFWS_IN_TEX, MFWS_OP_IMG, x, y, white, MFWS_BLEND_NONE, 0))
      return false;
   if (compact) {
      if (!mix_draw(dst, &plain, NULL, MFWS_IN_AAAA, MFWS_OP_IMG, x + 6, y + 80, white, MFWS_BLEND_NONE, 0) ||
          !mix_draw(dst, &glyph, NULL, MFWS_IN_AAAA, MFWS_OP_IMG, x + 6, y + 400, white, MFWS_BLEND_NONE, 0))
         return false;
   } else {
      for (int i = 0; i < 14; ++i) {
         const int top = y + 16 + i * 54 - (int)(frame * 9 % 30);
         if (!mix_draw(dst, control ? &short_words : &words, NULL, MFWS_IN_AAAA, MFWS_OP_IMG, x + 40, top, text,
                       MFWS_BLEND_SOVER, 0))
            return false;
      }
      if (!control) {
         for (int i = 0; i < 4; i++)
            if (!mix_draw(dst, &thumb, &icon, MFWS_IN_TEX, MFWS_OP_MUA, x + 610 + i * 136, y + 41, white,
                          MFWS_BLEND_SOVER, 0))
               return false;
      }
      if (!mix_draw(dst, &popup, &glow, MFWS_IN_TEX, MFWS_OP_MUA, x + 564, y + 218, light, MFWS_BLEND_SOVER, control))
         return false;
      for (int i = 0; i < 5; i++)
         if (!mix_draw(dst, &short_words, NULL, MFWS_IN_AAAA, MFWS_OP_IMG, x + 598, y + 248 + i * 42, text,
                       MFWS_BLEND_SOVER, 0))
            return false;
   }
   if (scene >= 4 && !copy_for_display(&dst, &scan[t].s, scene == 5))
      return false;
   code[current].submit();
   return true;
}

static int
layers(void)
{
   if (!mix_alloc(&desk, BW, BH, MFWS_FMT_BGRA8) || !mix_alloc(&panel, 1250, 800, MFWS_FMT_BGRA8) ||
       !mix_alloc(&words, 512, 32, MFWS_FMT_R8) || !mix_alloc(&short_words, 430, 30, MFWS_FMT_R8) ||
       !mix_alloc(&thumb, 128, 128, MFWS_FMT_BGRA8) || !mix_alloc(&icon, 128, 128, MFWS_FMT_RG8) ||
       !mix_alloc(&popup, 512, 256, MFWS_FMT_BGRA8) || !mix_alloc(&glow, 512, 256, MFWS_FMT_R8) ||
       !mix_alloc(&plain, 1120, 270, MFWS_FMT_R8) || !mix_alloc(&glyph, 1120, 270, MFWS_FMT_RG8))
      return 2;
   for (int t = 0; t < FRAMES; t++)
      if (!mix_alloc(&target[t], BW, BH, MFWS_FMT_BGRA8) || !mix_alloc(&scan[t], BW, BH, MFWS_FMT_BGRA8))
         return 2;
   enum { BYTES = BW * BH * 4 };
   const char *names[] = {"control",
                          "raw coverage",
                          "opaque and masks",
                          "blended masks",
                          "opaque, masks and reused scanout",
                          "opaque, masks and fresh scanout"};
   uint32_t *snapshot[NPATHS];
   for (unsigned v = 0; v < NPATHS; v++) {
      snapshot[v] = malloc((size_t)BYTES * FRAMES);
      if (!snapshot[v])
         return 2;
   }
   for (unsigned f = 0; f < FRAMES; f++)
      published_mfws_onepass_pair(&target[f].s, &scan[f].s);
   unsigned errors = 0;
   unsigned long long tested = 0;
   for (unsigned scene = 0; scene < sizeof(names) / sizeof(names[0]); ++scene) {
      struct times times[NPATHS] = {0};
      struct changes differences[NPATHS][NPATHS] = {0};
      unsigned wins[NPATHS][NPATHS] = {0}, copies[NPATHS] = {0};
      for (int round = -3; round < (hardware ? ROUNDS : 0); round++) {
         uint64_t spent[NPATHS] = {0};
         for (unsigned step = 0; step < NPATHS; step++) {
            current = order(round, step);
            /* Different sentinels keep unchanged pixels from falsely comparing equal. */
            if (hardware)
               for (unsigned f = 0; f < FRAMES; ++f) {
                  memset(target[f].bo->map, 0x21 + current, BYTES);
                  if (!sync_bo(target[f].bo))
                     return 4;
                  if (scene >= 4) {
                     memset(scan[f].bo->map, 0x49 + current, BYTES);
                     if (!sync_bo(scan[f].bo))
                        return 4;
                  }
               }
            uint64_t start = mf_perf_now_ns();
            for (unsigned f = 0; f < FRAMES; ++f)
               if (!mix_scene(scene, (unsigned)(round + 3) * FRAMES + f, f))
                  return 3;
            code[current].flush();
            spent[current] = mf_perf_now_ns() - start;
            if (!hardware)
               continue;
            record_time(&times[current], round, spent[current]);
            for (unsigned f = 0; f < FRAMES; ++f) {
               if (!sync_bo(target[f].bo))
                  return 4;
               uint32_t *dest = snapshot[current] + BW * BH * f;
               memcpy(dest, target[f].bo->map, BYTES);
               if (scene >= 4) {
                  if (!sync_bo(scan[f].bo))
                     return 4;
                  copies[current] += !!memcmp(dest, scan[f].bo->map, BYTES);
               }
            }
         }
         if (!hardware)
            continue;
         tested += (unsigned long long)BW * BH * FRAMES;
         for (unsigned i = 0; i < NPATHS; ++i)
            for (unsigned j = i + 1; j < NPATHS; ++j) {
               if (round >= 0)
                  wins[i][j] += spent[j] < spent[i];
               compare(&differences[i][j], snapshot[i], snapshot[j], BYTES * FRAMES);
            }
      }
      if (!hardware)
         continue;
      printf("%s\n", names[scene]);
      for (unsigned j = 0; j < NPATHS; j++) {
         const double ms = milliseconds(&times[j]) / FRAMES;
         printf("  %s median %.3f ms, p90 %.3f, bad copies %u\n", code[j].name, ms, times[j].ns[10] / (FRAMES * 1.e6),
                copies[j]);
         errors += copies[j];
         for (unsigned i = 0; i < j; i++) {
            struct changes result = differences[i][j];
            const double before = milliseconds(&times[i]) / FRAMES;
            printf("    vs %s throughput %+.1f%% time saved %.1f%% wins %u/%d changed %u max %u\n", code[i].name,
                   100. * (before / ms - 1.), 100. * (1. - ms / before), wins[i][j], ROUNDS, result.count, result.peak);
            if (i == 0 && j == ACTIVE)
               errors += result.count;
         }
      }
   }
   for (unsigned v = 0; v < NPATHS; v++)
      free(snapshot[v]);
   if (hardware)
      printf("Compared %llu synthetic pixels per path, %u errors\n", tested, errors);
   return errors != 0;
}
/* Independent differential against original colour interpolation. */
static uint32_t mod_seed = 0xbcb03719u;
static inline uint32_t
mod_rand(void)
{
   uint32_t a = mod_seed;
   a ^= a << 13;
   a ^= a >> 17;
   a ^= a << 5;
   return mod_seed = a;
}
static uint32_t
mod_rgba(void)
{
   const unsigned p = mod_rand(), a = (p & 1) ? 255 : p >> 24;
   return (a << 24) | (((p & 255) * a + 127) / 255) | (((((p >> 8) & 255) * a + 127) / 255) << 8) |
          (((((p >> 16) & 255) * a + 127) / 255) << 16);
}
static int
precision(void)
{
   static const unsigned wh[][2] = {{8, 8},      {11, 31},   {16, 64},   {63, 37},   {64, 128},  {127, 19},  {128, 64},
                                    {255, 63},   {256, 256}, {257, 85},  {509, 127}, {512, 64},  {513, 83},  {1001, 81},
                                    {1024, 128}, {1250, 64}, {1366, 47}, {1920, 64}, {2048, 32}, {3840, 46}, {4096, 8}};
   static const char *names[] = {"white",    "tinted",        "half",     "over",     "over tint", "over half",
                                 "gradient", "over gradient", "XRG tint", "XRG half", "XRG over",  "nearest"};
   enum { N = sizeof(names) / sizeof(names[0]), MAX_BYTES = 2 << 20 };
   struct mf_bo *from = mf_bo_create(&g_dev, MAX_BYTES, "coloured layer");
   struct mf_bo *to = mf_bo_create(&g_dev, MAX_BYTES, "colour output");
   uint32_t *bg = malloc(MAX_BYTES), *base = malloc(MAX_BYTES);
   if (!from || !to || !base || !bg)
      return 2;
   struct changes changes[N][NPATHS] = {0};
   unsigned long long pixels = 0;
   for (unsigned group = 0; group < sizeof(wh) / sizeof(wh[0]); ++group) {
      /* Release completed CL records before the offline ring reaches 2048. */
      if (!hardware)
         ((struct mf_offline *)g_dev.backend)->cl_count = 0;
      const unsigned w = wh[group][0], h = wh[group][1], tw = w + 51, th = h + 29;
      const unsigned dp = (tw * 4 + 77) & ~63u, pitch = (w * 4 + 68) & ~63u;
      if (dp * th > MAX_BYTES || pitch * h > MAX_BYTES)
         return 2;
      for (unsigned f = 0; f < 4; f++) {
         const int x = (f & 1) ? -2 : 37, y = (f & 2) ? -1 : 17;
         const bool normalized = f != 2;
         const float u = normalized ? 1.f : w, v = normalized ? 1.f : h;
         struct mfws_surface s = surf(from, w, h, pitch, 4), dst = surf(to, tw, th, dp, 4);
         s.fmt = (group + f) % 2 ? MFWS_FMT_BGRA8 : MFWS_FMT_RGBA8;
         s.gpu_clean = s.no_post_sync = dst.gpu_clean = dst.no_post_sync = 1;
         s.normalized = normalized;
         for (unsigned i = 0; i < dp * th / 4; i++)
            bg[i] = mod_rgba();
         for (unsigned i = 0; i < pitch * h / 4; i++)
            ((uint32_t *)from->map)[i] = mod_rgba();
         current = 0;
         if (!sync_bo(from))
            return 4;
         for (unsigned mode = 0; mode < N; mode++) {
            struct mfws_vertex q[4];
            const float tint[] = {.09f, .14f, .22f, .92f}, half[] = {.5f, .5f, .5f, .5f}, white[] = {1, 1, 1, 1};
            const bool over = mode == 3 || mode == 4 || mode == 5 || mode == 7 || mode == 10;
            const bool colour = mode == 1 || mode == 4 || mode == 8 || mode == 10;
            const bool opacity = mode == 2 || mode == 5 || mode == 9;
            const bool opaque = mode >= 8 && mode <= 10;
            rect(q, x, y, x + (int)w, y + (int)h, (f & 1) ? u : 0, (f & 2) ? v : 0, (f & 1) ? 0 : u, (f & 2) ? 0 : v,
                 colour    ? tint
                 : opacity ? half
                           : white);
            if (mode == 6 || mode == 7) {
               q[0].r = q[0].a = q[0].g = q[0].b = .125f;
               q[1].r = .22f;
               q[1].g = .6f;
               q[2].g = .34f;
               q[2].b = .41f;
            }
            s.linear = mode != 11;
            struct mfws_draw d = {.dst = dst,
                                  .tex = {s},
                                  .verts = q,
                                  .count = 4,
                                  .strip = 1,
                                  .op = MFWS_OP_IMG,
                                  .in = {opaque ? MFWS_IN_XRG : MFWS_IN_TEX, MFWS_IN_WHT},
                                  .blend = over ? MFWS_BLEND_SOVER : MFWS_BLEND_NONE,
                                  .clip_x1 = (int)tw,
                                  .clip_y1 = (int)th};
            for (current = 0; current < NPATHS; current++) {
               memcpy(to->map, bg, dp * th);
               if (!sync_bo(to))
                  return 4;
               if (!code[current].draw(conn, &d))
                  return 3;
               code[current].flush();
               if (!hardware)
                  continue;
               if (!sync_bo(to))
                  return 4;
               if (current)
                  compare(&changes[mode][current], base, to->map, dp * th);
               else
                  memcpy(base, to->map, dp * th);
            }
            pixels += (unsigned long long)tw * th;
         }
      }
   }
   unsigned all = 0;
   for (unsigned mode = 0; mode < N; mode++) {
      if (hardware) {
         printf("%s", names[mode]);
         for (unsigned i = 1; i < NPATHS; i++) {
            struct changes result = changes[mode][i];
            printf(" | %s changes %u max %u >2 %u", code[i].name, result.count, result.peak, result.large);
         }
         putchar('\n');
      }
      all += changes[mode][ACTIVE].count;
   }
   if (hardware)
      printf("Compared %llu synthetic pixels per path, current %u changed vs published\n", pixels, all);
   free(bg);
   free(base);
   return all != 0;
}

static int
stack_draws(bool viewport)
{
   struct stack_case {
      const char *name;
      unsigned w, h, layers;
      float alpha;
      int over, gradient;
   };
   const struct stack_case scenes[] = {{"white", 1250, 800, 1, 1, 0, 0},
                                       {"white over", 1250, 800, 1, 1, 1, 0},
                                       {"half", 1250, 800, 1, .5f, 0, 0},
                                       {"half over", 1250, 800, 1, .5f, 1, 0},
                                       {"gradient over", 1250, 800, 1, .66f, 1, 1},
                                       {"power over", 512, 256, 1, .5f, 1, 0},
                                       {"power gradient", 512, 256, 4, .5f, 1, 1},
                                       {"repeated opaque", 257, 193, 12, 1, 1, 0},
                                       {"repeated half", 257, 193, 12, .5f, 1, 0},
                                       {"repeated tint", 257, 193, 24, .125f, 1, 0},
                                       {"repeated gradient", 257, 193, 24, .125f, 1, 1},
                                       {"shallow blend", 257, 193, 48, .03125f, 1, 0},
                                       {"shallow gradient", 257, 193, 48, .03125f, 1, 1}};
   enum { PROJECTED, OFFSCREEN, SUBPIXEL, WIDE_RAW, WIDE_NORMAL, WIDE_VERTICAL };
   const struct stack_case edge[] = {{"projected list", 1250, 800, 3, 1, 1, 0},
                                     {"offscreen window", 1250, 800, 3, 1, 1, 0},
                                     {"quarter-pixel shift", 257, 193, 12, 1, 1, 0},
                                     {"wide pixel coordinates", 4096, 60, 1, 1, 1, 0},
                                     {"wide normalized", 3200, 64, 1, 1, 1, 0},
                                     {"tall pixel coordinates", 60, 4096, 1, 1, 1, 0}};
   const unsigned count = viewport ? sizeof(edge) / sizeof(edge[0]) : sizeof(scenes) / sizeof(scenes[0]);
   enum { MAX_BYTES = 6 << 20 };
   struct mf_bo *from = mf_bo_create(&g_dev, MAX_BYTES, "translucent source");
   struct mf_bo *to = mf_bo_create(&g_dev, MAX_BYTES, "translucent result");
   uint32_t *bg = malloc(MAX_BYTES), *snapshot[NPATHS];
   if (!from || !to || !bg)
      return 2;
   for (unsigned i = 0; i < NPATHS; i++) {
      snapshot[i] = malloc(MAX_BYTES);
      if (!snapshot[i])
         return 2;
   }
   unsigned failures = 0;
   unsigned long long tested = 0;
   for (unsigned group = 0; group < count; ++group) {
      const struct stack_case a = viewport ? edge[group] : scenes[group];
      const unsigned w = a.w, h = a.h;
      const bool span = viewport && group >= WIDE_RAW;
      const unsigned tw = !span ? w + 61 : group == WIDE_VERTICAL ? 63 : w;
      const unsigned th = !span ? h + 32 : group == WIDE_VERTICAL ? h : 63;
      const unsigned dp = (tw * 4 + 77) & ~63u, pitch = (w * 4 + 68) & ~63u;
      if (dp * th > MAX_BYTES || pitch * h > MAX_BYTES)
         return 2;
      if (!hardware)
         ((struct mf_offline *)g_dev.backend)->cl_count = 0;
      struct mfws_surface s = surf(from, w, h, pitch, 4), dst = surf(to, tw, th, dp, 4);
      s.gpu_clean = s.no_post_sync = s.normalized = s.linear = dst.gpu_clean = dst.no_post_sync = 1;
      for (unsigned i = 0; i < dp * th / 4; i++)
         bg[i] = mod_rgba();
      for (unsigned i = 0; i < pitch * h / 4; i++)
         ((uint32_t *)from->map)[i] = mod_rgba();
      current = 0;
      if (!sync_bo(from))
         return 4;
      struct times times[NPATHS] = {0};
      struct changes differences[NPATHS] = {0};
      for (int round = -3; round < (hardware ? ROUNDS : 0); round++) {
         const int x = 22 + round, y = 15 - round;
         const float c[] = {a.alpha, a.alpha, a.alpha, a.alpha};
         struct mfws_vertex q[4];
         rect(q, x, y, x + (int)w, y + (int)h, 0, 0, 1, 1, c);
         if (a.gradient) {
            q[0].r *= .3f;
            q[0].b *= .6f;
            q[1].g *= .5f;
            q[1].r *= .62f;
            q[2].b *= .25f;
            q[2].g *= .85f;
         }
         /* Reproduce the original 4096-pixel regression and its opposite-axis
          * counterpart. The viewport accepts only part of the bilinear image. */
         if (span) {
            s.normalized = group == WIDE_NORMAL;
            if (group == WIDE_VERTICAL)
               rect(q, 0, 3071, 31, 7167, 5, 0, 36, 4096, c);
            else if (group == WIDE_NORMAL)
               rect(q, 2399, 47, 5599, 78, 0, 5.f / 64, 1, 36.f / 64, c);
            else
               rect(q, 3071, 47, 7167, 78, 0, 5, 4096, 36, c);
         } else if (viewport) {
            for (unsigned j = 0; j < 4; ++j) {
               if (group == PROJECTED) {
                  q[j].x += ((round + 3) >> j) & 1 ? 0x1p-12f : -0x1p-12f;
                  q[j].y -= ((round + 3) >> j) & 1 ? 0x1p-12f : -0x1p-12f;
               } else if (group == OFFSCREEN)
                  q[j].x -= 186;
               else
                  q[j].y += .25f;
            }
         }
         const struct mfws_vertex list[] = {q[0], q[1], q[2], q[1], q[3], q[2]};
         const bool triangles = viewport && group == PROJECTED;
         struct mfws_draw d = {.dst = dst,
                               .tex = {s},
                               .verts = triangles ? list : q,
                               .count = triangles ? 6u : 4u,
                               .strip = !triangles,
                               .op = MFWS_OP_IMG,
                               .in = {MFWS_IN_TEX, MFWS_IN_WHT},
                               .blend = a.over ? MFWS_BLEND_SOVER : MFWS_BLEND_NONE,
                               .clip_x1 = (int)tw,
                               .clip_y1 = (int)th};
         for (unsigned step = 0; step < NPATHS; step++) {
            current = order(round, step);
            memcpy(to->map, bg, dp * th);
            if (!sync_bo(to))
               return 4;
            const uint64_t start = mf_perf_now_ns();
            for (unsigned layer = 0; layer < a.layers; layer++)
               if (!code[current].draw(conn, &d))
                  return 3;
            code[current].flush();
            record_time(&times[current], round, mf_perf_now_ns() - start);
            if (!hardware)
               continue;
            if (!sync_bo(to))
               return 4;
            memcpy(snapshot[current], to->map, dp * th);
         }
         if (hardware)
            for (unsigned i = 1; i < NPATHS; i++)
               compare(&differences[i], snapshot[0], snapshot[i], dp * th);
         tested += (unsigned long long)tw * th;
      }
      if (!hardware)
         continue;
      printf("%s %ux%u x%u published %.3f ms", a.name, w, h, a.layers, milliseconds(times));
      for (unsigned i = 1; i < NPATHS; i++) {
         struct changes result = differences[i];
         printf(" | %s %.3f ms changes %u max %u >2 %u", code[i].name, milliseconds(&times[i]), result.count,
                result.peak, result.large);
      }
      putchar('\n');
      failures += differences[ACTIVE].count;
   }
   if (hardware)
      printf("Compared %llu synthetic pixels per path, current %u changed vs published\n", tested, failures);
   free(bg);
   for (unsigned i = 0; i < NPATHS; i++)
      free(snapshot[i]);
   return failures != 0;
}

static int stack(void) { return stack_draws(false); }
static int viewport(void) { return stack_draws(true); }

int
main(int argc, char **argv)
{
   setbuf(stdout, NULL);
   hardware = argc == 3 && !strcmp(argv[1], "--hw");
   if (argc != 1 && !hardware)
      return 1;
   int (*test)(void) = NULL;
   if (hardware) {
      if (!strcmp(argv[2], "--layers"))
         test = layers;
      else if (!strcmp(argv[2], "--precision"))
         test = precision;
      else if (!strcmp(argv[2], "--stack"))
         test = stack;
      else if (!strcmp(argv[2], "--viewport"))
         test = viewport;
      else
         return 1;
   }
   struct mf_iokit io;
   struct mf_offline off;
   void *backend = hardware ? (void *)&io : (void *)&off;
   if (hardware) {
      if (!mf_iokit_open(&io, stdout))
         return 2;
      conn = io.conn;
   } else
      mf_offline_init(&off);
   if (!mf_device_init(&g_dev, hardware ? &mf_iokit_ops : &mf_offline_ops, backend))
      return 2;
   for (unsigned v = 0; v < NPATHS; v++)
      if (!code[v].init(hardware ? code[v].hardware : code[v].offline, backend, NULL, NULL))
         return 2;
   if (!hardware) {
      if (layers() || precision() || stack() || viewport())
         return 3;
      printf("PASS %u renderers compiled and encoded offline. Pixel comparisons require the Pi.\n", NPATHS);
      return 0;
   }
   int result = test();
   if (result)
      fprintf(stderr, "FAIL renderer comparison (%d)\n", result);
   return result;
}
