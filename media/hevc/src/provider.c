#include "provider.h"
#include "engine.h"
#include "registration.h"
#include "software.h"
#include "panel10.h"
#include <libkern/OSCacheControl.h>
#include <IOSurface/IOSurfaceRef.h>
#include <VideoToolbox/VideoToolbox.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
typedef struct CMBaseProtocolVTable CMBaseProtocolVTable;
typedef struct CMBaseProtocolTable CMBaseProtocolTable;
#include <VTVideoDecoderSPI.h>
_Static_assert(sizeof(CMBaseClassVersion) == 8 && offsetof(CMBaseClass, derivedStorageSize) == 8 && offsetof(CMBaseClass, invalidate) == 24, "base layout");
_Static_assert(offsetof(VTVideoDecoderClass, startSession) == 8 && offsetof(VTVideoDecoderClass, finishDelayedFrames) == 56, "class layout");

void (*mhp_note)(const char *, int);
static void note(const char *what, int value) { if (mhp_note) mhp_note(what, value); }

// Looked up when VideoToolbox is there: linking these would load it, CoreMedia
// and CoreVideo into every program that uses Metal.
#define FUNCTIONS(X) \
    X(VTVideoDecoderGetClassID) X(VTDecoderSessionGetPixelBufferPool) X(VTDecoderSessionSetPixelBufferAttributes) \
    X(VTDecoderSessionEmitDecodedFrame) X(CMDerivedObjectCreate) X(CMBaseObjectGetDerivedStorage) \
    X(CMFormatDescriptionGetExtension) X(CMFormatDescriptionGetMediaSubType) X(CMFormatDescriptionEqual) \
    X(CMSampleBufferGetDataBuffer) X(CMSampleBufferGetFormatDescription) X(CMSampleBufferGetNumSamples) \
    X(CMSampleBufferGetPresentationTimeStamp) X(CMGetAttachment) \
    X(CMBlockBufferGetDataPointer) X(CMBlockBufferGetDataLength) X(CMBlockBufferCopyDataBytes) \
    X(CVPixelBufferPoolCreatePixelBuffer) X(CVPixelBufferPoolGetPixelBufferAttributes) X(CVPixelBufferLockBaseAddress) X(CVPixelBufferUnlockBaseAddress) \
    X(CVPixelBufferGetBaseAddressOfPlane) X(CVPixelBufferGetBytesPerRowOfPlane) X(CVPixelBufferGetPixelFormatType) \
    X(CVPixelBufferGetWidth) X(CVPixelBufferGetHeight) X(CVPixelBufferGetIOSurface) X(CVBufferRemoveAllAttachments)
#define STRINGS(X) \
    X(kCVPixelBufferPixelFormatTypeKey) X(kCVPixelBufferWidthKey) X(kCVPixelBufferHeightKey) X(kCVPixelBufferIOSurfacePropertiesKey) \
    X(kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms) X(kCMFormatDescriptionExtension_ContainsAlphaChannel) \
    X(kCMSampleBufferAttachmentKey_ResetDecoderBeforeDecoding) X(kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder) \
    X(kVTDecompressionPropertyKey_ReducedResolutionDecode) X(kVTDecompressionResolutionKey_Width) X(kVTDecompressionResolutionKey_Height) \
    X(kVTPropertyReadWriteStatusKey) X(kVTPropertyReadWriteStatus_ReadWrite)
#define PANEL_FUNCTIONS(X) X(CVPixelBufferGetPlaneCount) X(CVPixelBufferGetWidthOfPlane) X(CVPixelBufferGetHeightOfPlane)
static struct {
#define X(name) __typeof__(&name) name;
    FUNCTIONS(X)
    PANEL_FUNCTIONS(X)
#undef X
#define X(name) const CFStringRef *name;
    STRINGS(X)
#undef X
    OSStatus (*registerDecoder)(FourCharCode, CFDictionaryRef, void *);
} vt;
static bool resolve(void) {
#define X(name) if (!(*(void **)&vt.name = dlsym(RTLD_DEFAULT, #name))) return false;
    FUNCTIONS(X)
    STRINGS(X)
#undef X
    // A missing plane accessor disables only the optional Cinema property.
#define X(name) *(void **)&vt.name = dlsym(RTLD_DEFAULT, #name);
    PANEL_FUNCTIONS(X)
#undef X
    return (*(void **)&vt.registerDecoder = dlsym(RTLD_DEFAULT, "VTRegisterVideoDecoderWithInfo")) != 0 && mhs_resolve();
}

struct provider {
    VTVideoDecoderSession session;
    struct mhe *engine;
    CMVideoFormatDescriptionRef format;
    bool software;                  // made by the entry without hardware
    struct { OSType format; uint32_t width, height; } offered;      // what the pixel buffer pool was made for
};
static struct provider *self_of(void *object) { return vt.CMBaseObjectGetDerivedStorage((CMBaseObjectRef)object); }

static OSStatus status_of(enum mhe_status s) {
    switch (s) {
    case MHE_OK: case MHE_SKIPPED: return noErr;
    case MHE_NO_REFERENCE: case MHE_LEADING: return kVTVideoDecoderReferenceMissingErr;
    case MHE_UNSUPPORTED: return kVTVideoDecoderUnsupportedDataFormatErr;
    case MHE_DEAD: return kVTVideoDecoderMalfunctionErr;
    default: return kVTVideoDecoderBadDataErr;
    }
}
static CFDataRef copy_hvcc(CMFormatDescriptionRef f) {
    CFDictionaryRef atoms = vt.CMFormatDescriptionGetExtension(f, *vt.kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms);
    if (!atoms || CFGetTypeID(atoms) != CFDictionaryGetTypeID()) return 0;
    if (CFDictionaryContainsKey(atoms, CFSTR("lhvC"))) return 0;       // several views
    if (vt.CMFormatDescriptionGetExtension(f, *vt.kCMFormatDescriptionExtension_ContainsAlphaChannel) == kCFBooleanTrue) return 0;
    CFTypeRef v = CFDictionaryGetValue(atoms, CFSTR("hvcC"));
    if (v && CFGetTypeID(v) == CFArrayGetTypeID() && CFArrayGetCount(v) == 1) v = CFArrayGetValueAtIndex(v, 0);
    return v && CFGetTypeID(v) == CFDataGetTypeID() ? CFRetain(v) : 0;
}
static OSType format_of(uint32_t depth, uint32_t full_range) {
    return depth == 8 ? (full_range ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange)
                      : (full_range ? kCVPixelFormatType_420YpCbCr10BiPlanarFullRange : kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange);
}
static CFDictionaryRef wish(OSType f, uint32_t w, uint32_t h) {     // f 0: whatever comes
    int format = (int)f, width = (int)w, height = (int)h, n = 1;
    CFTypeRef keys[4] = {*vt.kCVPixelBufferIOSurfacePropertiesKey}, values[4] = {CFDictionaryCreate(0, 0, 0, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks)};
    if (f) { keys[n] = *vt.kCVPixelBufferPixelFormatTypeKey; values[n++] = CFNumberCreate(0, kCFNumberIntType, &format); }
    if (w) { keys[n] = *vt.kCVPixelBufferWidthKey; values[n++] = CFNumberCreate(0, kCFNumberIntType, &width); }
    if (h) { keys[n] = *vt.kCVPixelBufferHeightKey; values[n++] = CFNumberCreate(0, kCFNumberIntType, &height); }
    CFDictionaryRef d = CFDictionaryCreate(0, keys, values, n, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    while (n) CFRelease(values[--n]);
    return d;
}
static OSStatus offer(struct provider *p, OSType format, uint32_t width, uint32_t height) {
    if (p->offered.format == format && p->offered.width == width && p->offered.height == height) return noErr;
    CFDictionaryRef d = wish(format, width, height);
    OSStatus r = vt.VTDecoderSessionSetPixelBufferAttributes(p->session, d);
    CFRelease(d);
    if (!r) { p->offered.format = format; p->offered.width = width; p->offered.height = height; }
    return r;
}
// A buffer of the client's pool, if it has the format and size we need.
static CVPixelBufferRef fresh(struct provider *p, OSType format, uint32_t width, uint32_t height) {
    if (offer(p, format, width, height)) return 0;
    CVPixelBufferPoolRef pool = vt.VTDecoderSessionGetPixelBufferPool(p->session);
    CVPixelBufferRef b = 0;
    if (!pool || vt.CVPixelBufferPoolCreatePixelBuffer(0, pool, &b) || !b) return 0;
    if (vt.CVPixelBufferGetPixelFormatType(b) == format && vt.CVPixelBufferGetWidth(b) == width && vt.CVPixelBufferGetHeight(b) == height) return b;
    CFRelease(b);
    return 0;
}

// On threads of the engine, see mhe_client.
static void drop(void *made) { CFRelease(made); }
static void *make_picture(void *context, const struct mhe_info *i, struct mhe_surface *s) {
    CVPixelBufferRef b = fresh(context, format_of(i->depth, i->full_range), i->width, i->height);
    IOSurfaceRef memory = b ? vt.CVPixelBufferGetIOSurface(b) : 0;
    // The addresses are valid only while locked. For writing, so that the
    // surface counts as changed.
    if (!memory || vt.CVPixelBufferLockBaseAddress(b, 0)) { if (b) drop(b); return 0; }
    s->id = IOSurfaceGetID(memory);
    for (int plane = 0; plane < 2; plane++) {
        s->offset[plane] = (uint32_t)((uint8_t *)vt.CVPixelBufferGetBaseAddressOfPlane(b, plane) - (uint8_t *)IOSurfaceGetBaseAddress(memory));
        s->stride[plane] = (uint32_t)vt.CVPixelBufferGetBytesPerRowOfPlane(b, plane);
    }
    vt.CVPixelBufferUnlockBaseAddress(b, 0);
    return b;
}
// Optional, explicitly requested by ONE UP Cinema for one reduced session.
// The source belongs to this decoder and remains held through the callback.
#define PANEL_CPU_KEY CFSTR("local.oneup.cinema.CPUScale.v1")
static bool panel_available(const struct provider *p) {
    if (!p || p->software || !mhe_can_reduce(p->engine) || !vt.CVPixelBufferGetPlaneCount ||
        !vt.CVPixelBufferGetHeightOfPlane || !vt.CVPixelBufferGetWidthOfPlane) return false;
    const char *name = getprogname();
    return name && !strcmp(name, "Cinema");
}
static bool panel_surface(CVPixelBufferRef b, IOSurfaceRef memory, struct panel_output *out) {
    if (!IOSurfaceGetID(memory) || IOSurfaceGetWidth(memory) != 1920 || IOSurfaceGetHeight(memory) != 1080 ||
        IOSurfaceGetPixelFormat(memory) != kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange ||
        IOSurfaceGetPlaneCount(memory) != 2 || vt.CVPixelBufferGetPlaneCount(b) != 2) return false;
    out->base = IOSurfaceGetBaseAddress(memory);
    out->size = IOSurfaceGetAllocSize(memory);
    for (unsigned k = 0; k < 2; ++k) {
        const size_t width = 1920u >> k, rows = 1080u >> k;
        out->plane[k] = vt.CVPixelBufferGetBaseAddressOfPlane(b, k);
        out->stride[k] = vt.CVPixelBufferGetBytesPerRowOfPlane(b, k);
        if (out->plane[k] != IOSurfaceGetBaseAddressOfPlane(memory, k) ||
            out->stride[k] != IOSurfaceGetBytesPerRowOfPlane(memory, k) ||
            vt.CVPixelBufferGetWidthOfPlane(b, k) != width || IOSurfaceGetWidthOfPlane(memory, k) != width ||
            vt.CVPixelBufferGetHeightOfPlane(b, k) != rows || IOSurfaceGetHeightOfPlane(memory, k) != rows) return false;
    }
    return true;
}
static void *copy_panel(void *context, const struct mhe_info *i, const struct mhe_columns *c) {
    if (!panel_input(i, c)) return NULL;
    CVPixelBufferRef b = fresh(context, kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange, 1920, 1080);
    IOSurfaceRef memory = b ? vt.CVPixelBufferGetIOSurface(b) : NULL;
    if (!memory || vt.CVPixelBufferLockBaseAddress(b, 0)) { if (b) drop(b); return NULL; }
    struct panel_output out;
    bool ok = panel_surface(b, memory, &out) && panel_write(i, c, &out);
    for (unsigned k = 0; ok && k < 2; ++k)
        ok = !sys_cache_control(kCacheFunctionFlushDcache, out.plane[k], out.stride[k] * (1080u >> k));
    if (vt.CVPixelBufferUnlockBaseAddress(b, 0) || !ok) { drop(b); return NULL; }
    return b;
}
static void *software_open(void *context, const struct kept *k) {
    struct provider *p = context;
    if (!k->depth) {
        CFDictionaryRef any = wish(0, 0, 0);
        void *s = mhs_open(k, any);
        CFRelease(any);
        return s;
    }
    const OSType format = format_of(k->depth, k->full_range);
    // Apple's decoder ignores cropping at the left and top: cut that off later.
    if (k->left || k->top) {
        CFDictionaryRef whole = wish(format, 0, 0);
        void *s = mhs_open(k, whole);
        CFRelease(whole);
        return s;
    }
    // Buffers just like the ones we hand out, so that they can go out as they are.
    if (offer(p, format, k->width, k->height)) return 0;
    CVPixelBufferPoolRef pool = vt.VTDecoderSessionGetPixelBufferPool(p->session);
    return pool ? mhs_open(k, vt.CVPixelBufferPoolGetPixelBufferAttributes(pool)) : 0;
}
static CVPixelBufferRef cut(struct provider *p, CVPixelBufferRef from, const struct kept *k) {
    const OSType format = format_of(k->depth, k->full_range);
    const size_t bytes = k->depth == 8 ? 1 : 2;
    if (vt.CVPixelBufferGetPixelFormatType(from) != format || vt.CVPixelBufferGetWidth(from) < k->left + k->width || vt.CVPixelBufferGetHeight(from) < k->top + k->height) return 0;
    CVPixelBufferRef b = fresh(p, format, k->width, k->height);
    if (!b) return 0;
    vt.CVPixelBufferLockBaseAddress(from, kCVPixelBufferLock_ReadOnly);
    vt.CVPixelBufferLockBaseAddress(b, 0);
    for (int plane = 0; plane < 2; plane++) {
        const size_t in = vt.CVPixelBufferGetBytesPerRowOfPlane(from, plane), out = vt.CVPixelBufferGetBytesPerRowOfPlane(b, plane);
        const uint8_t *f = (const uint8_t *)vt.CVPixelBufferGetBaseAddressOfPlane(from, plane) + (k->top >> plane) * in + k->left * bytes;
        uint8_t *t = vt.CVPixelBufferGetBaseAddressOfPlane(b, plane);
        for (uint32_t y = 0; y < k->height >> plane; y++) memcpy(t + y * out, f + y * in, k->width * bytes);
    }
    vt.CVPixelBufferUnlockBaseAddress(b, 0);
    vt.CVPixelBufferUnlockBaseAddress(from, kCVPixelBufferLock_ReadOnly);
    return b;
}
static void software_give(void *s, struct kept *k, bool hidden, bool reset) { mhs_give(s, k, hidden, reset); }
static void *software_take(void *context, void *s, struct kept *k, enum mhe_status *status) {
    struct provider *p = context;
    int32_t r;
    CVPixelBufferRef b = mhs_take(s, k, &r);
    *status = !r ? MHE_OK : r == kVTVideoDecoderReferenceMissingErr ? MHE_NO_REFERENCE
        : r == kVTVideoDecoderMalfunctionErr || r == kVTInvalidSessionErr ? MHE_DEAD : MHE_DAMAGED;
    if (!b) return 0;
    if (k->depth && (k->left || k->top)) {
        CVPixelBufferRef c = cut(p, b, k);
        CFRelease(b);
        if (!c) *status = MHE_DAMAGED;
        return c;
    }
    if (offer(p, vt.CVPixelBufferGetPixelFormatType(b), (uint32_t)vt.CVPixelBufferGetWidth(b), (uint32_t)vt.CVPixelBufferGetHeight(b))) {
        CFRelease(b);
        *status = MHE_DAMAGED;
        return 0;
    }
    // The inner session knows only the stream. Ours adds what the file says, as for any other picture.
    vt.CVBufferRemoveAllAttachments(b);
    return b;
}
static void software_close(void *s) { mhs_close(s); }
static void emit(void *context, void *token, enum mhe_status status, void *taken, bool asynchronous) {
    struct provider *p = context;
    // The same codes and flags as Apple's hardware decoder gives.
    VTDecodeInfoFlags f = asynchronous ? kVTDecodeInfo_Asynchronous : 0;
    if (status == MHE_SKIPPED) f |= kVTDecodeInfo_FrameDropped;
    if (status == MHE_LEADING || status == MHE_NO_REFERENCE) f |= kVTDecodeInfo_FrameDropped | kVTDecodeInfo_SkippedLeadingFrameDropped;
    vt.VTDecoderSessionEmitDecodedFrame(p->session, token, status_of(status), f, taken);
    if (taken) CFRelease(taken);
}

static OSStatus start(VTVideoDecoderRef object, VTVideoDecoderSession session, CMVideoFormatDescriptionRef format) {
    struct provider *p = self_of(object);
    if (!p || p->engine || !session || !format) return kVTParameterErr;
    const FourCharCode type = vt.CMFormatDescriptionGetMediaSubType(format);
    if (type != kCMVideoCodecType_HEVC && type != 'hev1') return kVTVideoDecoderUnsupportedDataFormatErr;       // real Dolby Vision
    CFDataRef h = copy_hvcc(format);
    if (!h) return kVTVideoDecoderUnsupportedDataFormatErr;
    struct mhe_client c = {p, make_picture, drop, emit, software_open, software_give, software_take, software_close, note};
    struct mhe_info info;
    p->session = session;
    enum mhe_status s = mhe_probe(CFDataGetBytePtr(h), (size_t)CFDataGetLength(h), &info);
    const bool known = !s;          // otherwise the first picture tells
    if (p->software) s = mhe_create_software(CFDataGetBytePtr(h), (size_t)CFDataGetLength(h), &c, &p->engine);
    else if (!s) s = mhe_create(CFDataGetBytePtr(h), (size_t)CFDataGetLength(h), &c, &p->engine);
    CFRelease(h);
    OSStatus r = s ? kVTVideoDecoderUnsupportedDataFormatErr : !known ? noErr : offer(p, format_of(info.depth, info.full_range), info.width, info.height);
    if (!r) p->format = CFRetain(format);
    else if (p->engine) { mhe_destroy(p->engine); p->engine = 0; }
    note(p->software ? "start in software" : "start", r);
    return r;
}
static OSStatus invalidate(CMBaseObjectRef object) {
    struct provider *p = self_of(object);
    struct mhe *e = p->engine;
    p->engine = 0;
    if (e) mhe_destroy(e);
    if (p->format) CFRelease(p->format);
    p->format = 0;
    return noErr;
}
static void finalize(CMBaseObjectRef object) { invalidate(object); }

static OSStatus decode(VTVideoDecoderRef object, VTVideoDecoderFrame frame, CMSampleBufferRef sample, VTDecodeFrameFlags flags, VTDecodeInfoFlags *info) {
    struct provider *p = self_of(object);
    if (!p->engine) return kVTInvalidSessionErr;
    CMFormatDescriptionRef f = vt.CMSampleBufferGetFormatDescription(sample);
    CMBlockBufferRef b = vt.CMSampleBufferGetDataBuffer(sample);
    if (!b || vt.CMSampleBufferGetNumSamples(sample) != 1) return kVTVideoDecoderBadDataErr;
    if (f && f != p->format && !vt.CMFormatDescriptionEqual(f, p->format)) {
        CFDataRef h = copy_hvcc(f);
        enum mhe_status s = h ? mhe_parameters(p->engine, CFDataGetBytePtr(h), (size_t)CFDataGetLength(h)) : MHE_UNSUPPORTED;
        if (h) CFRelease(h);
        if (s) return status_of(s);
        CFRetain(f);
        CFRelease(p->format);
        p->format = f;
    }
    size_t size = vt.CMBlockBufferGetDataLength(b), at_once = 0;
    char *data = 0;
    void *copy = 0;
    if (!size || size > 64u << 20) return kVTVideoDecoderBadDataErr;
    if (vt.CMBlockBufferGetDataPointer(b, 0, &at_once, 0, &data) || at_once < size) {
        data = copy = malloc(size);
        if (!copy || vt.CMBlockBufferCopyDataBytes(b, 0, size, copy)) { free(copy); return kVTVideoDecoderBadDataErr; }
    }
    const bool asynchronous = flags & kVTDecodeFrame_EnableAsynchronousDecompression;
    if (info && asynchronous) *info |= kVTDecodeInfo_Asynchronous;
    const CMTime t = vt.CMSampleBufferGetPresentationTimeStamp(sample);
    const bool timed = (t.flags & (kCMTimeFlags_Valid | kCMTimeFlags_ImpliedValueFlagsMask)) == kCMTimeFlags_Valid && t.timescale > 0;
    enum mhe_status s = mhe_decode(p->engine, (const uint8_t *)data, size, frame,
        timed ? (int64_t)((double)t.value * 1e6 / t.timescale) : MHE_NO_TIME,
        (flags & kVTDecodeFrame_1xRealTimePlayback ? MHE_IN_TIME : 0) |
        (flags & kVTDecodeFrame_DoNotOutputFrame ? MHE_HIDDEN : 0) | (asynchronous ? MHE_ASYNCHRONOUS : 0) |
        (vt.CMGetAttachment(sample, *vt.kCMSampleBufferAttachmentKey_ResetDecoderBeforeDecoding, 0) == kCFBooleanTrue ? MHE_RESET : 0));
    free(copy);
    return s ? kVTInvalidSessionErr : noErr;       // only when closing
}
static OSStatus finish(VTVideoDecoderRef object) {
    struct provider *p = self_of(object);
    if (p->engine) mhe_finish(p->engine);
    return noErr;
}
static Boolean accepts(VTVideoDecoderRef object, CMVideoFormatDescriptionRef format) {
    struct provider *p = self_of(object);
    if (!p->engine || !format || vt.CMFormatDescriptionGetMediaSubType(format) != vt.CMFormatDescriptionGetMediaSubType(p->format)) return false;
    CFDataRef h = copy_hvcc(format), old = copy_hvcc(p->format);
    struct mhe_info a, b;
    bool same = h && old && !mhe_probe(CFDataGetBytePtr(h), (size_t)CFDataGetLength(h), &a) &&
        !mhe_probe(CFDataGetBytePtr(old), (size_t)CFDataGetLength(old), &b) && !memcmp(&a, &b, sizeof a);
    if (h) CFRelease(h);
    if (old) CFRelease(old);
    return same;
}
// This optional property changes only the output of the current decompression session.
// The converter continues to read the full coded picture. No hidden or cropped pixels may enter it.
static bool positive_dimension(CFDictionaryRef d, CFStringRef key, int *out) {
    CFNumberRef n = CFDictionaryGetValue(d, key);
    return n && CFGetTypeID(n) == CFNumberGetTypeID() && CFNumberGetValue(n, kCFNumberIntType, out) && *out > 0;
}
static OSStatus set_property(CMBaseObjectRef object, CFStringRef key, CFTypeRef value) {
    struct provider *p = self_of(object);
    if (CFEqual(key, PANEL_CPU_KEY)) {
        if (!panel_available(p)) return kVTPropertyNotSupportedErr;
        if (value == kCFBooleanFalse) return mhe_panel_enabled(p->engine) ? kVTPropertyReadOnlyErr : noErr;
        if (value != kCFBooleanTrue) return kVTParameterErr;
        return mhe_enable_panel(p->engine, copy_panel) ? noErr : kVTPropertyReadOnlyErr;
    }
    if (!CFEqual(key, *vt.kVTDecompressionPropertyKey_ReducedResolutionDecode) || !mhe_can_reduce(p->engine))
        return kVTPropertyNotSupportedErr;
    int width = 3840, height = 2160;
    if (value && (CFGetTypeID(value) != CFDictionaryGetTypeID() ||
        !positive_dimension(value, *vt.kVTDecompressionResolutionKey_Width, &width) ||
        !positive_dimension(value, *vt.kVTDecompressionResolutionKey_Height, &height))) return kVTParameterErr;
    // VideoToolbox asks for the smallest supported output at least as large as the request.
    if (width > 3840 || height > 2160) return kVTParameterErr;
    return mhe_reduce(p->engine, width <= 1920 && height <= 1080) ? noErr : kVTPropertyReadOnlyErr;
}
static OSStatus copy_property(CMBaseObjectRef object, CFStringRef key, CFAllocatorRef allocator, void *out) {
    struct provider *p = self_of(object);
    if (CFEqual(key, PANEL_CPU_KEY)) {
        if (!panel_available(p)) return kVTPropertyNotSupportedErr;
        *(CFTypeRef *)out = CFRetain(mhe_panel_enabled(p->engine) ? kCFBooleanTrue : kCFBooleanFalse);
        return noErr;
    }
    if (CFEqual(key, *vt.kVTDecompressionPropertyKey_ReducedResolutionDecode) && mhe_can_reduce(p->engine)) {
        const bool half = mhe_reduced(p->engine);
        const int width = half ? 1920 : 3840, height = half ? 1080 : 2160;
        const void *keys[] = {*vt.kVTDecompressionResolutionKey_Width, *vt.kVTDecompressionResolutionKey_Height};
        const void *values[] = {CFNumberCreate(allocator, kCFNumberIntType, &width), CFNumberCreate(allocator, kCFNumberIntType, &height)};
        CFDictionaryRef d = values[0] && values[1] ? CFDictionaryCreate(allocator, keys, values, 2,
            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks) : NULL;
        if (values[0]) CFRelease(values[0]);
        if (values[1]) CFRelease(values[1]);
        if (!d) return kVTAllocationFailedErr;
        *(CFTypeRef *)out = d;
        return noErr;
    }
    if (!CFEqual(key, *vt.kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder)) return kVTPropertyNotSupportedErr;
    *(CFTypeRef *)out = CFRetain(p->engine && mhe_in_software(p->engine) ? kCFBooleanFalse : kCFBooleanTrue);
    return noErr;
}

static OSStatus copy_supported(VTVideoDecoderRef object, CFDictionaryRef *out) {
    const void *keys[] = {*vt.kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder, *vt.kVTDecompressionPropertyKey_ReducedResolutionDecode, PANEL_CPU_KEY};
    const void *access = *vt.kVTPropertyReadWriteStatusKey, *rw = *vt.kVTPropertyReadWriteStatus_ReadWrite;
    CFDictionaryRef none = CFDictionaryCreate(0, 0, 0, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!none) return kVTAllocationFailedErr;
    CFDictionaryRef description = mhe_can_reduce(self_of(object)->engine) ?
        CFDictionaryCreate(0, &access, &rw, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks) : NULL;
    const void *values[] = {none, description, description};
    const CFIndex count = !description ? 1 : panel_available(self_of(object)) ? 3 : 2;
    *out = CFDictionaryCreate(0, keys, values, count, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (description) CFRelease(description);
    CFRelease(none);
    return *out ? noErr : kVTAllocationFailedErr;
}

static const CMBaseClass base __attribute__((aligned(8))) = {.version = kCMBaseObject_ClassVersion_1, .derivedStorageSize = sizeof(struct provider),
    .invalidate = invalidate, .finalize = finalize, .copyProperty = copy_property, .setProperty = set_property};
// Version 2: VideoToolbox asks canAcceptFormatDescription only from there on.
static const VTVideoDecoderClass codec __attribute__((aligned(8))) = {.version = kVTVideoDecoder_ClassVersion_2, .startSession = start, .decodeFrame = decode,
    .copySupportedPropertyDictionary = (VTVideoDecoderFunction_TBD)(void *)copy_supported,
    .canAcceptFormatDescription = (VTVideoDecoderFunction_TBD)(void *)accepts, .finishDelayedFrames = (VTVideoDecoderFunction_TBD)(void *)finish};
static const VTVideoDecoderVTable table __attribute__((aligned(8))) = {{0, &base}, &codec};

static OSStatus make(CFAllocatorRef allocator, bool software, VTVideoDecoderRef *out) {
    CMBaseObjectRef o = 0;
    OSStatus r = vt.CMDerivedObjectCreate(allocator, &table.base, vt.VTVideoDecoderGetClassID(), &o);
    if (r || !o) return r ? r : kVTAllocationFailedErr;
    memset(self_of(o), 0, sizeof(struct provider));
    self_of(o)->software = software;
    *out = (VTVideoDecoderRef)o;
    return noErr;
}
static OSStatus factory(FourCharCode type, CFAllocatorRef allocator, VTVideoDecoderRef *out) {
    if (!out) return kVTParameterErr;
    *out = 0;
    if ((type != kCMVideoCodecType_HEVC && type != 'hev1' && type != 'dvhe') || mhs_making() || !mhe_available()) { note("factory refused", (int)type); return kVTVideoDecoderUnsupportedDataFormatErr; }
    return make(allocator, false, out);
}
// Apple has no decoder for hev1. So when the entry above refuses, VideoToolbox
// comes here, and the stream goes to Apple's hvc1 software decoder.
static OSStatus software_factory(FourCharCode type, CFAllocatorRef allocator, VTVideoDecoderRef *out) {
    if (!out) return kVTParameterErr;
    *out = 0;
    if ((type != 'hev1' && type != 'dvhe') || mhs_making()) return kVTVideoDecoderUnsupportedDataFormatErr;
    return make(allocator, true, out);
}

static void enter(FourCharCode type, CFStringRef name, bool hardware, int rating, void *make_one) {
    CFDictionaryRef d = mhp_decoder_info(type, name, hardware, rating);
    if (!d) return;
    note(hardware ? "registered" : "registered without hardware", vt.registerDecoder(type, d, make_one));
    CFRelease(d);
}
// VideoToolbox looks for PQ video in hev1 only under dvhe. With hvc1 it asks for
// dvh1 first and then for hvc1, so that needs nothing.
static void enroll(void) {
    static atomic_bool hardware, software;
    if (!resolve()) return;
    // Asked here and again for every session: no service, no entry.
    if (!atomic_load(&hardware) && mhe_available() && !atomic_exchange(&hardware, true)) {
        enter(kCMVideoCodecType_HEVC, CFSTR("io.github.cosmo.pectin.hevc.hvc1"), true, 1000, (void *)factory);
        enter('hev1', CFSTR("io.github.cosmo.pectin.hevc.hev1"), true, 1000, (void *)factory);
        enter('dvhe', CFSTR("io.github.cosmo.pectin.hevc.hev1.pq"), true, 1000, (void *)factory);
    }
    // Needs no service. The lower rating puts it behind the hardware.
    if (!atomic_exchange(&software, true)) {
        enter('hev1', CFSTR("io.github.cosmo.pectin.hevc.hev1.software"), false, 100, (void *)software_factory);
        enter('dvhe', CFSTR("io.github.cosmo.pectin.hevc.hev1.software.pq"), false, 100, (void *)software_factory);
    }
}
static void image_added(const struct mach_header *header, intptr_t slide) {
    (void)slide;
    static const char tail[] = "/VideoToolbox.framework/Versions/A/VideoToolbox";
    Dl_info i;
    if (!dladdr(header, &i) || !i.dli_fname) return;
    size_t n = strlen(i.dli_fname);
    if (n >= sizeof tail - 1 && !strcmp(i.dli_fname + n - (sizeof tail - 1), tail)) enroll();
}
void mhp_install(void) { _dyld_register_func_for_add_image(image_added); }
