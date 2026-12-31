// Capability information for the ARM64 VideoToolbox provider.
#ifndef MH_REGISTRATION_H
#define MH_REGISTRATION_H
#include <CoreFoundation/CoreFoundation.h>
#include <stdbool.h>

// AVFoundation tests profile support before it asks for a decompression
// session. With only VTIsHardwareAccelerated it uses the software limit
// (level 5.0 on 26B131), even when a direct session handles level 5.1.
// The BCM2712 service supports 4:2:0 Main and Main 10 up to 2160p60.
// Keep format, DPB, reference, tile and memory checks in the decoder.
static CFDictionaryRef mhp_hevc_capabilities(void) {
    const int main_id = 1, main10_id = 2, level_51 = 153;
    const void *ids[] = {CFNumberCreate(NULL, kCFNumberIntType, &main_id),
                         CFNumberCreate(NULL, kCFNumberIntType, &main10_id)};
    CFNumberRef level = CFNumberCreate(NULL, kCFNumberIntType, &level_51);
    CFArrayRef profiles = NULL;
    CFDictionaryRef limits = NULL, details = NULL, result = NULL;
    if (!ids[0] || !ids[1] || !level) goto out;
    profiles = CFArrayCreate(NULL, ids, 2, &kCFTypeArrayCallBacks);
    const void *level_keys[] = {CFSTR("VTMaxDecodeLevel"), CFSTR("VTMaxPlaybackLevel")};
    const void *levels[] = {level, level};
    limits = CFDictionaryCreate(NULL, level_keys, levels, 2, &kCFTypeDictionaryKeyCallBacks,
                                &kCFTypeDictionaryValueCallBacks);
    if (!profiles || !limits) goto out;
    const void *profile_keys[] = {CFSTR("1"), CFSTR("2")};
    const void *by_id[] = {limits, limits};
    details = CFDictionaryCreate(NULL, profile_keys, by_id, 2, &kCFTypeDictionaryKeyCallBacks,
                                 &kCFTypeDictionaryValueCallBacks);
    if (!details) goto out;
    const void *keys[] = {CFSTR("VTSupportedProfileArray"), CFSTR("VTPerProfileDetails")};
    const void *values[] = {profiles, details};
    result = CFDictionaryCreate(NULL, keys, values, 2, &kCFTypeDictionaryKeyCallBacks,
                                &kCFTypeDictionaryValueCallBacks);
out:
    if (details) CFRelease(details);
    if (limits) CFRelease(limits);
    if (profiles) CFRelease(profiles);
    if (level) CFRelease(level);
    if (ids[1]) CFRelease(ids[1]);
    if (ids[0]) CFRelease(ids[0]);
    return result;
}

static CFDictionaryRef mhp_decoder_info(FourCharCode type, CFStringRef name, bool hardware, int rating) {
    if (!name) return NULL;
    CFNumberRef n = CFNumberCreate(NULL, kCFNumberIntType, &rating);
    if (!n) return NULL;
    CFDictionaryRef caps = NULL;
    if (hardware && (type == 'hvc1' || type == 'hev1')) caps = mhp_hevc_capabilities();
    const void *keys[] = {CFSTR("CMClassImplementationID"), CFSTR("VTIsHardwareAccelerated"),
                          CFSTR("VTRating"), CFSTR("VTDecoderCapabilities")};
    const void *values[] = {name, hardware ? kCFBooleanTrue : kCFBooleanFalse, n, caps};
    CFDictionaryRef info = CFDictionaryCreate(NULL, keys, values, caps ? 4 : 3,
                                            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (caps) CFRelease(caps);
    CFRelease(n);
    return info;
}
#endif
