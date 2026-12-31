// Offline capability tests. No VT decoder registration or GPU is needed.
#include "../../media/hevc/src/registration.h"
#include <assert.h>
#include <stdio.h>

static int integer(CFTypeRef n) {
    int value;
    assert(n && CFGetTypeID(n) == CFNumberGetTypeID());
    assert(CFNumberGetValue(n, kCFNumberIntType, &value));
    return value;
}

static void check(FourCharCode type, bool hardware, bool advertised) {
    int rating = hardware ? 1000 : 100;
    CFStringRef name = CFSTR("test.provider");
    CFDictionaryRef info = mhp_decoder_info(type, name, hardware, rating);
    assert(info && CFDictionaryGetCount(info) == (advertised ? 4 : 3));
    assert(CFEqual(CFDictionaryGetValue(info, CFSTR("CMClassImplementationID")), name));
    assert(CFDictionaryGetValue(info, CFSTR("VTIsHardwareAccelerated")) ==
           (hardware ? kCFBooleanTrue : kCFBooleanFalse));
    assert(integer(CFDictionaryGetValue(info, CFSTR("VTRating"))) == rating);
    CFDictionaryRef caps = CFDictionaryGetValue(info, CFSTR("VTDecoderCapabilities"));
    assert((caps != NULL) == advertised);
    if (!caps) { CFRelease(info); return; }
    CFRetain(caps);
    CFRelease(info);
    assert(CFDictionaryGetCount(caps) == 2);
    CFArrayRef profiles = CFDictionaryGetValue(caps, CFSTR("VTSupportedProfileArray"));
    CFDictionaryRef details = CFDictionaryGetValue(caps, CFSTR("VTPerProfileDetails"));
    assert(profiles && CFArrayGetCount(profiles) == 2);
    assert(details && CFDictionaryGetCount(details) == 2);
    for (int i = 0; i < 2; i++) {
        assert(integer(CFArrayGetValueAtIndex(profiles, i)) == i + 1);
        CFDictionaryRef limits = CFDictionaryGetValue(details, i == 0 ? CFSTR("1") : CFSTR("2"));
        assert(limits && CFDictionaryGetCount(limits) == 2);
        assert(integer(CFDictionaryGetValue(limits, CFSTR("VTMaxDecodeLevel"))) == 153);
        assert(integer(CFDictionaryGetValue(limits, CFSTR("VTMaxPlaybackLevel"))) == 153);
    }
    CFRelease(caps);
}

int main(void) {
    assert(!mhp_decoder_info('hvc1', NULL, true, 1000));
    check('hvc1', true, true);
    check('hev1', true, true);
    check('hvc1', false, false);
    check('hev1', false, false);
    check('dvhe', true, false);
    check('dvhe', false, false);
    check('avc1', true, false);
    puts("Verified HEVC Main and Main 10 hardware profiles and separate software registrations.");
}
