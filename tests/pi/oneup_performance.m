// Synthetic render, compressed video and compositor tests for a logged-in user.
// No screen capture, input hooks, preferences, private files or network access.
#import <AppKit/AppKit.h>
#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <IOKit/IOKitLib.h>
#import <Metal/Metal.h>
#import <QuartzCore/QuartzCore.h>
#import <VideoToolbox/VideoToolbox.h>
#include <stdatomic.h>
#include <string.h>

static double now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9; }
static id property(const char *cls, NSString *key) {
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(cls));
    if (!s) return nil;
    id result = CFBridgingRelease(IORegistryEntryCreateCFProperty(s, (__bridge CFStringRef)key, NULL, 0));
    IOObjectRelease(s);
    return result;
}
static NSDictionary *stats(void) { return property("PectinV3DAccelerator", @"PerformanceStatistics"); }
static long long media(NSString *key) {
    NSNumber *n = property("IOPlatformExpert", key) ?: property("IOPlatformExpertDevice", key);
    return n.longLongValue;
}
static long long delta(NSDictionary *before, NSDictionary *after, NSString *key) {
    return [after[key] longLongValue] - [before[key] longLongValue];
}

static int render(id<MTLDevice> d) {
    NSString *code =
        @"#include <metal_stdlib>\nusing namespace metal;\n"
         "vertex float4 cover(uint i [[vertex_id]]) { return float4(i == 1 ? 3.f : -1.f, i == 2 ? 3.f : -1.f, 0.f, 1.f); }\n"
         "fragment float4 paint(float4 p [[position]], constant uint &n [[buffer(0)]]) {"
         " uint x = uint(p.x) + 37u*uint(p.y) + n;"
         " return float4(float(x & 255u)/255.f, 0.f, 0.f, 1.f); }";
    NSError *error = nil;
    double start = now();
    id<MTLLibrary> lib = [d newLibraryWithSource:code options:nil error:&error];
    if (!lib) { printf("Metal library unavailable (%ld)\n", (long)error.code); return 2; }
    MTLRenderPipelineDescriptor *pipeline = [MTLRenderPipelineDescriptor new];
    pipeline.vertexFunction = [lib newFunctionWithName:@"cover"];
    pipeline.fragmentFunction = [lib newFunctionWithName:@"paint"];
    pipeline.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
    id<MTLRenderPipelineState> state = [d newRenderPipelineStateWithDescriptor:pipeline error:&error];
    id<MTLCommandQueue> queue = [d newCommandQueue];
    if (!state || !queue) { printf("Metal pipeline unavailable (%ld)\n", (long)error.code); return 3; }
    printf("Metal pipeline creation %.1f ms\n", (now() - start) * 1000);
    const unsigned widths[] = {1280, 1920};
    for (unsigned j = 0; j < 2; ++j) {
        const unsigned width = widths[j], height = width * 5 / 8;
        MTLTextureDescriptor *desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
            width:width height:height mipmapped:NO];
        desc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        desc.storageMode = MTLStorageModeShared;
        id<MTLTexture> tex = [d newTextureWithDescriptor:desc];
        if (!tex) return 4;
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = tex;
        pass.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        unsigned n = 0;
        double total = 0, worst = 0;
        for (; n <= 24; ++n) @autoreleasepool {
            start = now();
            id<MTLCommandBuffer> cb = [queue commandBuffer];
            id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:pass];
            [enc setRenderPipelineState:state];
            [enc setFragmentBytes:&n length:sizeof(n) atIndex:0];
            [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            [enc endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            if (cb.status != MTLCommandBufferStatusCompleted) return 5;
            if (n) {
                double dt = now() - start;
                total += dt;
                worst = MAX(worst, dt);
            }
        }
        unsigned char pixel[4] = {0};
        [tex getBytes:pixel bytesPerRow:4 fromRegion:MTLRegionMake2D(0,0,1,1) mipmapLevel:0];
        BOOL valid = pixel[0] == 0 && pixel[1] == 0 && pixel[2] == 24 && pixel[3] == 255;
        printf("Metal %ux%u offscreen 24 serial frames mean %.2f ms worst %.2f ms sample %s\n",
               width, height, total*1000/24, worst*1000, valid ? "OK" : "FAIL");
        if (!valid) return 6;
    }
    return 0;
}

struct Counts { _Atomic unsigned good, dropped, errors, format; };
static void decoded(void *context, void *token, OSStatus status, VTDecodeInfoFlags flags,
                    CVImageBufferRef b, CMTime pts, CMTime duration) {
    (void)token; (void)pts; (void)duration;
    struct Counts *t = context;
    if (status) ++t->errors;
    else if (!b || flags & kVTDecodeInfo_FrameDropped) ++t->dropped;
    else {
        t->format = CVPixelBufferGetPixelFormatType(b);
        ++t->good;
    }
}
static int video(NSString *path) {
    // The test takes only an explicit local file. No audio track is opened.
    AVURLAsset *a = [AVURLAsset URLAssetWithURL:[NSURL fileURLWithPath:path] options:nil];
    NSError *error = nil;
    AVAssetReader *r = [AVAssetReader assetReaderWithAsset:a error:&error];
    AVAssetTrack *track = [a tracksWithMediaType:AVMediaTypeVideo].firstObject;
    if (!r || !track) return 7;
    CMVideoFormatDescriptionRef fmt = (__bridge CMVideoFormatDescriptionRef)track.formatDescriptions.firstObject;
    if (!fmt) return 8;
    AVAssetReaderTrackOutput *o = [AVAssetReaderTrackOutput assetReaderTrackOutputWithTrack:track outputSettings:nil];
    o.alwaysCopiesSampleData = NO;
    [r addOutput:o];
    if (![r startReading]) return 9;
    struct Counts c = {0};
    VTDecompressionOutputCallbackRecord cb = {decoded, &c};
    VTDecompressionSessionRef session = NULL;
    const CMVideoDimensions size = CMVideoFormatDescriptionGetDimensions(fmt);
    const FourCharCode codec = CMFormatDescriptionGetMediaSubType(fmt);
    printf("Video %c%c%c%c %dx%d %.2f Hz\n", (codec>>24)&255, (codec>>16)&255, (codec>>8)&255,
           codec&255, size.width, size.height, track.nominalFrameRate);
    NSDictionary *options = @{(__bridge NSString *)kVTVideoDecoderSpecification_EnableHardwareAcceleratedVideoDecoder: @YES};
    long long decoded0 = media(@"Pi5HEVCDone"), converted0 = media(@"Pi5HEVCConverted"), failed0 = media(@"Pi5HEVCErrors");
    OSStatus rc = VTDecompressionSessionCreate(NULL, fmt, (__bridge CFDictionaryRef)options, NULL, &cb, &session);
    if (rc || !session) { printf("Video session failed %d\n", rc); return 10; }
    double t = now();
    unsigned frames = 0;
    for (unsigned samples = 0; samples < 250 && frames < 240; ++samples) @autoreleasepool {
        CMSampleBufferRef s = [o copyNextSampleBuffer];
        if (!s) break;
        if (!CMSampleBufferGetNumSamples(s) || !CMSampleBufferGetDataBuffer(s)) {
            CFRelease(s);
            continue;
        }
        VTDecodeInfoFlags flags = 0;
        rc = VTDecompressionSessionDecodeFrame(session, s, kVTDecodeFrame_EnableAsynchronousDecompression, &c, &flags);
        if (rc) printf("Failed packet at %u, %ld samples and %zu bytes\n", frames,
            (long)CMSampleBufferGetNumSamples(s), CMSampleBufferGetTotalSampleSize(s));
        CFRelease(s);
        if (rc) break;
        ++frames;
    }
    OSStatus drain = VTDecompressionSessionFinishDelayedFrames(session);
    OSStatus wait = VTDecompressionSessionWaitForAsynchronousFrames(session);
    double dt = now() - t;
    CFTypeRef actual = NULL;
    VTSessionCopyProperty(session, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder, NULL, &actual);
    printf("VideoToolbox hardware %s: %u submitted %u decoded %u dropped %u errors, %.2f fps unpaced (rc %d/%d/%d)\n",
        !actual ? "unreported" : CFEqual(actual, kCFBooleanTrue) ? "yes" : "no", frames, c.good, c.dropped, c.errors,
        dt > 0 ? c.good / dt : 0, rc, drain, wait);
    BOOL hardware = actual && CFEqual(actual, kCFBooleanTrue);
    if (actual) CFRelease(actual);
    unsigned output = c.format;
    if (output) printf("Output pixel format %c%c%c%c\n", (output>>24)&255, (output>>16)&255,
                       (output>>8)&255, output&255);
    VTDecompressionSessionInvalidate(session);
    CFRelease(session);
    printf("Pi5 HEVC kernel counters delta: done %lld converted %lld errors %lld\n",
           media(@"Pi5HEVCDone") - decoded0, media(@"Pi5HEVCConverted") - converted0, media(@"Pi5HEVCErrors") - failed0);
    return !hardware || !frames || rc || drain || wait || c.good != frames || c.errors ||
           c.dropped || r.status == AVAssetReaderStatusFailed ? 11 : 0;
}

static void drain(double seconds) {
    double until = now() + seconds;
    while (now() < until) @autoreleasepool {
        // Let AppKit update the window's occlusion state without requesting any input events.
        NSDate *deadline = [NSDate dateWithTimeIntervalSinceNow:MIN(.025, MAX(0., until-now()))];
        NSEvent *event = [NSApp nextEventMatchingMask:NSEventMaskAppKitDefined untilDate:deadline
            inMode:NSDefaultRunLoopMode dequeue:YES];
        if (event) [NSApp sendEvent:event];
    }
}

// Compare the display link's callback rate with the HVS's actual buffer changes.
// One callback per refresh does not imply a newly rendered desktop on each refresh.
@interface DisplayTicks : NSObject
@property NSUInteger ticks;
@property NSUInteger over25ms;
@property double prior, longest;
@property(copy) void (^step)(double);
- (void)tick:(CADisplayLink *)link;
@end
@implementation DisplayTicks
- (void)tick:(CADisplayLink *)link {
    (void)link;
    double t = now();
    if (_prior) {
        _longest = MAX(_longest, t - _prior);
        _over25ms += t - _prior > .025;
    }
    _prior = t;
    ++_ticks;
    if (_step) _step(t);
}
@end

static BOOL measure(NSWindow *window, const char *label, double seconds, void (^step)(double)) {
    DisplayTicks *ticks = [DisplayTicks new];
    ticks.step = step;
    CADisplayLink *link = [window displayLinkWithTarget:ticks selector:@selector(tick:)];
    [link addToRunLoop:NSRunLoop.currentRunLoop forMode:NSDefaultRunLoopMode];
    drain(1.6);
    ticks.ticks = ticks.prior = ticks.longest = 0;
    ticks.over25ms = 0;
    NSDictionary *s0 = stats(), *base = nil, *end = nil;
    const double begin = now();
    double first = 0, last = 0;
    NSUInteger load = 0, renderLoad = 0, tilerLoad = 0, updates = 0;
    while (now() - begin < seconds) @autoreleasepool {
        drain(.025);
        NSDictionary *s = stats();
        // The driver publishes snapshots every 2 fan monitor polls. Do not
        // include an arbitrary fraction of that interval before or after.
        if (!s || (!delta(end ?: s0, s, @"PectinPrimaryFlipsArmed") &&
                   !delta(end ?: s0, s, @"PectinSecondFlipsArmed"))) continue;
        last = now();
        end = s;
        if (!base) { base = s; first = last; continue; }
        load += [s[@"Device Utilization %"] unsignedIntegerValue];
        renderLoad += [s[@"Renderer Utilization %"] unsignedIntegerValue];
        tilerLoad += [s[@"Tiler Utilization %"] unsignedIntegerValue];
        ++updates;
    }
    double elapsed = now() - begin;
    [link invalidate];
    printf("%s: %.2f callbacks/s, longest gap %.1f ms, %lu gaps over 25 ms, visible %s\n", label,
        ticks.ticks / elapsed, ticks.longest * 1000, (unsigned long)ticks.over25ms,
        window.occlusionState & NSWindowOcclusionStateVisible ? "yes" : "no");
    if (!updates || last <= first || last - first < 1.) {
        puts("No usable scanout interval");
        return NO;
    }
    long long errors = delta(base,end,@"PectinPrimaryPresentationFailures") + delta(base,end,@"PectinSecondPresentationFailures");
    printf("  primary %.2f flips/s, secondary %.2f flips/s, GPU %.1f%%, %lu intervals (%.2f s)\n",
        delta(base,end,@"PectinPrimaryFlipsConfirmed")/(last-first), delta(base,end,@"PectinSecondFlipsConfirmed")/(last-first),
        (double)load/updates, (unsigned long)updates, last-first);
    printf("  renderer %.1f%%, tiler %.1f%% (overlap), %lld superseded, %lld expired\n",
        (double)renderLoad/updates, (double)tilerLoad/updates,
        delta(base,end,@"PectinPrimarySuperseded"), delta(base,end,@"PectinPrimaryExpired"));
    printf("  primary %lld armed, %lld confirmed, %lld uncertain, %lld copies. Secondary %lld armed, %lld confirmed, %lld copies. Failures %lld\n",
        delta(base,end,@"PectinPrimaryFlipsArmed"), delta(base,end,@"PectinPrimaryFlipsConfirmed"),
        delta(base,end,@"PectinPrimaryFlipsUncertain"), delta(base,end,@"PectinPrimaryCopiesStarted"),
        delta(base,end,@"PectinSecondFlipsArmed"), delta(base,end,@"PectinSecondFlipsConfirmed"),
        delta(base,end,@"PectinSecondCopiesStarted"), errors);
    return !errors && (window.occlusionState & NSWindowOcclusionStateVisible) &&
        (delta(base,end,@"PectinPrimaryFlipsConfirmed") > 0 || delta(base,end,@"PectinSecondFlipsConfirmed") > 0);
}
// Draw ordinary AppKit text in an NSScrollView. The menu blurs only this
// test's rows. Everything in both phases is generated in this process.
@interface TestRows : NSView
@end
@implementation TestRows
- (BOOL)isFlipped { return YES; }
- (BOOL)isOpaque { return YES; }
- (void)drawRect:(NSRect)dirty {
    NSArray *groups = @[@"Conifers", @"Evergreens", @"Vines", @"Wildflowers", @"Orchids", @"Wetlands"];
    NSDictionary *title = @{NSFontAttributeName: [NSFont systemFontOfSize:15 weight:NSFontWeightMedium],
                            NSForegroundColorAttributeName: NSColor.labelColor};
    NSDictionary *detail = @{NSFontAttributeName: [NSFont systemFontOfSize:13],
                             NSForegroundColorAttributeName: NSColor.secondaryLabelColor};
    [NSColor.windowBackgroundColor setFill];
    NSRectFill(dirty);
    CGFloat width = self.bounds.size.width;
    for (NSInteger row = MAX(0, floor(NSMinY(dirty)/56)); row < ceil(NSMaxY(dirty)/56); ++row) {
        CGFloat y = row*56;
        if (row & 1) {
            [NSColor.controlBackgroundColor setFill];
            NSRectFill(NSMakeRect(0,y,width,56));
        }
        [[NSColor colorWithHue:(row*29%100)/100. saturation:.61 brightness:.75 alpha:1] setFill];
        [[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(18,y+11,34,34) xRadius:8 yRadius:8] fill];
        NSString *category = groups[row % groups.count];
        [category drawAtPoint:NSMakePoint(68,y+8) withAttributes:title];
        [[NSString stringWithFormat:@"Sample %03ld", (long)row+1] drawAtPoint:NSMakePoint(68,y+29) withAttributes:detail];
        [[NSString stringWithFormat:@"Field guide    /    Section %ld    /    %@", (long)row/12+1, category]
            drawAtPoint:NSMakePoint(width*.28,y+19) withAttributes:detail];
        NSString *label = [NSString stringWithFormat:@"%ld pages", (long)row%24+8];
        [label drawAtPoint:NSMakePoint(width-108,y+19) withAttributes:detail];
    }
}
@end

static int scroll(NSScreen *screen) {
    CGFloat w = MIN(1250., screen.visibleFrame.size.width * .83);
    CGFloat h = MIN(800., screen.visibleFrame.size.height * .82);
    NSWindow *window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,w,h)
        styleMask:NSWindowStyleMaskTitled backing:NSBackingStoreBuffered defer:NO screen:screen];
    window.title = @"Pectin scrolling test — synthetic content";
    window.releasedWhenClosed = NO;
    [window center];
    NSScrollView *list = [[NSScrollView alloc] initWithFrame:window.contentView.bounds];
    list.documentView = [[TestRows alloc] initWithFrame:NSMakeRect(0,0,w,112*56)];
    [window.contentView addSubview:list];
    [window orderFrontRegardless];
    drain(.6);
    BOOL ok = YES;
    for (unsigned phase = 0; phase < 2; ++phase) {
        if (phase) {
            NSVisualEffectView *menu = [[NSVisualEffectView alloc] initWithFrame:NSMakeRect(w*.48,h*.32,w*.34,h*.51)];
            menu.material = NSVisualEffectMaterialMenu;
            menu.blendingMode = NSVisualEffectBlendingModeWithinWindow;
            menu.state = NSVisualEffectStateActive;
            menu.wantsLayer = YES;
            menu.layer.cornerRadius = 18;
            menu.layer.masksToBounds = YES;
            NSArray *items = @[@"Display options", @"All sections", @"In bloom", @"By region", @"By season", @"By color", @"By name"];
            for (NSUInteger i = 0; i < items.count; ++i) {
                NSTextField *item = [NSTextField labelWithString:items[i]];
                item.font = [NSFont systemFontOfSize:16 weight:i ? NSFontWeightRegular : NSFontWeightBold];
                [item sizeToFit];
                [item setFrameOrigin:NSMakePoint(22, menu.bounds.size.height*(1.-(i+.5)/items.count)-10)];
                [menu addSubview:item];
            }
            [window.contentView addSubview:menu];
        }
        double start = now();
        const char *label = phase ? "Scrolling under translucent menu" : "Scrolling text";
        if (!measure(window, label, 13.4, ^(double t) {
            double y = 2470. * (1.-cos((t-start)*2.*M_PI/15.));
            [list.contentView scrollToPoint:NSMakePoint(0,round(y))];
            [list reflectScrolledClipView:list.contentView];
            [window displayIfNeeded];
        })) ok = NO;
    }
    [window close];
    return ok ? 0 : 14;
}

static int desktop(BOOL scrolling) {
    if (!stats()) { puts("Desktop test requires PectinV3DAccelerator"); return 12; }
    [NSApplication.sharedApplication setActivationPolicy:NSApplicationActivationPolicyAccessory];
    [NSApp finishLaunching];
    NSScreen *screen = NSScreen.screens.firstObject ?: NSScreen.mainScreen;
    if (!screen) { puts("No screen in this login session. Run via Finder in the active graphical login."); return 13; }
    printf("Main display %.0fx%.0f points, %.1fx, max %ld Hz\n", screen.frame.size.width, screen.frame.size.height,
           screen.backingScaleFactor, (long)screen.maximumFramesPerSecond);
    NSDictionary *s0 = stats();
    drain(3.2);
    NSDictionary *s1 = stats();
    printf("Idle before test, 3.2 s: %lld primary flips, %lld secondary flips, GPU %lld%%\n",
        delta(s0,s1,@"PectinPrimaryFlipsConfirmed"), delta(s0,s1,@"PectinSecondFlipsConfirmed"),
        [s1[@"Device Utilization %"] longLongValue]);
    if (scrolling) return scroll(screen);
    const char *names[] = {"Titled, one layer", "Titled, 14 layers", "Opaque, one layer", "Small opaque, one layer"};
    BOOL ok = YES;
    for (unsigned j = 0; j < 4; ++j) @autoreleasepool {
        const double w = MIN(j == 3 ? 280. : 1080., screen.visibleFrame.size.width * .8);
        const double h = MIN(j == 3 ? 160. : 660., screen.visibleFrame.size.height * .8);
        const BOOL plain = j >= 2;
        NSWindow *window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,w,h)
            styleMask:plain ? NSWindowStyleMaskBorderless : NSWindowStyleMaskTitled
            backing:NSBackingStoreBuffered defer:NO screen:screen];
        window.releasedWhenClosed = NO;
        window.title = @"Pectin desktop test — synthetic content";
        if (plain) {
            window.opaque = YES;
            window.hasShadow = NO;
            window.backgroundColor = NSColor.darkGrayColor;
        }
        [window center];
        NSView *v = window.contentView;
        v.wantsLayer = YES;
        v.layer.backgroundColor = (plain ? NSColor.darkGrayColor : NSColor.windowBackgroundColor).CGColor;
        [window orderFrontRegardless];
        drain(.65);
        [CATransaction begin];
        [CATransaction setDisableActions:YES];
        unsigned count = j == 1 ? 14 : 1;
        for (unsigned n = 0; n < count; ++n) {
            CALayer *l = [CALayer layer];
            l.frame = CGRectMake(w*.06, h*(.04 + .043*n), w*.63, h*(count > 1 ? .37 : .89));
            l.cornerRadius = plain ? 0 : 14;
            l.backgroundColor = [NSColor colorWithHue:(.55 + n*.027) saturation:.60 brightness:.83 alpha:count > 1 ? .68 : 1].CGColor;
            [v.layer addSublayer:l];
            CABasicAnimation *motion = [CABasicAnimation animationWithKeyPath:@"transform.translation.x"];
            motion.fromValue = @0;
            motion.toValue = @(w*.24);
            motion.duration = .85 + n*.03;
            motion.autoreverses = YES;
            motion.repeatCount = 8;
            [l addAnimation:motion forKey:@"move"];
        }
        [CATransaction commit];
        [CATransaction flush];
        if (!measure(window, names[j], 6.3, nil)) ok = NO;
        [window close];
    }
    return ok ? 0 : 14;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        setbuf(stdout, NULL);
        if (argc < 2) { puts("Use --metal, --video FILE, --desktop or --scroll"); return 1; }
        double t = now();
        id<MTLDevice> d = MTLCreateSystemDefaultDevice();
        printf("Metal %s in %.1f ms. GPU %lld MHz, %lld C.\n", d ? d.name.UTF8String : "unavailable", (now()-t)*1e3,
            [stats()[@"Core Clock(MHz)"] longLongValue], [stats()[@"Temperature(C)"] longLongValue]);
        if (!d) return 1;
        if (!strcmp(argv[1],"--metal") && argc == 2) return render(d);
        if (!strcmp(argv[1],"--video") && argc == 3) return video([NSString stringWithUTF8String:argv[2]]);
        if (!strcmp(argv[1],"--desktop") && argc == 2) return desktop(NO);
        if (!strcmp(argv[1],"--scroll") && argc == 2) return desktop(YES);
        return 1;
    }
}
