# ONE UP graphics and video tests

Use these tests to compare two Pectin builds with the same resolution, refresh rate and display arrangement. Boot each kernel with its matching [signed Metal plug-in](runtime.md#updating-an-existing-installation). Leave the display awake, wait for login activity to settle and keep the test window visible. Run in a normal login session without administrator privileges.

## Window composition

When the input maps a whole texel to each output pixel, the compositor can fetch that texel directly. The renderer checks projected positions after the viewport transform. It leaves the original vertices, scissor, colour and blend state in place.

Clipping a layer can move the sampling point away from a texel centre. The renderer keeps the requested filter for ambiguous cases. A whole, upright BGRA window can retain single-sample reads when translated partly offscreen if all four vertices satisfy the exact integer mapping tests. The source must be at most 1536 × 1536, the output at most 2048 × 2048, and each vertex must stay within 1536 pixels of the target centre on both axes. Test wide viewports separately. The 3200- and 4096-pixel cases exposed incorrect interpolation on the older path.

For 2:1 420v and x420 presentation the GPU can interpolate both chroma channels with packed integers before the colour matrix. This preserves the existing Metal reference. It is separate from the optional hardware decoder output scaling described below.

The [renderer test](../tests/graphics/test_mfws.c) checks both sides of the coordinate boundary and the zero-edge rounding case. On the laptop, include stacked translucent windows, off-centre text and a second display in the visual checks. Compare rendered bytes before comparing GPU times.

### Integral BGRA window copies

For an existing pixel-aligned BGRA copy the renderer can send the last readable byte offset, pitch and translation bias as three fragment uniforms. Each draw supplies its own values. The fragment program uses pixel coordinates, so it can omit interpolation of attributes it does not read. The bounds in `mfws_plan_bgra_copy` limit the row and pitch for the multiply. The final byte offset still uses 32-bit arithmetic and the original upper bound.

Rebuild both architecture libraries and all graphics test objects together when changing the internal `mf_draw` layout. Check integer positions, negative offsets, row padding, partially clipped windows, premultiplied and opaque pixels, and repeated draws with different pitches. A fractional translation must retain the filtered route. Compare private target bytes before timing the paths. In a multiple-display test, a pair of finished image buffers measures rendering work. Use per-display presentation counters to measure how often either screen actually updates.

### Scanout tile size

The compositor can use 64 × 32 single-buffer tiles for selected full-screen filtered draws to a 1920 × 1200 or 1920 × 1080 BGRA8 target. It makes the decision only after accepting a full second store. A single-store job, a partial copy, a merged pass, multisampling or an unmatched binning configuration keeps the original tile geometry. The preferred cases are large scaled or translucent BGRA windows and 2:1 4K Main 10 video with at most one control overlay.

The binning command and the later render list use the same dimensions. The driver checks the original command, job ownership, pitches, target lengths and storage for the additional tile rows before modifying the job. Allocation failure keeps the original pair of scratch buffers. To evaluate the change, compare private-buffer workloads in both execution orders with identical clips, compare both output copies and verify all guards. Measure real presentation separately with the foreground tests below.

## Desktop, rendering and hardware decoding

On the build Mac, run the following command at the repository root. It creates a new signed test app in `build/tests` and prints the ZIP path and SHA-256 digest.

```sh
bash tests/pi/build-oneup-performance.sh
```

Copy `PectinFrames.zip` to an empty folder on the Pi. Compare its digest with the build output before opening it.

```sh
shasum -a 256 PectinFrames.zip
ditto -x -k PectinFrames.zip .
codesign --verify --strict PectinFrames.app
testapp="$PWD/PectinFrames.app"
"$testapp/Contents/MacOS/PectinFrames" --metal
open -n -W --stdout "$PWD/desktop.log" --stderr "$PWD/desktop.err" "$testapp" --args --desktop
cat desktop.log
open -n -W --stdout "$PWD/scroll.log" --stderr "$PWD/scroll.err" "$testapp" --args --scroll
cat scroll.log
```

- `--metal` compiles a shader, renders into two sizes of offscreen target, waits for completion and checks a pixel from the last frame. Times exclude the first draw. A rendering time below 16.7 ms meets only the rendering part of a 60 Hz frame budget.
- `--desktop` animates one or fourteen layers in a titled window, then one layer in two sizes of borderless opaque window. `--scroll` moves synthetic text in a scroll view for two 15-second intervals, first alone and then underneath a translucent menu. The menu samples only this app's own content.
- Read `confirmed` flips per second for each display. They count buffer changes confirmed by the display controller. A display-link callback can arrive even if no new picture reached the screen. A static secondary desktop can remain at zero. Device utilization includes other apps. Renderer and tiler percentages overlap.
- Discard runs with `visible no`, no usable interval or an error. Re-run each case at least twice and check the worst callback gap and failure counts alongside the average. A case that reaches 60 Hz can still stutter.

For HEVC, supply a local silent test clip to the same executable.

```sh
"$testapp/Contents/MacOS/PectinFrames" --video "$PWD/test.mp4"
```

The test requests VideoToolbox hardware decoding, processes up to 240 compressed video samples and waits for delayed frames. Check for `hardware yes`, equal submitted and decoded counts, zero errors and drops, and an increase in the Pi's HEVC counters. A decode rate above the source rate leaves time for presentation. It does not measure player or display performance. Pectin's HEVC decoder runs in native Arm clients that load the Metal driver. Other codecs and Intel apps need separate checks.

If FFmpeg with libx265 is already available on the build Mac, this produces a two-second 1080p60 sample. For Main 10, change both instances of `yuv420p` to `yuv420p10le`, change the size to `3840x2160` and choose another output filename.

```sh
ffmpeg -nostdin -f lavfi -i 'testsrc2=size=1920x1080:rate=60:duration=2,format=pix_fmts=yuv420p' \
  -an -pix_fmt yuv420p -c:v libx265 -preset ultrafast -crf 28 \
  -x265-params 'pools=3:frame-threads=2:keyint=60:bframes=2' -tag:v hvc1 -n test.mp4
```

## Comparing compositor revisions

On the build Mac, start from an Arm graphics build with commit `2cbd981df0d40994d20ed23d143f49f13d9c9dc1` available in local Git history. Build a single executable that runs both the published renderer at that commit and the current source against the same Mesa libraries.

```sh
make test-graphics
bash tests/pi/build-oneup-comparison.sh
```

For a three-way comparison, pass an intermediate Git revision or a directory containing its `graphics/v3d`, `graphics/compositor` and `drivers/gpu/jobs.h` as the script's only argument. That revision must support the current source and destination pair API. The script checks shared data layouts, verifies the executable's signature, tests command encoding offline and prints the binary's path and SHA-256 digest.

Copy the printed `compare-oneup` executable to the Pi. Check the digest against the build Mac's output before running it. The tests render synthetic pixels in private GPU buffers without replacing the installed driver or reading the desktop.

```sh
shasum -a 256 compare-oneup
codesign --verify --strict compare-oneup
./compare-oneup --hw --layers
./compare-oneup --hw --precision
./compare-oneup --hw --stack
./compare-oneup --hw --viewport
```

- `--layers` draws six 1920 × 1200 scenes, including opaque windows, blended masks and both reused and fresh scanout buffers. Each scene uses three warm-up rounds and twelve timed rounds of three frames each. Two renderers alternate order. Three renderers run all six orders twice. The median and 90th percentile are batch times divided by three, excluding the comparison readback. Throughput gain measures how many more frames fit in a fixed time. Time saved measures how much shorter each frame takes.
- `--precision` checks individual texture draws across 21 dimensions with premultiplied colours, tint, transparency and gradients. It covers both power-of-two and irregular sizes.
- `--stack` repeats translucent draws up to 48 times on the same destination. It detects rounding differences that grow as layers accumulate.
- `--viewport` compares a projected triangle list, a partly offscreen window, a quarter-pixel shift and three translated images spanning 3200 or 4096 pixels. It checks every output word, including row padding, against the published renderer.

Require zero bad copies and zero changed pixels for the current renderer relative to the published one. Differences in the optional intermediate renderer appear separately. These timings measure isolated renderer throughput on the running kernel. Use the visible desktop test for actual display updates.

## Isolated driver comparisons

After building the Arm graphics libraries on the Mac, run the following commands. The second command also builds a standalone `mfws` executable with the compositor under test.

```sh
make test-graphics
bash tests/pi/build-oneup-performance.sh --driver-tests
```

Copy the printed `mfws` binary to the Pi, verify its digest and run each test. These commands exercise V3D with private synthetic buffers. They leave the installed driver and display configuration alone.

```sh
shasum -a 256 mfws
codesign --verify --strict mfws
./mfws --hw --scanout
./mfws --hw --image
./mfws --hw --half
```

- `--scanout` draws a changing rectangle and copies a complete 1920 × 1200 frame into alternating buffers with padded rows. It compares a shader pass, a separate tile-copy job and a second store from the drawing job. Source, copy and padding must all match.
- `--image` compares the original bilinear filter to the single-texel path when every pixel centre lands on a texel centre. It also checks a reflection, fractional positioning and zoom against a CPU implementation. Aligned images must match exactly. Filtered cases tolerate one code value per channel for floating-point rounding.
- `--half` compares two shaders for two-plane 4:2:0 video. It checks every output pixel and the row padding at three sizes up to 3840 × 2160. The specialized shader reads both horizontal luma samples from one word when an integral full-image draw halves both dimensions. Cropping, odd sizes, rotation and fractional movement use the general shader.

These serial timings isolate GPU work. Use the desktop and scrolling tests to assess visible changes after deployment.

On the primary screen, compatible SDR video can use the display controller directly when the movie replaces the whole desktop. A 3840 × 2160 source needs at least 1920 × 1080 output pixels in this mode. The built-in 1920 × 1200 panel can fit it with black bars above and below. An overlay, smaller window, HDR output or playback on the secondary screen can require GPU composition. Desktop flip rates alone cannot measure direct video playback.

## Playback and presentation

When the HEVC engine is available, the hardware decoder advertises Main and Main 10 through level 5.1 for `hvc1` and `hev1`. The two profile identifiers and level 153 let AVFoundation decide whether it can open 2160p60 media before creating a decoder. Check eligibility, actual decoder use, delivered frames, display submissions and observed frames separately. Passing the first check says nothing about frame pacing.

Pectin tracks each direct video submission across display list changes. A cursor update can show the same frame through a different list. Hardware observation counts that frame once even when the next submission arrives before the application polls its ticket.

An app can request 1920 × 1080 x420 surfaces through VideoToolbox's reduced-resolution property before decoding a compatible 3840 × 2160 HEVC Main 10 stream. Full resolution is the default. Selector 39 requires the kernel feature flag and an explicit request. Only progressive, uncropped, video-range 4:2:0 with left-sited chroma is supported. The provider checks the active sequence parameters on each frame. If the property fails, start a full-resolution session.

Verify the negotiated size and the resulting IOSurface. Compare the smaller output with an independently decoded full-size reference, including all tile seams, edges, row padding and the first and last pixels. Average each 2 × 2 block of luma samples. For chroma, the output centre lies one quarter of a sample across and one half of a sample down. Weight the four source chroma samples in row order by 3, 1, 3 and 1 and divide by 8. This keeps the original horizontal chroma position. Include the low-order bits when testing internal precision.

### Optional Cinema scaling

The arm64 HEVC provider offers an additional Boolean session property, `local.oneup.cinema.CPUScale.v1`, for the local Cinema player. It is an opt-in after reduced-resolution decode has been selected and before the first sample. The app must check support and read back the choice. Other apps keep the normal PiSP path. Open a new session when changing paths.

Both modes decode HEVC on the CM5. The CPU option uses one conversion worker to scale a completed Main 10 frame with NEON and write a 1920 × 1080 x420 pixel buffer. It keeps the decoder slot until synchronization, conversion and publication complete. It validates the active stream, input mapping, pixel layout, plane pitch and destination bounds. The filter accounts for left-sited chroma. Unexpected layouts or failed synchronization must produce an error instead of an unverified picture.

Run `make test-hevc` on an arm64 Mac for the filter and session checks. On the laptop, compare elapsed time, process CPU time, frame intervals, source and destination counts and sustained playback. Use the same clip and display state. A decoded frame rate measured without presentation is an upper bound for that workload, and CPU time alone does not establish battery life.

## Command completion

The command stream tracks the earliest position a sleeping waiter needs. The worker broadcasts completion when it reaches that position. The wait loop rechecks progress under the same mutex and republishes any later positions after a wake. The host test includes several waiters, duplicate thresholds and a request that ends within an operation.
