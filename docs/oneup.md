# Argon ONE UP on the CM5

This branch targets Pectin with macOS build 26B131. Leave the CM5 USB-C controller in host mode. Keep an external mouse, keyboard and a known-good BOOT configuration for testing. Back up the kernel and PectinMetal executable together. After a graphics update, an older kernel may need its original signed bundle before the desktop will start.

| Component | Setup and checks |
| --- | --- |
| [Battery](oneup-battery.md) | Enable I²C1. Verify the internal battery in `pmset` before retiring a helper. |
| [Camera and sound](oneup-media.md) | Use **PC Camera** for the webcam and stereo microphone. **USB Audio Device** drives speakers and wired headphones. |
| [Second display](displays.md#argon-one-up-and-an-external-screen) | Check the panel alongside a monitor or HDMI capture device. The ONE UP workaround can hide HDR controls. |
| [Sleep and wake](oneup-sleep.md) | Compare the system session, USB services and video decoder before and after a wake. |
| [Storage](oneup-storage.md) | Check the PCIe link, NVMe queue size and reset count. The smaller queue is an optional kernel build setting. |
| [Graphics and video](oneup-performance.md) | Measure desktop presentation, GPU rendering and HEVC throughput separately. |

## Keyboard and trackpad

The [hardware-tested revision](https://github.com/paintenzero/pectin-argon-one-up/tree/oneup-v3-tested) is based on [Pectin 2cbd981](https://github.com/Cosmo/pectin/commit/2cbd981df0d40994d20ed23d143f49f13d9c9dc1). A 16 GB CM5 in an Argon ONE UP booted from its internal NVMe SSD. The keyboard fix restored typing. With the native adapter, macOS registered a built-in `AppleMultitouchDevice` for the ONE UP and recognized the 124 × 79 mm sensor. The owner confirmed movement, tapping, physical click and drag, two-finger scrolling, pinch zoom and Mission Control. The fork’s main branch also contains subsequent upstream work.

1. Build from this fork. For an existing installation, use the [runtime build and update guide](runtime.md#updating-an-existing-installation) with the matching graphics bundle. The [installer](../tools/prepare/README.md) can erase an entire drive. There is no need to erase an existing installation to update the driver.
2. Keep `dtoverlay=dwc2,dr_mode=host` in the `[cm5]` section of `BOOT/config.txt`. The built-in input devices need this controller. Save your old config and kernel before selecting a new one. Unmount BOOT before restarting.
3. Open **System Settings → Trackpad → Point & Click** and turn on **Tap to click**. Use **Scroll & Zoom** and **More Gestures** for pinch and desktop gestures. No input helper is required.

The Apple profile advertises Force Touch. This pad only reports a mechanical switch. Pressure-sensitive clicks and haptic feedback are unavailable even if those controls appear. Earlier Pectin builds on this laptop encountered a sleep hang and restart timeouts. Save work before testing sleep or shutdown.

### Optional immediate-release tap drag (experimental)

Build the ONE UP kernel with `PECTIN_ONEUP_IMMEDIATE_DRAG=1`. Keep **Tap to click** on but turn **Use trackpad for dragging** off under Accessibility → Pointer Control → Trackpad Options. Otherwise two recognizers compete. The driver option applies to the built-in pad for all users, including when Tap to click is off. To undo, select the previous kernel and restore the macOS dragging preference.

On 26B131, native tap dragging held the button for about half a second after lift, allowing another stroke to continue the drag. The [replacement](../drivers/usb/host/oneup_drag.hpp) treats a short single tap (24–180 ms, within about 1 mm) and a nearby second contact within 220 ms as a candidate. The first tap is held for up to 220 ms awaiting the next contact. A stationary second tap releases both taps to the native classifier on lift. Moving more than about 1 mm or holding the second contact longer than 180 ms discards the first tap and asserts the switch until lift. This avoids counting the drag press as a double-click. Small initial motions are buffered, which may affect fine pointing. There is no repositioning grace period. A physical click takes precedence. Ordinary taps still reach macOS, so check for unintended first-click selection or double-click actions as well as dragging. Verify with a window title bar and a Finder item, immediately moving again after lift. Also check double-tap, physical drag, two-finger scroll and pinch.

## How input reaches macOS

The built-in keyboard and trackpad use a hub on the CM5 DWC2 controller. Small interrupt endpoints need buffers addressable below 4 GiB even when HID drivers load late on a 16 GB CM5. [InterruptMemory](../drivers/usb/host/interrupt_memory.hpp) reserves sixteen independent slots in one 4 KiB DMA page. Larger transfers and an exhausted pool use the existing allocator.

[The USB host](../drivers/usb/host/usb_host.cpp) checks low speed, vendor and product `6080:8061`, hub port 6, interrupt IN endpoint `0x82` and an 8-byte packet. Only report 9 enters the contact decoder. The actual USB device keeps its original identity and descriptors. Keyboard events, media keys, the other internal device and unrelated USB ports stay on their normal paths.

- [Decoder and tracker](../drivers/usb/host/oneup_contacts.hpp) combine hybrid Precision Touchpad packets by scan time. The first carries the count. Contact IDs persist across reordered packets. Lift, contact replacement, palm rejection and coordinate bounds are handled before packing the embedded report. The physical limits from the descriptor are 124 × 79 mm and 1708 × 1088 logical units.
- [Queue](../drivers/usb/host/oneup_queue.hpp) copies a maximum of 32 small reports. The USB gate never waits for delivery to IOHIDDevice. Pause, close, abort, overflow and lost scans release the current contact state. The worker sleeps without polling while idle. It keeps no input history on disk.
- [IOHIDDevice adapter](../drivers/usb/host/oneup_native.cpp) publishes a distinct ONE UP Trackpad. [Its feature responses](../drivers/usb/host/oneup_features.hpp) implement sensor discovery for the native parser. Contact reports carry the real mechanical switch. Pressure and ellipse values are compatibility values for contact classification. The pad has no measured force or haptic actuator.
- [Relative input](../drivers/usb/host/oneup_pad.hpp) keeps the pointer available before contact protocol negotiation or after a reported HID delivery failure. During native operation the original digitizer packet passes through unchanged. The adapter sends one native scan, without adding mouse deltas, scroll events or synthesized taps.

## Why a virtual endpoint

The physical controller advertises both a mouse and a standard digitizer. On this unit selecting mouse mode left it sending digitizer reports. A relative pointer loses the trajectories macOS needs to implement gestures. The 26B131 AppleTopCaseDriverV2 plug-in has an embedded trackpad personality named `Mac SPI MT - TopCase - 641`. It matches IOHIDInterface, primary usage page 1 usage 2 and numeric identifiers 05ac:0281. Those numbers belong only to the compatible virtual HID interface. They select Apple's parser. The product and manufacturer strings identify the ONE UP. The virtual endpoint does not change board identity or any physical device identifier.

The goal is to let macOS interpret the contact stream and store user preferences in System Settings. There is no separate gesture daemon, Input Monitoring grant, Accessibility grant or third-party kernel extension. Successful publication alone does not demonstrate that a gesture works.

## Verification

After touching the pad, run the [read-only status check](../tools/oneup/check_trackpad.sh) on the CM5 as the signed-in user. Run it from the repository root on the main branch. The script reads registry properties and the tap preference. It does not open an input stream or change any settings.

```sh
tools/oneup/check_trackpad.sh
```

Exit status 0 confirms the native service and first successful input delivery. Status 2 means no report yet. Touch the built-in pad and retry. Status 1 indicates that a required check failed. If the adapter is missing, verify the selected kernel and CM5 USB host mode. Confirm gestures on the laptop as well.

On a development Mac, run the contact tests without building or booting a kernel.

```sh
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g \
  -fsanitize=address,undefined -Idrivers/usb/host tests/drivers/usb_oneup_test.cpp \
  -o "$TMPDIR/oneup-trackpad-test" &&
"$TMPDIR/oneup-trackpad-test"
```

Run the USB device and host suite in [run_usb_device_tests.sh](../tests/drivers/run_usb_device_tests.sh) with the kernel objects directory and the Raspberry Pi 5 firmware tree file. Its [trackpad tests](../tests/drivers/usb_oneup_test.cpp) include arbitrary contact sequences, report limits, release ordering, timer wrap, five simultaneous contacts, pressure transitions, queue overflow and the feature directory. The kernel builder checks IOHIDDevice method positions against the selected kernel collection.

On the CM5 inspect `ioreg -r -c PectinOneUpTrackpad -w0`. Look for an IOHIDInterface with AppleMultitouchTrackpadHIDEventDriver and a multitouch device. Check `OneUpReportDelivered` on the virtual device after touching the pad. This flag means IOHIDDevice accepted a report. Confirm pointer movement, mechanical click and drag, scroll, Tap to click, zoom and a desktop gesture directly on the laptop.

## Protocol references

The method of exposing an embedded HID adapter, the wire layout and the required device information fields are based on the [VoodooInput simulator protocol](https://github.com/acidanthera/VoodooInput/tree/d897813718c2ef9ad143b6a86240fe52dcb1693e/VoodooInput/VoodooInputSimulator), especially the field tables in `VoodooInputSimulatorDevice.hpp` and report definitions in `VoodooInputSimulatorDevice.cpp`. Copyright © 2018 Alexandre Daoud and Kishor Prins and subsequent VoodooInput contributors, [GPL v2](https://github.com/acidanthera/VoodooInput/blob/d897813718c2ef9ad143b6a86240fe52dcb1693e/LICENSE.txt). The [Linux HID driver](https://github.com/torvalds/linux/blob/master/drivers/hid/hid-magicmouse.c) describes extended reports. Apple's [IOHIDDevice source](https://github.com/apple-oss-distributions/IOHIDFamily/blob/main/IOHIDFamily/IOHIDDevice.cpp) documents registration and input routing. Pectin implements the AMIRA assembly, queue, tracking, feature directory and kernel integration independently. No upstream module is linked or installed.
