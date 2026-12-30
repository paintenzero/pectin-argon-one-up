# Argon ONE UP input on the CM5

This experimental driver targets Pectin with macOS build 26B131. Leave the CM5 USB-C controller in host mode. Keep an external mouse, keyboard and a known-good BOOT configuration for testing. A separate boot image lets you remove this change by restoring the previous kernel selection.

## How input reaches macOS

The built-in keyboard and trackpad use a hub on the CM5 DWC2 controller. Small interrupt endpoints need buffers addressable below 4 GiB even when HID drivers load late on a 16 GB CM5. [InterruptMemory](../drivers/usb/host/interrupt_memory.hpp) reserves sixteen independent slots in one 4 KiB DMA page. Larger transfers and an exhausted pool use the existing allocator.

[The USB host](../drivers/usb/host/usb_host.cpp) checks low speed, vendor and product 6080:8061, hub port 6, interrupt IN endpoint 82 and an 8-byte packet. Only report 9 enters the contact decoder. The actual USB device keeps its original identity and descriptors. Keyboard events, media keys, the other internal device and unrelated USB ports stay on their normal paths.

- [Decoder and tracker](../drivers/usb/host/oneup_contacts.hpp) combine hybrid Precision Touchpad packets by scan time. The first carries the count. Contact IDs persist across reordered packets. Lift, contact replacement, palm rejection and coordinate bounds are handled before packing the embedded report. The physical limits from the descriptor are 124 × 79 mm and 1708 × 1088 logical units.
- [Queue](../drivers/usb/host/oneup_queue.hpp) copies a maximum of 32 small reports. The USB gate never waits for delivery to IOHIDDevice. Pause, close, abort, overflow and lost scans release the current contact state. The worker sleeps without polling while idle. It keeps no input history on disk.
- [IOHIDDevice adapter](../drivers/usb/host/oneup_native.cpp) publishes a distinct ONE UP Trackpad. [Its feature responses](../drivers/usb/host/oneup_features.hpp) implement sensor discovery for the native parser. Contact reports carry the real mechanical switch. Pressure and ellipse values are compatibility values for contact classification. The pad has no measured force or haptic actuator.
- [Relative input](../drivers/usb/host/oneup_pad.hpp) keeps the pointer available before contact protocol negotiation or after a reported HID delivery failure. During native operation the original digitizer packet passes through unchanged. The adapter sends one native scan, without adding mouse deltas, scroll events or synthesized taps.

## Why a virtual endpoint

The physical controller advertises both a mouse and a standard digitizer. On this unit selecting mouse mode left it sending digitizer reports. A relative pointer loses the trajectories macOS needs to implement gestures. The 26B131 AppleTopCaseDriverV2 plug-in has an embedded trackpad personality named `Mac SPI MT - TopCase - 641`. It matches IOHIDInterface, primary usage page 1 usage 2 and numeric identifiers 05ac:0281. Those numbers belong only to the compatible virtual HID interface. They select Apple's parser. The product and manufacturer strings identify the ONE UP. The virtual endpoint does not change board identity or any physical device identifier.

The goal is to let macOS interpret the contact stream and store user preferences in System Settings. There is no separate gesture daemon, Input Monitoring grant, Accessibility grant or third-party kernel extension. Successful publication alone does not demonstrate that a gesture works.

## Verification

Run the USB device and host suite in [run_usb_device_tests.sh](../tests/drivers/run_usb_device_tests.sh) with the kernel objects directory and the Raspberry Pi 5 firmware tree file. Its [trackpad tests](../tests/drivers/usb_oneup_test.cpp) include arbitrary contact sequences, report limits, release ordering, timer wrap, five simultaneous contacts, pressure transitions, queue overflow and the feature directory. The kernel builder checks IOHIDDevice method positions against the selected kernel collection.

On the CM5 inspect `ioreg -r -c PectinOneUpTrackpad -w0`. Look for an IOHIDInterface with AppleMultitouchTrackpadHIDEventDriver and a multitouch device. Check `OneUpReportDelivered` on the virtual device after touching the pad. This flag means IOHIDDevice accepted a report. Confirm pointer movement, mechanical click and drag, scroll, Tap to click, zoom and a desktop gesture directly on the laptop.

## Protocol references

The method of exposing an embedded HID adapter, the wire layout and the required device information fields are based on the [VoodooInput simulator protocol](https://github.com/acidanthera/VoodooInput/tree/d897813718c2ef9ad143b6a86240fe52dcb1693e/VoodooInput/VoodooInputSimulator), especially the field tables in `VoodooInputSimulatorDevice.hpp` and report definitions in `VoodooInputSimulatorDevice.cpp`. Copyright © 2018 Alexandre Daoud and Kishor Prins and subsequent VoodooInput contributors, [GPL v2](https://github.com/acidanthera/VoodooInput/blob/d897813718c2ef9ad143b6a86240fe52dcb1693e/LICENSE.txt). The [Linux HID driver](https://github.com/torvalds/linux/blob/master/drivers/hid/hid-magicmouse.c) describes extended reports. Apple's [IOHIDDevice source](https://github.com/apple-oss-distributions/IOHIDFamily/blob/main/IOHIDFamily/IOHIDDevice.cpp) documents registration and input routing. Pectin implements the AMIRA assembly, queue, tracking, feature directory and kernel integration independently. No upstream module is linked or installed.
