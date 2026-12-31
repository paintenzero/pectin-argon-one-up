# Camera and sound on the Argon ONE UP

The [ONE UP hardware guide](https://wiki.argon40.com/Product_Guides/ONE_UP/OneUP_resource) describes its internal USB hub. Leave the CM5 DWC2 controller in host mode. On the tested 16 GB CM5 with macOS build 26B131, the hub presented these devices.

| Hardware | macOS device | USB identity | Function |
| --- | --- | --- | --- |
| Display assembly | PC Camera | `11cc:2812` on port 4 | USB video and the built-in stereo microphone |
| Audio codec | USB Audio Device | `0d8c:0014` on port 1 | Speakers, 3.5 mm output and a separate mono input |

## Check the laptop

1. Open the camera's physical privacy shutter. In System Information, check that **PC Camera** appears under Camera. The USB listing should show the camera at 480 Mb/s.
2. In **System Settings → Sound → Input**, select **PC Camera**. Speak normally and watch the input level. A conferencing app may also have an input selector.
3. In QuickTime Player, choose **File → New Movie Recording** and select **PC Camera** for the camera and microphone. Grant access locally if desired. Check the preview and meter, then close the window. There is no need to record.
4. Under **Sound → Output** choose **USB Audio Device**. Start at low volume. Plug in headphones and check both channels, speaker muting and volume control. Unplug them and check the speakers. The analog switch is downstream of the codec. On this board CoreAudio exposes one output and provides no jack status.

## High-speed startup

In early tests, camera enumeration repeatedly failed at high speed. At 12 Mb/s the camera stayed attached, but macOS rejected its full-speed video descriptors and the device omitted its microphone interfaces. Keeping the hub at high speed preserves the camera's normal USB configuration.

On the CM5 and CM5 Lite, the [host bridge](../drivers/usb/host/usb_host.cpp) checks for the WCH hub's exact device descriptor (`1a86:809e`, class 9). Before the hub's first nonzero configuration, the [DWC2 host](../drivers/usb/host/dwc2_host.hpp) requires a single idle high-speed default control pipe and an assigned address. It suspends that link for 100 ms, drives resume for 20 ms and allows 10 ms for recovery. The hub retains power and its USB address throughout. The controller property `OneUpHubStartupResume` reports the result.

For high-speed control data reads, an endpoint can reply NAK while preparing data. The driver masks further NAK interrupts and requests a channel halt. It accounts for any packets that finished in the meantime, then retries on a new microframe if needed. The startup and transfer changes together made the camera and microphone available to AVFoundation after boot. The tested camera advertised ten video formats up to 1920 × 1080. Format discovery alone cannot establish frame delivery or audio quality.

## Streaming buffers

The DWC2 controller can address only the bottom 4 GiB. Streaming endpoints often open late, when contiguous memory there can be scarce. [IsochronousMemory](../drivers/usb/host/interrupt_memory.hpp) reserves 160 KiB at startup on CM5 and CM5 Lite boards with more than 4 GiB. Four 4 KiB slots handle small endpoints. The 144 KiB input slot can hold 48 microframes of up to three 1,024-byte packets each. A pipe keeps its slot until close. If a slot is unsuitable or unavailable, the ordinary per-pipe allocator remains available.

`IsochronousBufferBytes` on `PectinUSBHostController` reports 163840 after a successful reservation. The [USB simulator](../tests/drivers/usb_host_test.cpp) tests control retries, resume timing, slot ownership, alternate settings and simultaneous HID, audio and video traffic. Confirm the preview, microphone and analog output on the laptop after a fresh boot and again after waking.

## Check USB delivery

The host publishes `IsoInCounts` and `IsoOutCounts` when an isochronous pipe stops or closes. Each snapshot contains five little-endian 64-bit totals since boot for that direction. They count completed transactions, successful bytes, missed deadlines, other failures including short writes, and cancellations. A valid short input packet is a success. The counters contain no media samples. A shared stream can stay open after the test application exits, delaying the snapshot.

```sh
ioreg -r -c PectinUSBHostController -w0 -l -d1 | grep -E 'Iso(In|Out)Counts|Isochronous'
```

Compare deltas with other streams idle. A 48 kHz stereo 16-bit stream carries 192,000 bytes per second. Allow for startup and shutdown buffering. A steady clock and complete USB writes still require a physical listening check for the analog switch and transducers.
