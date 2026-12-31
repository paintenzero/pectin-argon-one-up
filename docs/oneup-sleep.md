# ONE UP sleep and wake

The CM5 DWC2 host connects the internal USB hub. JetKVM and external keyboards use an RP1 xHCI controller. Both paths must work across sleep. Pectin's [EL2 shim](../kernel/shim/el2.c) parks the secondary cores. The boot core waits for events and periodically checks for a wake interrupt. The board and RAM stay powered. A sleeping display by itself does not establish that the system slept.

## Changes

- The CM5 host advertises `kUSBSleepSupported`. This lets macOS suspend the downstream ports with their devices still configured. Tearing down the hub at every suspend had caused repeated wakeups, re-enumeration and a stuck device address lock.
- The [DWC2 host](../drivers/usb/host/dwc2_host.hpp) keeps suspend and resume signalling separate and waits for idle channels before reuse. The [IOKit bridge](../drivers/usb/host/usb_host.cpp) handles power-on as well as resume, drains pending interrupts on its timer and keeps control transfers moving while the system transitions.
- A long USB suspend can leave queued camera or audio transfers older than the resumed frame counter's origin. The driver reports those packets as late and schedules the next requests normally.
- If a DWC2 channel takes longer than 3 ms to halt, the driver completes interrupted media slots without copying unfinished data. It retains the transfer buffer until the hardware reports a halt or the controller finishes a reset. Its short polling period can expire without releasing the buffer. A device that never confirms a stop can need a controller reset or a restart.
- DWC2 and [RP1 USB](../drivers/usb/apple_usb.cpp) preserve each other's pending early wake. Only the wake or aborted-sleep path clears the shared indication.
- The [PiSP image processor](../drivers/video/isp.cpp) converts HEVC frames. A missed completion interrupt can be retired only for one latched, finished batch with matching started and completed counters and successful acknowledgement. If a batch remains active at the 500 ms deadline, the driver checks the start indication, the exact counter change, the control state and the tile count. Only the single expected job can wait once more, up to 1 second from the original start. Its mappings stay in place. The job is never resubmitted.
- For a delayed job, retirement also requires the expected tile count, an acknowledged end of batch and an idle processor. Uncertain completion stops hardware decoding. The driver keeps the affected destination mapped, wired, retained and marked in use. Queued work stops before submitting a fresh destination. Check `Pi5ISPRecovery`, `Pi5ISPFailure`, `Pi5ISPProgress` and `Pi5HEVCDead` together. The progress field reports the last extended wait, even if a different event was reported later.

## Verify a real sleep

Save work, connect external input for recovery, and note the boot UUID, WindowServer PID and USB service identifiers. Record a short playback test using [the performance tools](oneup-performance.md). End any temporary idle-sleep assertion first. Choose Sleep from the Apple menu, wait at least a minute, then press a key.

```sh
sysctl -n kern.bootsessionuuid
sysctl kern.sleeptime kern.waketime
pgrep -x WindowServer
pmset -g log | grep -E 'Entering Sleep state|Wake from|DarkWake from' | tail -10
pmset -g batt
ioreg -p IOUSB -w0
ioreg -r -c PectinUSBHostController -w0 -l -d1
ioreg -r -n IOResources -w0 -l -d1 | grep -E 'XHCI[01](Early|Wake)Count'
ioreg -r -c IOPlatformExpert -w0 -l -d1 | grep -E 'Pi5(HEVC|ISP)'
```

Look for one sustained sleep and a wake at the time of input. The UUID, WindowServer and IDs of the USB hub, camera, codec and HID devices should persist. The suspend and resume counts should increase without a new series of device opens. Check the keyboard and gestures, compare battery data, and rerun the video and media tests. A successful hardware decode increases both `Pi5HEVCDone` and `Pi5HEVCConverted`. A `Pi5HEVCDead` property means the decoder stopped until restart. System sleep and display sleep timers do not need to be disabled.

Compare the new `kern.sleeptime` and `kern.waketime` with the test interval. On 26B131, `pmset` can report `Wake from Invalid` when `IOPMSystemSleepType` is absent, even after a sustained sleep. For a wake from an external key, look for a corresponding `XHCI0WakeCount` or `XHCI1WakeCount` increase. A new `EarlyCount` on that controller indicates activity during the transition. These counters identify only the controller.

The host tests exercise controller state, pending interrupts, completion order and timeouts. Physical lid-switch behavior, standby current and wake sources need separate tests on the laptop. The [battery worker](oneup-battery.md) cannot update macOS while the cores are parked. There is no verified low-battery wake source, and scheduled starts work only after shutdown. For long periods away from power, save your work and shut down.
