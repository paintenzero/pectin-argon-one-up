# Argon ONE UP battery on the CM5

The [battery driver](../drivers/power/oneup_battery.cpp) publishes the ONE UP pack through Apple's `IOPMPowerSource`. The usual macOS battery menu and `pmset` read from the system power service. Keep any existing battery indicator until the system reports a working internal battery.

## Requirements

- Use the CM5 or CM5 Lite in the ONE UP with the [built-in AMIRA touchpad](oneup.md) attached to the USB host controller. The battery worker starts once the input device and the boot power supply have been discovered, in either order. The bootloader may omit its adapter rating.
- Enable `dtparam=i2c_arm=on` for the CM5 in `BOOT/config.txt`. This uses SDA on GPIO 2 and SCL on GPIO 3. Pectin accepts the existing I²C1 controller at 100 or 400 kHz. Keep `dtoverlay=dwc2,dr_mode=host` for the internal hub. A change to these firmware settings requires a restart.
- The CW2217 at address `0x64` must already have a battery profile and report a ready state. This driver sends only register indices followed by repeated-start reads. The pack controller retains control of charging and safety. The driver never changes the profile, resets the gauge or sets a shutdown threshold.

## Check the system reading

After startup, run these commands on the ONE UP. They require no administrator privileges.

```sh
ioreg -r -c IOPMPowerSource -d1 -w0 -l
pmset -g batt
```

Look for one source with `BatteryInstalled = Yes`, a positive `MaxCapacity` and an internal battery in `pmset`. Compare the displayed percentage with `100 × CurrentCapacity / MaxCapacity`. macOS may round and smooth it. With adequate charge, unplug and reconnect the charger. After each change, allow the current to settle and wait at least three seconds. Compare the direction of `Amperage`, the `ExternalConnected` flag and the source in `pmset`. `FullPathUpdated` is the Unix time of the last valid sample.

If the battery stays absent, check for `PectinRP1I2C` and `PectinOneUpTrackpad` in IORegistry. Three failed initial probes leave the boot source unchanged for this boot. After a successful reading, three consecutive failures set `OneUpGaugeStale` and retain the prior data until a valid reading arrives. Treat a stale percentage as unreliable. Check the hardware and firmware configuration before relying on battery operation.

## Measurement limits

The [decoder](../drivers/power/oneup_battery.hpp) checks the Cellwise chip ID, profile flag, readiness, plausible voltage, state of charge and health before committing a sample. The ONE UP has no verified gauge interrupt in Pectin. One worker reads a full sample every 30 seconds and checks only the two current bytes every three seconds in between. Crossing either current threshold below triggers a fresh full sample. The worker never publishes a partial sample.

On battery at 10% or less, the worker refreshes all readings every three seconds. This changes only the reporting interval. macOS controls low-battery warnings and power policy. The worker requests no wake events. If 30 seconds have passed during sleep, it refreshes the sample on the next check after wake. A failed full read delays retries by 30 seconds. Each transfer uses the existing bounded RP1 I²C transaction and bus lock. The worker releases that lock before notifying power management and stops on system shutdown.

| Reading | Source and units |
| --- | --- |
| Capacity | [Argon's 4800 mAh design rating](https://argon40.com/products/argon-one-up-cm5-laptop-shell-main) scaled by gauge health at `0xA6`. Remaining mAh uses fractional state of charge at `0x04–0x05`, capped at 100%. Unknown health prevents publication. |
| Voltage | `0x02–0x03`, 0.3125 mV per count per cell, scaled to the three-cell series pack. |
| Current | `0x0E–0x0F`, signed, scaled for the ONE UP's 10 mΩ resistor. Positive means charging. |
| Cycles | `0xA4–0xA5` in sixteenths of a cycle, reported as completed cycles. |
| Time remaining | No time estimate is supplied by the gauge. The driver reports unknown. |

[Argon's board diagram](https://wiki.argon40.com/one_up/260210_one_up_block_diagram_revised.jpg) shows the CM5 receiving regulated 5 V from the board. It shows no separate connection for reading charger presence. The driver infers the power source from net battery current and cannot report the negotiated USB PD rating.

- Above +30 mA the pack is charging. Below −30 mA it is supplying the laptop, even at 100%.
- At 100% within ±30 mA the driver reports external power and a full battery. The running ONE UP normally draws more than this from the pack when unplugged. A plugged-in ONE UP at full charge measured −1 mA at startup. The driver keeps the signed current visible.
- At lower charge levels within ±30 mA the driver keeps the previous direction, using the current sign for the first sample.

A charger unable to meet the load can appear as battery power. An unusually low load on a full pack can appear as external power. The pack and shunt values apply to the documented ONE UP hardware. Verify replacements or other revisions separately.

The Linux [ONE UP hardware notes](https://github.com/JeffCurless/argon-oneup/blob/c36469276ed40a25550b5515e18129554668a16c/battery/README.md) describe the pack wiring. Apple's [power source interface](https://github.com/apple-oss-distributions/xnu/blob/main/iokit/IOKit/pwr_mgt/IOPMPowerSource.h) specifies mAh, mV and mA. The driver calls `updateStatus()` after the entire sample so [powerd](https://github.com/apple-oss-distributions/PowerManagement/blob/main/pmconfigd/BatteryTimeRemaining.m) can process it together.
