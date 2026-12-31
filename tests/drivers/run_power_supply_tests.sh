#!/bin/sh
# The bootloader adds /chosen/power at startup. These are Raspberry Pi's own tree with different supplies.
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
firmware=${2:-inputs/firmware/bcm2712-rpi-5-b.dtb}
object_dir=${1:?missing kernel object directory}
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
    -Wno-c99-designator -Wno-missing-field-initializers -I"$object_dir" -Ikernel/runtime \
    -Iplatform/bcm2712 -Idrivers/power -Idrivers/storage -Idrivers/wifi \
    tests/drivers/power_supply_test.cpp drivers/power/power_supply.cpp -o "$work/test"

pd=3758112778 # kIOPSFamilyCodeUSBCPD
official="0a0191f4 0002d12c 0003c0e1 0004b0b4 0 0 0"
charger="0a01912c 0002d12c 0004b0c8 00064096 0 0 0" # 5 V and 9 V at 3 A, 15 V at 2 A, 20 V at 1.5 A
name="Raspberry Pi|Raspberry Pi 27W USB-C Power Supply"
set --
# Makes a tree from <max_current>, <usbpd_power_data_objects> and <rpi_power_supply>, - for one that is missing.
supply() {
    count=$((count + 1))
    tree=$work/$count
    cp "$firmware" "$tree"
    fdtput -p -t x "$tree" /chosen/power power_reset 0
    [ "$1" = - ] || fdtput -t x "$tree" /chosen/power max_current $1
    [ "$2" = - ] || fdtput -t x "$tree" /chosen/power usbpd_power_data_objects $2
    [ "$3" = - ] || fdtput -t x "$tree" /chosen/power rpi_power_supply $3
}
count=0
# The last field is what macOS gets: current, voltage, watts, family, manufacturer and name.
while IFS=';' read -r current objects id expected; do
    [ -n "$current" ] || continue
    supply "$current" "$objects" "$id"
    set -- "$@" "$tree" "$expected"
done <<CASES
1388;$official;2e8a f0000;5000|5000|25|$pd|$name
1388;$official;-;5000|5000|25|$pd|-|-
1388;$official;2e8a 100000;5000|5000|25|$pd|-|-
1388;$official;05ac f0000;5000|5000|25|$pd|-|-
1388;$official;0 0;5000|5000|25|$pd|-|-
1388;$official;2e8a;5000|5000|25|$pd|-|-
1388;$official;2e8a f0000 0;5000|5000|25|$pd|-|-
1388;0a0199f4;-;5000|5100|25|$pd|-|-
bb8;$charger;-;3000|5000|15|$pd|-|-
1388;$charger;-;3000|5000|15|$pd|-|-
bb8;$official;-;3000|5000|15|$pd|-|-
-;$charger;-;3000|5000|15|$pd|-|-
bb8;0a01912c;-;3000|5000|15|$pd|-|-
bb8;-;-;3000|-|-|-|-|-
384;0 0 0 0 0 0 0;0 0;900|-|-|-|-|-
bb8;c001912c;-;3000|-|-|-|-|-
bb8;0002d12c;-;3000|-|-|-|-|-
bb8;$charger 1;-;3000|-|-|-|-|-
0;-;-;none
-;-;-;none
bb8 0;-;-;none
CASES
cp "$firmware" "$work/plain"
set -- "$@" "$work/plain" none
while [ "$#" -gt 0 ]; do
    "$work/test" "$1" "$2"
    shift 2
done
echo "PASS power supply: one publication per boot, only what the supply and the bootloader report"

xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
    -Wno-c99-designator -Wno-missing-field-initializers -I"$object_dir" -Ikernel/runtime \
    -Iplatform/bcm2712 -Idrivers/power -Idrivers/gpio -Idrivers/display -Idrivers/storage -Idrivers/wifi \
    tests/drivers/oneup_battery_test.cpp drivers/power/oneup_battery.cpp -o "$work/battery"
for scenario in adapter-first usb-first no-adapter attach-failed no-gauge not-cm5 stale shutdown mid-read plateau low wake partial; do
    "$work/battery" "$scenario"
done
echo "PASS ONE UP battery telemetry, discovery and power-source updates"
