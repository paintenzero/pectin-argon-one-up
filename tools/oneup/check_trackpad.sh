#!/bin/bash
# Run as the signed-in user on the ONE UP. No sudo, input capture or writes.
set -eu
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
abort_check() { printf '%s\n' "$1" >&2; exit 1; }
has_line() { grep -Fq -- "$2" <<<"$1"; }
read_device() { ioreg -r -c "$1" -l -w0 -d1; }
printf 'macOS %s  %s\n' "$(sw_vers -productVersion)" "$(sw_vers -buildVersion)"
pad=$(read_device PectinOneUpTrackpad)
has_line "$pad" '"OneUpSource" = "AMIRA 6080:8061 USB port 6 endpoint 82"' ||
    abort_check 'ONE UP native adapter absent. Check the selected kernel and CM5 USB host mode.'
has_line "$pad" '"OneUpHIDError"' && abort_check 'macOS reported a delivery error. Try the v2 recovery steps if input fails.'
driver=$(read_device AppleMultitouchTrackpadHIDEventDriver)
has_line "$driver" '"Product" = "ONE UP Trackpad"' &&
    has_line "$driver" '"ApplePreferenceIdentifier" = "com.apple.AppleMultitouchTrackpad"' &&
    has_line "$driver" '"TrackpadEmbedded" = Yes' ||
    abort_check 'The Apple embedded trackpad driver did not match.'
service=$(read_device AppleMultitouchDevice)
has_line "$service" '"Product" = "ONE UP Trackpad"' &&
    has_line "$service" '"MT Built-In" = Yes' &&
    has_line "$service" '"Sensor Surface Width" = 12400' &&
    has_line "$service" '"Sensor Surface Height" = 7900' &&
    has_line "$service" '"SupportsGestureScrolling" = Yes' ||
    abort_check 'The native device or ONE UP sensor geometry is missing.'
echo 'Built-in Apple multitouch service and 124 x 79 mm sensor confirmed.'
case "$(defaults read com.apple.AppleMultitouchTrackpad Clicking 2>/dev/null || true)" in
    1|true|YES) echo 'Tap to click is enabled.' ;;
    0|false|NO) echo 'Tap to click is off. Choose System Settings > Trackpad > Point & Click to enable it.' ;;
    *) echo 'No explicit tap setting found. Check System Settings > Trackpad.' ;;
esac
if ! has_line "$pad" '"OneUpReportDelivered" = Yes'; then
    echo 'No native report yet. Touch the built-in pad once and run this check again.'
    exit 2
fi
echo 'macOS accepted at least one native touch report during this boot.'
echo 'Confirm movement, click, scrolling, zoom and Mission Control on the pad.'
