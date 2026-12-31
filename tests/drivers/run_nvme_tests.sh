#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname "$0")" && pwd)
objects=${1:-"$here/../../build/output/work/objects"}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    -I"$objects" -I"$here/../../kernel/runtime" -I"$here/../../drivers/storage/nvme" \
    "$here/nvme_host_test.cpp" -o "$work/nvme"
"$work/nvme"
cd "$here/../.."
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -Wl,-dead_strip \
    -Idrivers/storage/nvme -Idrivers/storage -Iplatform/bcm2712 -Ikernel/runtime \
    -I"$objects" tests/drivers/nvme_driver_test.cpp -o "$work/driver"
"$work/driver"
"$work/driver" --compact
"$work/driver" --compact --slots4
