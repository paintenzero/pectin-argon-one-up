#!/bin/bash
# Compare the published 26B131 renderer with this source tree and an optional intermediate revision.
# All work is local. No driver is installed or loaded into WindowServer.
set -euo pipefail
cd "$(dirname "$0")/../.."
if (( $# > 1 )); then
    echo "Usage: $0 [intermediate-git-revision-or-source-directory]" >&2
    exit 2
fi
reference=2cbd981df0d40994d20ed23d143f49f13d9c9dc1
ROOT="$PWD/graphics"
OUT="$PWD/build/graphics/out"
SDK="$(xcrun --show-sdk-path)"
ARCH=arm64
diagnostics="$PWD/build/tests/graphics/libdiagnostics.a"
if [[ ! -s "$OUT/lib/libpectin_mesa.a" || ! -s "$diagnostics" ]]; then
    echo "Build the Arm graphics libraries and run make test-graphics first." >&2
    exit 1
fi
source "$ROOT/flags.sh"
read -ra libs < "$OUT/mesa.libs"
mkdir -p build/tests
work=$(mktemp -d "$PWD/build/tests/comparison.XXXXXXXX")
snapshot() {
    local commit
    commit=$(git rev-parse --verify --end-of-options "$1^{commit}")
    mkdir -p "$2"
    git archive "$commit" graphics/v3d graphics/compositor drivers/gpu/jobs.h | tar -xf - -C "$2"
    printf 'Using local revision %s\n' "$commit"
}
snapshot "$reference" "$work/published"
previous=
if (( $# )); then
    if [[ -d "$1/graphics/v3d" ]]; then
        previous=$(cd "$1" && pwd)
        printf 'Using intermediate source directory %s\n' "$previous"
    else
        previous="$work/previous"
        snapshot "$1" "$previous"
    fi
fi

# Check the types that cross implementation boundaries before sharing BOs or draw descriptions.
python3 -B - "$work/published" "$previous" <<'PY'
from pathlib import Path
import re
import sys

def declarations(source):
    def read(name):
        text = (source / name).read_text()
        text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
        return re.sub(r"//.*", "", text)
    def normalized(text):
        return "".join(text.split())
    def record(text, name):
        return normalized(text.split(f"struct {name} {{", 1)[1].split("\n};", 1)[0])
    ws = read("graphics/compositor/mfws.h")
    v3d = read("graphics/v3d/mfv3d.h")
    return [
        *(record(ws, name) for name in ("mfws_surface", "mfws_vertex", "mfws_draw")),
        *(record(v3d, name) for name in ("mf_bo", "mf_device", "mf_backend_ops")),
        *(normalized(read(name)) for name in ("graphics/v3d/mfv3d_offline.h", "graphics/v3d/mfv3d_iokit.h",
                                               "drivers/gpu/jobs.h")),
        normalized("".join(re.findall(r"enum\s*\{[^}]*\}", ws))),
    ]

local = declarations(Path("."))
for root in filter(None, sys.argv[1:]):
    if declarations(Path(root)) != local:
        sys.exit("Shared graphics interfaces changed. Review the renderer comparison before using these revisions.")
PY

# Each build gets its own compositor, pipeline cache, job encoder and backend. Link one
# common Mesa library. Renaming public C symbols keeps each internal call in its build.
renderer() {
    local src=$1 name=$2 obj="$work/$2-obj" unit sub
    local -a rename=()
    mkdir -p "$obj"
    if [[ "$name" != active ]]; then
        awk -v p="$name" '{print "#define " $1 " " p "_" $1}' "$work/symbols" > "$obj/rename.h"
        rename=(-include "$obj/rename.h")
    fi
    for unit in mfv3d_device mfv3d_offline mfv3d_shader mfv3d_job mfv3d_iokit mfws stream; do
        case "$unit" in mfws|stream) sub=compositor ;; *) sub=v3d ;; esac
        xcrun clang -I"$src/graphics/v3d" -I"$src/graphics/compositor" ${rename[@]+"${rename[@]}"} $CFLAGS -Werror \
            -c "$src/graphics/$sub/$unit.c" -o "$obj/$unit.o"
    done
    xcrun ar rcs "$work/$name.a" "$obj"/*.o
}
renderer "$PWD" active
nm -gUj "$work/active.a" | sed -nE 's/^_([[:alpha:]_][[:alnum:]_]*)$/\1/p' | sort -u > "$work/symbols"
renderer "$work/published" published
archives=("$work/published.a" "$work/active.a")
three=0
if [[ -n "$previous" ]]; then
    if ! grep -Eq 'int mfws_onepass\(const struct mfws_surface \*src, const struct mfws_surface \*' \
            "$previous/graphics/compositor/mfws.h"; then
        echo "The intermediate version must support the current source/destination pair API." >&2
        exit 1
    fi
    renderer "$previous" previous
    archives+=("$work/previous.a")
    three=1
fi
xcrun clang $CFLAGS -Werror -DCOMPARE_PREVIOUS="$three" -Wl,-dead_strip tests/graphics/compare_oneup.c \
    "${archives[@]}" "$diagnostics" "$OUT/lib/libpectin_mesa.a" "${libs[@]}" -framework IOKit \
    -o "$work/compare-oneup"
codesign --verify --strict "$work/compare-oneup"
"$work/compare-oneup"
shasum -a 256 "$work/compare-oneup"
