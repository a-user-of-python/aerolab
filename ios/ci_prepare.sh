#!/bin/sh
# Copy the shared C++ core into the app tree and regenerate the Xcode
# project so its file list always matches what is on disk.
# Run from anywhere; paths are resolved relative to this script.
set -eu

IOS_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
CORE_DIR="$IOS_DIR/../core"
DEST="$IOS_DIR/AeroLab/Core"

if [ ! -f "$CORE_DIR/include/aerocore.h" ]; then
    echo "error: $CORE_DIR/include/aerocore.h not found" >&2
    exit 1
fi

mkdir -p "$DEST"
# Remove stale copies so renamed/deleted core files cannot linger.
rm -f "$DEST"/*.cpp "$DEST"/*.cc "$DEST"/*.cxx "$DEST"/*.c "$DEST"/*.h "$DEST"/*.hpp

cp "$CORE_DIR/include/aerocore.h" "$DEST/aerocore.h"

count=0
for src in "$CORE_DIR"/src/*.cpp "$CORE_DIR"/src/*.cc "$CORE_DIR"/src/*.cxx "$CORE_DIR"/src/*.c; do
    [ -e "$src" ] || continue
    cp "$src" "$DEST/"
    count=$((count + 1))
done
# Core-internal headers, if any, travel with the sources.
for hdr in "$CORE_DIR"/src/*.h "$CORE_DIR"/src/*.hpp "$CORE_DIR"/include/*.hpp; do
    [ -e "$hdr" ] || continue
    cp "$hdr" "$DEST/"
done

if [ "$count" -eq 0 ]; then
    echo "error: no core sources found in $CORE_DIR/src - the app cannot link without the shared core." >&2
    exit 1
fi
echo "copied aerocore.h + $count core source file(s) into AeroLab/Core/"

python3 "$IOS_DIR/gen_pbxproj.py"
