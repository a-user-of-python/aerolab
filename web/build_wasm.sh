#!/usr/bin/env bash
# Build the shared C++ core to WebAssembly for the AeroLab web app.
# Output: docs/aerocore.js + docs/aerocore.wasm (GitHub Pages serves docs/).
#
# Requires Emscripten (emcc) on PATH, or EMSDK set to an emsdk checkout.
# The core uses std::thread, so pthreads are enabled; that needs
# SharedArrayBuffer, which browsers only expose on cross-origin-isolated
# pages. GitHub Pages cannot set COOP/COEP headers, so the default build is
# SINGLE-THREADED (-pthread off): std::thread still compiles/links under
# Emscripten but threads run cooperatively/fail to spawn depending on use.
# Set AEROLAB_PTHREADS=1 only if you serve docs/ with COOP/COEP headers.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT="$PWD"

if ! command -v emcc >/dev/null 2>&1; then
  if [ -n "${EMSDK:-}" ] && [ -f "$EMSDK/emsdk_env.sh" ]; then
    # shellcheck disable=SC1091
    source "$EMSDK/emsdk_env.sh" >/dev/null
  elif [ -x "$HOME/.emsdk-tmp/upstream/emscripten/emcc" ]; then
    export PATH="$HOME/.emsdk-tmp/upstream/emscripten:$HOME/.emsdk-tmp/upstream/bin:$PATH"
  fi
fi
command -v emcc >/dev/null 2>&1 || {
  echo "error: emcc not found. Install Emscripten (https://emscripten.org/docs/getting_started/downloads.html)" >&2
  echo "       or set EMSDK to an emsdk checkout. CI builds this via web/WORKFLOW-WEB.yml." >&2
  exit 1
}

# Core sources: everything under core/src (the core agent owns that tree).
mapfile -t SRCS < <(find core/src -name '*.cpp' -o -name '*.cc' -o -name '*.c' | sort)
if [ "${#SRCS[@]}" -eq 0 ]; then
  echo "error: no core sources under core/src yet" >&2; exit 1
fi
echo "core sources: ${SRCS[*]}"

EXPORTS='["_aero_version","_aero_last_error","_aero_isa","_aero_basic",
"_aero_mesh_load","_aero_mesh_sample","_aero_mesh_free","_aero_mesh_vertex_count",
"_aero_mesh_triangle_count","_aero_mesh_copy","_aero_mesh_stats","_aero_panel",
"_aero_vlm","_aero_effective_wind","_aero_wind_angles","_aero_vlm_wind","_aero_sweep","_aero_lifting_line","_aero_section","_aero_drag_buildup","_aero_lbm",
"_aero_rigid_step","_aero_fly","_malloc","_free"]'
EXPORTS="$(echo "$EXPORTS" | tr -d '\n ')"

PTHREAD_FLAGS=()
if [ "${AEROLAB_PTHREADS:-0}" = "1" ]; then
  PTHREAD_FLAGS=(-pthread -sPTHREAD_POOL_SIZE=4)
fi

mkdir -p docs
em++ -O3 -std=c++17 \
  -Icore/include \
  "${SRCS[@]}" \
  -o docs/aerocore.js \
  -sMODULARIZE=1 -sEXPORT_NAME=createAeroCore \
  -sENVIRONMENT=web,worker,node \
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=67108864 \
  -sALLOW_TABLE_GROWTH=1 \
  -sEXPORTED_FUNCTIONS="$EXPORTS" \
  -sEXPORTED_RUNTIME_METHODS='["cwrap","ccall","UTF8ToString","addFunction","removeFunction","HEAPU8","HEAPF32","HEAPF64","HEAPU32"]' \
  -sNO_EXIT_RUNTIME=1 -sFILESYSTEM=0 \
  "${PTHREAD_FLAGS[@]}"

ls -lh docs/aerocore.js docs/aerocore.wasm
echo "OK: docs/aerocore.js + docs/aerocore.wasm"
echo "Serve locally:  python3 -m http.server -d docs 8000   ->  http://localhost:8000"
