#!/usr/bin/env bash
# Build the shared C++ core to WebAssembly for the AeroLab web app.
# Outputs in docs/ (GitHub Pages serves docs/):
#   aerocore.js  + aerocore.wasm   single-threaded build (main thread + fallback)
#   aerocore-mt.js + aerocore-mt.wasm  pthread build (live LBM session worker)
#
# Why two builds: the v1.3 live CFD view uses aero_lbm_live_*, where the
# solver runs on a core-owned thread and the UI pulls snapshots. Under
# Emscripten a real thread needs -pthread + SharedArrayBuffer, which
# browsers only expose on cross-origin-isolated pages. GitHub Pages cannot
# set COOP/COEP headers, so docs/coi.js (a service worker) injects them
# client-side; when isolation is unavailable the page falls back to the
# single-threaded build and the blocking aero_lbm worker run, and says so.
# The pthread build must NOT be the only build: without SharedArrayBuffer
# it fails to instantiate at all, which would kill the whole app.
#
# Requires Emscripten (emcc) on PATH, or EMSDK set to an emsdk checkout.
# AEROLAB_SKIP_MT=1 skips the pthread build (live view then always falls
# back). AEROLAB_PTHREADS=1 is accepted for compatibility; the pthread
# build is now always produced as aerocore-mt.* instead of replacing the
# single-threaded one.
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

# One export list shared by BOTH builds (single-thread + pthread):
# v1.4 adds aero_lbm_live_snapshot2 (snapshot + solid mask) and the
# core particle system (aero_particles_*) behind the live trail lines.
EXPORTS='["_aero_version","_aero_last_error","_aero_isa","_aero_basic",
"_aero_mesh_load","_aero_mesh_sample","_aero_mesh_free","_aero_mesh_vertex_count",
"_aero_mesh_triangle_count","_aero_mesh_copy","_aero_mesh_stats","_aero_panel",
"_aero_vlm","_aero_effective_wind","_aero_wind_angles","_aero_vlm_wind","_aero_sweep","_aero_lifting_line","_aero_section","_aero_drag_buildup","_aero_lbm",
"_aero_lbm_live_start","_aero_lbm_live_dims","_aero_lbm_live_snapshot",
"_aero_lbm_live_pause","_aero_lbm_live_cancel","_aero_lbm_live_finish",
"_aero_lbm_live_snapshot2","_aero_particles_create","_aero_particles_step",
"_aero_particles_trails","_aero_particles_positions","_aero_particles_free",
"_aero_advect","_aero_rigid_step","_aero_fly","_malloc","_free"]'
EXPORTS="$(echo "$EXPORTS" | tr -d '\n ')"

mkdir -p docs
COMMON=(-O3 -std=c++17
  -Icore/include
  "${SRCS[@]}"
  -sMODULARIZE=1 -sEXPORT_NAME=createAeroCore
  -sENVIRONMENT=web,worker,node
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=67108864
  -sALLOW_TABLE_GROWTH=1
  -sEXPORTED_FUNCTIONS="$EXPORTS"
  -sEXPORTED_RUNTIME_METHODS='["cwrap","ccall","UTF8ToString","addFunction","removeFunction","HEAPU8","HEAPF32","HEAPF64","HEAPU32"]'
  -sNO_EXIT_RUNTIME=1 -sFILESYSTEM=0)

em++ "${COMMON[@]}" -o docs/aerocore.js
ls -lh docs/aerocore.js docs/aerocore.wasm

if [ "${AEROLAB_SKIP_MT:-0}" != "1" ]; then
  # Pthread build for the live-session worker. PTHREAD_POOL_SIZE pre-spawns
  # workers so the core session thread (plus any solver-internal threads)
  # can start without blocking the worker's event loop.
  em++ "${COMMON[@]}" -pthread -sPTHREAD_POOL_SIZE=8 -o docs/aerocore-mt.js
  ls -lh docs/aerocore-mt.js docs/aerocore-mt.wasm
fi

echo "OK: docs/aerocore.js + docs/aerocore.wasm (+ aerocore-mt.* unless skipped)"
echo "Serve locally:  python3 -m http.server -d docs 8000   ->  http://localhost:8000"
echo "Live view needs cross-origin isolation (docs/coi.js service worker, or COOP/COEP headers when self-hosting)."
