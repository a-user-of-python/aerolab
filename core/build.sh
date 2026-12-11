#!/bin/sh
# Host build + validation for AeroLab core. Usage: ./build.sh [demo]
set -e
cd "$(dirname "$0")"
CXX="${CXX:-clang++}"
mkdir -p build
"$CXX" -std=c++17 -O3 -pthread -Wall -Wextra -Iinclude \
    tests/validation.cpp src/geometry.cpp src/aero.cpp src/lbm.cpp src/particles.cpp \
    -o build/validation
"$CXX" -std=c++17 -O3 -pthread -Wall -Wextra -Iinclude \
    tests/demo.cpp src/geometry.cpp src/aero.cpp src/lbm.cpp src/particles.cpp \
    -o build/demo
if [ "$1" = "demo" ]; then
    ./build/demo
else
    ./build/validation
fi
