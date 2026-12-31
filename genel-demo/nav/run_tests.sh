#!/bin/sh
# Build hexnav and run its tests.
cd "$(dirname "$0")" || exit 1
cmake -S . -B build >/dev/null && cmake --build build -j"$(nproc 2>/dev/null || echo 2)" >/dev/null && ctest --test-dir build --output-on-failure
