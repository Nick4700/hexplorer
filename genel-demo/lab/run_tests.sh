#!/bin/sh
# Build the Lab and run its tests.
cd "$(dirname "$0")" || exit 1
cmake -S . -B build >/dev/null && cmake --build build -j"$(nproc)" >/dev/null && ctest --test-dir build --output-on-failure
