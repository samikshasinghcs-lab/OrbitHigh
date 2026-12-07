#!/usr/bin/env sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
build_dir=${BUILD_DIR:-"$root/build"}
cmake -S "$root" -B "$build_dir" -DORBITGUARD_BUILD_TESTS=ON -DORBITGUARD_BUILD_QNX=OFF
cmake --build "$build_dir" --parallel
ctest --test-dir "$build_dir" --output-on-failure
