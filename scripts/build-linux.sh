#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
build_dir=${1:-build}

git submodule update --init --recursive

for patch_file in "$PWD"/patches/*.patch; do
    dependency=${patch_file##*/}
    submodule="dependencies/submodules/${dependency%.patch}"

    if git -C "$submodule" apply --reverse --check "$patch_file" 2>/dev/null; then
        continue
    fi

    git -C "$submodule" apply "$patch_file"
done

cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$build_dir" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}" \
    --target engine-sim-app engine-sim-test
