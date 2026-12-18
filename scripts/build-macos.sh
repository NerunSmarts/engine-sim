#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
build_dir=${1:-build/macos}
if [[ $# -gt 0 ]]; then
    shift
fi

if command -v brew >/dev/null; then
    bison_bin="$(brew --prefix bison)/bin"
    if [[ -x "$bison_bin/bison" ]]; then
        export PATH="$bison_bin:$PATH"
    fi
fi

bash scripts/apply-dependency-patches.sh macos
cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 "$@"
cmake --build "$build_dir" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}" \
    --target engine-sim-app engine-sim-test
