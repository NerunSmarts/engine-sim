#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ -e .git ]]; then
    submodule_status=$(git submodule status --recursive)
    if grep -q '^[+U-]' <<< "$submodule_status"; then
        git submodule update --init --recursive
    fi
elif [[ ! -f dependencies/submodules/delta-studio/CMakeLists.txt ]]; then
    echo "Dependency source is missing. Clone the GitHub repository or use the Canvas source zip." >&2
    exit 1
fi

patches=("$PWD"/patches/*.patch)
if [[ ${1:-} == macos ]]; then
    patches+=("$PWD"/patches/macos/*.patch)
fi

for patch_file in "${patches[@]}"; do
    dependency=${patch_file##*/}
    submodule="dependencies/submodules/${dependency%.patch}"

    macos_patch="$PWD/patches/macos/$dependency"
    if [[ ${1:-} == macos && "$patch_file" != "$macos_patch" && -f "$macos_patch" ]] &&
        git -C "$submodule" apply --reverse --check "$macos_patch" 2>/dev/null; then
        # A macOS patch can modify lines introduced by the base patch.
        continue
    fi

    if git -C "$submodule" apply --reverse --check "$patch_file" 2>/dev/null; then
        continue
    fi

    git -C "$submodule" apply "$patch_file"
done
