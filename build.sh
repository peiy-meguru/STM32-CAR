#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
kind=arm
out=
target=all
sdk=${TRAIL_SDK:-}
toolchain=${TRAIL_ARM_BIN:-}
sml=${TRAIL_SML_INCLUDE:-}
kernel=${TRAIL_FREERTOS:-}

fail() { echo "$*" >&2; exit 2; }

while (($#)); do
    case $1 in
        -h|--help)
            echo 'Usage: build.sh [--host-tests] [--sdk DIR] [--toolchain DIR] [--out DIR]'
            echo '                [--target NAME] [--sml-include DIR] [--kernel DIR]'
            exit 0 ;;
        --host-tests) kind=host ;;
        --sdk) sdk=${2?Missing SDK directory}; shift ;;
        --toolchain) toolchain=${2?Missing toolchain directory}; shift ;;
        --out) out=${2:?Missing output directory}; shift ;;
        --target) target=${2:?Missing target}; shift ;;
        --sml-include) sml=${2?Missing SML directory}; shift ;;
        --kernel) kernel=${2?Missing kernel directory}; shift ;;
        *) fail "Unknown option: $1" ;;
    esac
    shift
done

out=${out:-"$root/build/$kind"}
cache=$out/CMakeCache.txt
if [[ -f $cache ]]; then
    cached_kind=host
    if grep -Eq '^CMAKE_TOOLCHAIN_FILE:.*[/\\]arm\.cmake[[:space:]]*$' "$cache"; then
        cached_kind=arm
    fi
    [[ $cached_kind == "$kind" ]] || fail "Use a separate --out directory for $kind"
fi

# Empty values remove optional dependencies cached by an earlier build.
if [[ -n $sml ]]; then sml=$(realpath -e -- "$sml"); fi
if [[ -n $kernel ]]; then kernel=$(realpath -e -- "$kernel"); fi
options=(-S "$root" -B "$out" -G Ninja -DCMAKE_BUILD_TYPE=Release
         "-DTRAIL_SML_INCLUDE:PATH=$sml" "-DTRAIL_FREERTOS:PATH=$kernel")
if [[ $kind == arm ]]; then
    [[ -n $sdk ]] || fail 'Set TRAIL_SDK or pass --sdk. See docs/hardware.md.'
    sdk=$(realpath -e -- "$sdk")
    options+=("-DTRAIL_SDK:PATH=$sdk")
    if [[ ! -f $cache ]]; then
        options+=("-DCMAKE_TOOLCHAIN_FILE:FILEPATH=$root/cmake/arm.cmake")
    fi
    if [[ -n $toolchain ]]; then
        TRAIL_ARM_BIN=$(realpath -e -- "$toolchain")
        export TRAIL_ARM_BIN
    else
        unset TRAIL_ARM_BIN
    fi
fi

cmake "${options[@]}"
cmake --build "$out" --target "$target"
if [[ $kind == host ]]; then
    ctest --test-dir "$out" --output-on-failure
fi
