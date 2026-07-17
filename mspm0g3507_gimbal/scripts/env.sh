#!/usr/bin/env bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$PROJECT_DIR/build-fw}"
CMAKE_BIN="${CMAKE_BIN:-cmake}"
CMAKE_TOOLCHAIN_FILE="$PROJECT_DIR/cmake/toolchains/arm-none-eabi-gcc.cmake"

if [[ -z "${MSPM0_SDK_ROOT:-}" ]]; then
  for candidate in \
    "$HOME/ti/mspm0_sdk_2_10_00_04" \
    "$HOME/ti/mspm0_sdk_2_10_00_04/mspm0_sdk_2_10_00_04" \
    "$HOME/ti/mspm0_sdk_2_07_00_05" \
    "$HOME/ti/mspm0_sdk_2_07_00_05/mspm0_sdk_2_07_00_05"; do
    if [[ -f "$candidate/.metadata/product.json" ]]; then
      MSPM0_SDK_ROOT="$candidate"
      break
    fi
  done
fi

export PROJECT_DIR BUILD_DIR CMAKE_BIN CMAKE_TOOLCHAIN_FILE MSPM0_SDK_ROOT
