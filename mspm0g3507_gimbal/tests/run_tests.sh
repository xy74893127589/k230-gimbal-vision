#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${TMPDIR:-/tmp}/mspm0g3507-gimbal-tests"
mkdir -p "$BUILD_DIR"

cc -std=c11 -Wall -Wextra -Werror \
  -I"$PROJECT_DIR/config" \
  -I"$PROJECT_DIR/control" \
  -I"$PROJECT_DIR/protocol" \
  "$PROJECT_DIR/tests/test_control.c" \
  "$PROJECT_DIR/control/gimbal_motion.c" \
  "$PROJECT_DIR/protocol/k230_protocol.c" \
  -o "$BUILD_DIR/test_control"

exec "$BUILD_DIR/test_control"
