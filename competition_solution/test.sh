#!/usr/bin/env bash
set -euo pipefail

SOLUTION_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SOLUTION_DIR/build-host"

cmake -E remove_directory "$BUILD_DIR"
cmake -E make_directory "$BUILD_DIR"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -pedantic \
  -I"$SOLUTION_DIR/include" \
  "$SOLUTION_DIR/src/car_turn_protocol.c" \
  "$SOLUTION_DIR/src/competition_button.c" \
  "$SOLUTION_DIR/src/competition_controller.c" \
  "$SOLUTION_DIR/tests/test_competition.c" \
  -lm -o "$BUILD_DIR/test_competition"
"$BUILD_DIR/test_competition"
