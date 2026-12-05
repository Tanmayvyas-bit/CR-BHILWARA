#!/usr/bin/env bash
# Builds and runs the DTMS and swapper firmware tests on a Linux host (or WSL).
#
# Needs: g++ (C++17), OpenSSL development headers (libssl-dev), curl.
# Usage:
#   tests/run.sh                 all suites, all tests
#   tests/run.sh dtms            one suite
#   tests/run.sh swapper relay_swap_ok   one test
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
BUILD="$HERE/build"
ARDUINOJSON_VERSION="7.4.3"   # same version the firmware is built with

mkdir -p "$BUILD"

"$HERE/check_shared.sh"

# ArduinoJson is a single header; download it once instead of vendoring 250 KB.
AJ="$BUILD/ArduinoJson.h"
if [ ! -f "$AJ" ]; then
  echo "Downloading ArduinoJson $ARDUINOJSON_VERSION..."
  curl -fsSL -o "$AJ" \
    "https://github.com/bblanchon/ArduinoJson/releases/download/v${ARDUINOJSON_VERSION}/ArduinoJson-v${ARDUINOJSON_VERSION}.h"
fi

# suite name -> sketch folder
declare -A SKETCH=( [dtms]=Dtms [swapper]=swapper )
ALL_SUITES=(dtms swapper)

build_suite() {
  local suite=$1
  echo "Building $suite tests..."
  g++ -std=gnu++17 -O2 -Wall -Wextra -Wno-unused-parameter \
      -DARDUINO=10819 -DARDUINOJSON_ENABLE_PROGMEM=0 \
      -I "$HERE/stubs" -I "$HERE" -I "$BUILD" -I "$REPO/${SKETCH[$suite]}" \
      "$HERE/$suite/${suite}_tests.cpp" -lcrypto -o "$BUILD/${suite}_tests"
}

if [ "$#" -gt 0 ]; then SUITES=("$1"); shift; else SUITES=("${ALL_SUITES[@]}"); fi

total=0
failed=()
for suite in "${SUITES[@]}"; do
  build_suite "$suite"
  if [ "$#" -gt 0 ]; then
    TESTS=("$@")
  else
    TESTS=()
    while IFS= read -r t; do TESTS+=("$t"); done < <("$BUILD/${suite}_tests" --list)
  fi
  for t in "${TESTS[@]}"; do
    total=$((total + 1))
    echo
    echo "=== $suite/$t"
    if ! "$BUILD/${suite}_tests" "$t"; then
      failed+=("$suite/$t")
    fi
  done
done

echo
if [ "${#failed[@]}" -eq 0 ]; then
  echo "All $total tests passed."
else
  echo "${#failed[@]} of $total tests FAILED: ${failed[*]}"
  exit 1
fi
