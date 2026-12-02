#!/usr/bin/env bash
# Builds and runs the DTMS firmware tests on a Linux host (or WSL on Windows).
#
# Needs: g++ (C++17), OpenSSL development headers (libssl-dev), curl.
# Usage: tests/dtms/run.sh [test-name ...]
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
ARDUINOJSON_VERSION="7.4.3"   # same as the version the firmware is built with

mkdir -p "$BUILD"

# ArduinoJson is a single header; download it once instead of vendoring 250 KB.
AJ="$BUILD/ArduinoJson.h"
if [ ! -f "$AJ" ]; then
  echo "Downloading ArduinoJson $ARDUINOJSON_VERSION..."
  curl -fsSL -o "$AJ" \
    "https://github.com/bblanchon/ArduinoJson/releases/download/v${ARDUINOJSON_VERSION}/ArduinoJson-v${ARDUINOJSON_VERSION}.h"
fi

echo "Building tests..."
g++ -std=gnu++17 -O2 -Wall -Wextra -Wno-unused-parameter \
    -DARDUINO=10819 -DARDUINOJSON_ENABLE_PROGMEM=0 \
    -I "$HERE/stubs" -I "$BUILD" -I "$REPO/Dtms" \
    "$HERE/dtms_tests.cpp" -lcrypto -o "$BUILD/dtms_tests"

if [ "$#" -gt 0 ]; then
  TESTS=("$@")
else
  TESTS=()
  while IFS= read -r t; do TESTS+=("$t"); done < <("$BUILD/dtms_tests" --list)
fi

failed=()
for t in "${TESTS[@]}"; do
  echo
  echo "=== $t"
  if ! "$BUILD/dtms_tests" "$t"; then
    failed+=("$t")
  fi
done

echo
if [ "${#failed[@]}" -eq 0 ]; then
  echo "All ${#TESTS[@]} tests passed."
else
  echo "${#failed[@]} of ${#TESTS[@]} tests FAILED: ${failed[*]}"
  exit 1
fi
