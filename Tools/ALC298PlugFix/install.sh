#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SRC_FILE="${SCRIPT_DIR}/alc298plugfix.c"
PREBUILT_BIN="${SCRIPT_DIR}/alc298plugfix"
BIN_DST="/usr/local/bin/alc298plugfix"
PLIST_NAME="com.xps7590.alc298plugfix.plist"
PLIST_DST="/Library/LaunchDaemons/${PLIST_NAME}"
TMP_BIN="/tmp/alc298plugfix.$$"

cleanup() { rm -f "${TMP_BIN}"; }
trap cleanup EXIT

if xcode-select -p >/dev/null 2>&1 && command -v clang >/dev/null 2>&1; then
  echo "Compiling alc298plugfix from source..."
  clang -O2 -Wall -Wextra \
    -framework IOKit -framework CoreFoundation -framework CoreAudio \
    "${SRC_FILE}" -o "${TMP_BIN}"
  BIN_SRC="${TMP_BIN}"
elif [ -x "${PREBUILT_BIN}" ]; then
  echo "Xcode Command Line Tools not found; using prebuilt alc298plugfix binary..."
  BIN_SRC="${PREBUILT_BIN}"
else
  echo "Error: neither clang (Xcode Command Line Tools) nor prebuilt binary found." >&2
  exit 1
fi

echo "Installing to ${BIN_DST} and ${PLIST_DST} (requires sudo)..."
sudo mkdir -p /usr/local/bin /Library/LaunchDaemons
sudo launchctl bootout system "${PLIST_DST}" 2>/dev/null || true
sudo install -m 755 -o root -g wheel "${BIN_SRC}" "${BIN_DST}"
sudo xattr -dr com.apple.quarantine "${BIN_DST}" 2>/dev/null || true
sudo install -m 644 -o root -g wheel "${SCRIPT_DIR}/${PLIST_NAME}" "${PLIST_DST}"
sudo xattr -dr com.apple.quarantine "${PLIST_DST}" 2>/dev/null || true

echo "Starting LaunchDaemon..."
sudo launchctl bootstrap system "${PLIST_DST}"
sleep 1

echo "Installed and running. Current status:"
"${BIN_DST}" --status
