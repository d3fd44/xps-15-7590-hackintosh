#!/bin/bash
set -euo pipefail

PLIST_DST="/Library/LaunchDaemons/com.xps7590.alc298plugfix.plist"
BIN_DST="/usr/local/bin/alc298plugfix"

echo "Stopping and removing alc298plugfix..."
sudo launchctl bootout system "${PLIST_DST}" 2>/dev/null || true
sudo rm -f "${PLIST_DST}" "${BIN_DST}"
echo "Uninstalled."
