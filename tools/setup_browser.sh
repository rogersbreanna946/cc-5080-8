#!/usr/bin/env bash
# One-time setup for running the UI test suite in a container that has no root.
# Downloads Playwright's Chromium and extracts the shared libraries it needs
# into .local/sysroot (Debian arm64 bookworm). Safe to re-run; it is a no-op
# once the browser launches.
set -euo pipefail
cd "$(dirname "$0")/.."

if [ -x .local/chromium/chrome-headless-shell-linux-arm64/chrome-headless-shell ] &&
   [ -d .local/sysroot/usr/lib/aarch64-linux-gnu ] &&
   [ -f .local/chromium.ok ]; then
  echo "browser toolchain already present"
  exit 0
fi

npx playwright install chromium
PLAYWRIGHT_BROWSERS="${HOME}/.cache/ms-playwright"
SHELL_DIR=$(find "$PLAYWRIGHT_BROWSERS" -maxdepth 1 -type d -name 'chromium_headless_shell-*' | sort | tail -1)
mkdir -p .local
rm -rf .local/chromium
cp -r "$SHELL_DIR/chrome-headless-shell-linux-arm64" .local/chromium

python3 tools/fetch_browser_libs.py

touch .local/chromium.ok
echo "browser toolchain ready: .local/chromium, .local/sysroot"
