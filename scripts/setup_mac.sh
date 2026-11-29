#!/usr/bin/env bash
# One-time setup on macOS (Apple Silicon or Intel). Safe to re-run.
set -euo pipefail
cd "$(dirname "$0")/.."

if ! command -v brew >/dev/null 2>&1; then
  echo "Homebrew is missing. Install it from https://brew.sh, then re-run: make setup"
  exit 1
fi
if ! xcode-select -p >/dev/null 2>&1; then
  echo "Installing Xcode Command Line Tools (clang, make). Re-run 'make setup' when it finishes."
  xcode-select --install || true
  exit 1
fi

echo "== arduino-cli"
brew list arduino-cli >/dev/null 2>&1 || brew install arduino-cli
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install Servo LiquidCrystal

echo "== Python venv (.venv)"
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip >/dev/null
.venv/bin/python -m pip install -r requirements.txt

echo
arduino-cli version
clang --version | head -n 1
.venv/bin/python --version
echo "setup OK"
