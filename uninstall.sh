#!/usr/bin/env bash
set -euo pipefail

APP_NAME="indigo"

# Optional prefix (default to ~/.local) — should match the installer’s usage
PREFIX="${1:-"$HOME/.local"}"

# Derived paths (must mirror the installer)
BINDIR="$PREFIX/bin"
APPDIR="$PREFIX/opt/$APP_NAME"
DESKTOP_DIR="$HOME/.local/share/applications"

WRAPPER="$BINDIR/$APP_NAME"
DESKTOP_FILE="$DESKTOP_DIR/$APP_NAME.desktop"

echo "[*] Uninstalling $APP_NAME from: $PREFIX"
echo "    - Wrapper:  $WRAPPER"
echo "    - Appdir:   $APPDIR"
echo "    - Desktop:  $DESKTOP_FILE"

# Basic safety guard — refuse to run with PREFIX="/" to avoid nuking system paths
if [[ "$PREFIX" == "/" ]]; then
  echo "ERROR: Refusing to run with PREFIX='/'." >&2
  exit 1
fi

remove_path() {
  local p="$1"
  if [[ -e "$p" || -L "$p" ]]; then
    rm -rf -- "$p"
    echo "  ✔ Removed: $p"
  else
    echo "  • Not found (ok): $p"
  fi
}

# Remove wrapper, app bundle, and desktop file
remove_path "$WRAPPER"
remove_path "$APPDIR"
remove_path "$DESKTOP_FILE"

# Optionally prune now-empty parent dirs (ignore if non-empty)
if command -v rmdir >/dev/null 2>&1; then
  rmdir --ignore-fail-on-non-empty "$PREFIX/opt" 2>/dev/null || true
  rmdir --ignore-fail-on-non-empty "$BINDIR" 2>/dev/null || true
fi

# Refresh desktop database if available
if command -v update-desktop-database >/dev/null 2>&1; then
  update-desktop-database "$DESKTOP_DIR" || true
fi

echo
echo "✔ Uninstall complete."
