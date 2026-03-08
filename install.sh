#!/usr/bin/env bash
set -euo pipefail

APP_NAME="indigo"

# --- Locations (run this script from your project root) ---
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN_SRC="$SRC_DIR/release/$APP_NAME"
FONTS_SRC="$SRC_DIR/fonts"
ICON_SRC="$SRC_DIR/icon.png"
ROBOT_CONFS="$SRC_DIR/config/2c349_robots2"
ROBOT_RIG="$SRC_DIR/mujoco_rig_twin"

# Optional prefix (default to ~/.local)
PREFIX="${1:-"$HOME/.local"}"

# Install targets
BINDIR="$PREFIX/bin"
APPDIR="$PREFIX/opt/$APP_NAME"                 # app bundle dir (binary + fonts + icon)
DESKTOP_DIR="$HOME/.local/share/applications"  # user desktop entries

echo "[*] Installing $APP_NAME into: $PREFIX"
echo "    - Binary:  $BIN_SRC"
echo "    - Fonts:   $FONTS_SRC (if exists)"
echo "    - Icon:    $ICON_SRC  (if exists)"
echo "    - RobotConfs:   $ROBOT_CONFS (if exists)"
echo "    - RobotRig:   $ROBOT_RIG(if exists)"

# --- Sanity checks ---
if [[ ! -f "$BIN_SRC" ]]; then
  echo "ERROR: $BIN_SRC not found. Build your app or check the path." >&2
  exit 1
fi

mkdir -p "$APPDIR" "$BINDIR" "$DESKTOP_DIR"

# --- Copy binary into appdir (not directly into bin to keep fonts nearby) ---
install -m 755 "$BIN_SRC" "$APPDIR/$APP_NAME"

# --- Copy fonts (if present) ---
if [[ -d "$FONTS_SRC" ]]; then
  mkdir -p "$APPDIR/fonts"
  if command -v rsync >/dev/null 2>&1; then
    rsync -a --delete "$FONTS_SRC"/ "$APPDIR/fonts"/
  else
    # -a preserves perms; '/.' copies contents not the dir itself
    cp -a "$FONTS_SRC"/. "$APPDIR/fonts"/
  fi
else
  echo "WARN: fonts/ not found; continuing without it."
fi

# --- Copy robot configs (if present) ---
if [[ -d "$ROBOT_CONFS" ]]; then
  mkdir -p "$APPDIR/config/2c349_robots2"
  if command -v rsync >/dev/null 2>&1; then
    rsync -a --delete "$ROBOT_CONFS"/ "$APPDIR/config/2c349_robots2"/
  else
    # -a preserves perms; '/.' copies contents not the dir itself
    cp -a "$ROBOT_CONFS"/. "$APPDIR/config/2c349_robots2"/
  fi
else
  echo "WARN: robot config folder not found; continuing without it."
fi

# --- Copy robot rig (if present) ---
if [[ -d "$ROBOT_RIG" ]]; then
  mkdir -p "$APPDIR/mujoco_rig_twin"
  if command -v rsync >/dev/null 2>&1; then
    rsync -a --delete "$ROBOT_RIG"/ "$APPDIR/mujoco_rig_twin"/
  else
    cp -a "$ROBOT_RIG"/. "$APPDIR/mujoco_rig_twin"/
  fi
else
  echo "WARN: mujoco_rig_twin/ not found; continuing without it."
fi

# --- Install icon into appdir and reference it by absolute path in .desktop ---
if [[ -f "$ICON_SRC" ]]; then
  cp -f "$ICON_SRC" "$APPDIR/$APP_NAME.png"
else
  echo "WARN: icon.png not found; launcher will have a generic icon."
fi

# --- Wrapper in ~/.local/bin so the app runs from its own dir (finds fonts/) ---
WRAPPER="$BINDIR/$APP_NAME"
cat > "$WRAPPER" <<EOF
#!/usr/bin/env bash
APPDIR="$APPDIR"
cd "\$APPDIR"
exec "\$APPDIR/$APP_NAME" "\$@"
EOF
chmod +x "$WRAPPER"

# --- Desktop entry (launcher) ---
DESKTOP_FILE="$DESKTOP_DIR/$APP_NAME.desktop"
ICON_PATH="$APPDIR/$APP_NAME.png"   # absolute path avoids theme cache issues

cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Type=Application
Name=Indigo
Comment=Indigo Application
TryExec=$BINDIR/$APP_NAME
Exec=$BINDIR/$APP_NAME %F
Icon=$ICON_PATH
Terminal=false
Categories=Graphics;Utility;
# Uncomment if you set your window class to "Indigo" (helps dock show the right icon)
# StartupWMClass=Indigo
EOF

# --- Refresh desktop database (icon cache not needed for absolute icon path) ---
if command -v update-desktop-database >/dev/null 2>&1; then
  update-desktop-database "$DESKTOP_DIR" || true
fi

echo
echo "✔ Install complete."
echo "➤ Run: $APP_NAME"
echo "   (Make sure '$BINDIR' is in your PATH. If not, add this to your shell rc:)"
echo "     export PATH=\"\$HOME/.local/bin:\$PATH\""
