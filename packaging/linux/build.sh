#!/usr/bin/env bash
# Build Perceptx Studio as a Linux desktop app from this git checkout.
#   bash packaging/linux/build.sh            build / rebuild (safe to run again)
#   bash packaging/linux/build.sh --remove   take the menu entry and command away (keeps the checkout and data)
# What it makes:
#   studio/.venv/                              the app's own Python with its packages
#   ~/.local/bin/perceptx-studio               command: start | stop | update | status | open
#   ~/.local/share/applications/perceptx-studio.desktop   app menu entry (with Stop and Update actions)
#   ~/.local/share/icons/hicolor/512x512/apps/perceptx-studio.png
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
STUDIO="$REPO/studio"
VENV="$STUDIO/.venv"
BIN="$HOME/.local/bin"
APPS="$HOME/.local/share/applications"
ICONS="$HOME/.local/share/icons/hicolor/512x512/apps"

if [[ "${1:-}" == "--remove" ]]; then
  rm -f "$BIN/perceptx-studio" "$APPS/perceptx-studio.desktop" "$ICONS/perceptx-studio.png"
  update-desktop-database "$APPS" >/dev/null 2>&1 || true
  echo "Removed the menu entry and the perceptx-studio command. The checkout, studio/.venv and studio/data are kept."
  exit 0
fi

PY="${PYTHON:-python3}"
command -v "$PY" >/dev/null || { echo "python3 not found: sudo apt install python3 python3-venv"; exit 1; }
"$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' \
  || { echo "Python 3.10 or newer is needed (found $("$PY" -V))"; exit 1; }
command -v git >/dev/null || { echo "git not found: sudo apt install git"; exit 1; }

echo "==> Python environment: $VENV"
if [[ ! -x "$VENV/bin/python" ]]; then
  if ! "$PY" -m venv "$VENV"; then
    rm -rf "$VENV"
    V="$("$PY" -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')"
    echo
    echo "Could not create the virtual environment. Install the venv module, then run this again:"
    echo "  sudo apt install python${V}-venv"
    exit 1
  fi
fi
"$VENV/bin/python" -m pip install --disable-pip-version-check -q --upgrade pip
echo "==> Installing Python packages (first time takes a few minutes)"
"$VENV/bin/python" -m pip install --disable-pip-version-check -q -r "$STUDIO/requirements.txt"
sha256sum "$STUDIO/requirements.txt" | cut -d' ' -f1 > "$VENV/requirements.sha256"

echo "==> Command: $BIN/perceptx-studio"
mkdir -p "$BIN" "$APPS" "$ICONS"
cat > "$BIN/perceptx-studio" <<EOF
#!/usr/bin/env bash
# Perceptx Studio (made by packaging/linux/build.sh)
exec "$VENV/bin/python" "$STUDIO/launcher.py" "\$@"
EOF
chmod +x "$BIN/perceptx-studio"

echo "==> App menu entry"
cp "$STUDIO/web/icons/face-512.png" "$ICONS/perceptx-studio.png"
cat > "$APPS/perceptx-studio.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=Perceptx Studio
Comment=Mission control for Perceptx robots
Exec="$BIN/perceptx-studio" start
Icon=perceptx-studio
Terminal=false
Categories=Development;Robotics;
StartupWMClass=perceptx-studio
Actions=stop;update;sim;

[Desktop Action stop]
Name=Stop Studio server
Exec="$BIN/perceptx-studio" stop

[Desktop Action update]
Name=Update from git
Exec="$BIN/perceptx-studio" update

[Desktop Action sim]
Name=Start in simulation
Exec="$BIN/perceptx-studio" start -- --sim
EOF
chmod +x "$APPS/perceptx-studio.desktop"
update-desktop-database "$APPS" >/dev/null 2>&1 || true

echo "==> Checking the server imports"
if ! (cd "$STUDIO" && "$VENV/bin/python" -c "import perceptx_studio.server"); then
  echo "The server does not import; see the error above."
  exit 1
fi
echo "ok"

case ":$PATH:" in *":$BIN:"*) ;; *) echo "Note: $BIN is not on PATH; add it, or use the app menu entry.";; esac
if ! id -nG | grep -qw dialout; then
  echo "Note: for USB uploads and the serial monitor, run  sudo usermod -aG dialout \$USER  and log in again."
fi
echo
echo "Done. Open 'Perceptx Studio' from the app menu, or run:  perceptx-studio"
