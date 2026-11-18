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

# Keep the app's Python to itself: ROS 2 (`source /opt/ros/<distro>/setup.bash` in ~/.bashrc), conda or a
# user `pip install --user` put their packages on PYTHONPATH / user site, where they would shadow or clash with
# the app's versions (pip then reports their missing dependencies as conflicts).
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
export PYTHONNOUSERSITE=1 PIP_DISABLE_PIP_VERSION_CHECK=1

PY="${PYTHON:-python3}"

# ---- system packages: install what this machine is missing (asks for your password once)
need=()
command -v git >/dev/null || need+=(git)
command -v "$PY" >/dev/null || need+=(python3)
if command -v "$PY" >/dev/null; then
  "$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' \
    || { echo "Python 3.10 or newer is needed (found $("$PY" -V))"; exit 1; }
  V="$("$PY" -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')"
  "$PY" -c 'import ensurepip, venv' 2>/dev/null || need+=("python${V}-venv")
else
  need+=(python3-venv)
fi
if ((${#need[@]})); then
  echo "==> Installing missing system packages: ${need[*]}"
  if command -v apt-get >/dev/null; then
    sudo apt-get update -qq
    sudo apt-get install -y "${need[@]}"
  else
    echo "No apt-get on this system: install ${need[*]} with your package manager, then run this again."
    exit 1
  fi
  hash -r
fi

echo "==> Python environment: $VENV"
if [[ -x "$VENV/bin/python" ]] && ! "$VENV/bin/python" -c 'import sys' 2>/dev/null; then
  echo "    the existing environment is broken (Python changed?): recreating it"
  rm -rf "$VENV"
fi
if [[ ! -x "$VENV/bin/python" ]]; then
  "$PY" -m venv "$VENV" || { rm -rf "$VENV"; echo "Could not create the virtual environment."; exit 1; }
fi
VPY="$VENV/bin/python"
"$VPY" -m pip install -q --upgrade pip
echo "==> Installing Python packages (first time takes a few minutes)"
"$VPY" -m pip install -q --upgrade --upgrade-strategy only-if-needed -r "$STUDIO/requirements.txt"

echo "==> Checking package versions"
if ! "$VPY" -m pip check; then
  echo "    version clash: reinstalling the app's packages"
  "$VPY" -m pip install -q --force-reinstall -r "$STUDIO/requirements.txt"
  "$VPY" -m pip check || { echo "Packages still clash (see above)."; exit 1; }
fi
sha256sum "$STUDIO/requirements.txt" | cut -d' ' -f1 > "$VENV/requirements.sha256"

echo "==> Command: $BIN/perceptx-studio"
mkdir -p "$BIN" "$APPS" "$ICONS"
cat > "$BIN/perceptx-studio" <<EOF
#!/usr/bin/env bash
# Perceptx Studio (made by packaging/linux/build.sh). The app's Python ignores ROS / user packages.
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
export PYTHONNOUSERSITE=1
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
if ! (cd "$STUDIO" && "$VPY" -c "import perceptx_studio.server, mujoco, numpy, scipy, matplotlib, websockets, yaml, cryptography"); then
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
