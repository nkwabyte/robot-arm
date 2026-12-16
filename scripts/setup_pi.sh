#!/usr/bin/env bash
# First-time Raspberry Pi 4 (64-bit OS) environment & systemd bootstrap.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup_pi.sh [--with-voice] [--install-service]

Bootstraps a Raspberry Pi 4 (Debian/Raspberry Pi OS 64-bit):
  1. Enables I2C and grants dialout/i2c/gpio/audio/video permissions
  2. Installs required OS packages via apt (OpenCV, portaudio, espeak-ng, i2c-tools)
  3. Installs uv (if missing) and syncs .venv with `--extra pi`
  4. Generates `.env` with a random ROBOT_TOKEN if absent
  5. Optional flags:
       --with-voice       Also sync optional `--extra voice` STT dependencies
       --install-service  Install and enable systemd unit `fef4sd-robot.service`
EOF
}

WITH_VOICE=0
INSTALL_SERVICE=0

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --with-voice) WITH_VOICE=1 ;;
    --install-service) INSTALL_SERVICE=1 ;;
    *) echo "Unknown argument: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

echo "[setup] Installing OS packages..."
sudo apt-get update
sudo apt-get install -y \
  python3-opencv python3-numpy python3-venv \
  i2c-tools espeak-ng libportaudio2 libopenblas-dev curl rsync

if command -v raspi-config >/dev/null 2>&1; then
  echo "[setup] Enabling I2C interface..."
  sudo raspi-config nonint do_i2c 0 || true
fi

echo "[setup] Adding $USER to hardware groups (dialout i2c gpio audio video)..."
sudo usermod -aG dialout,i2c,gpio,audio,video "$USER" || true

if ! command -v uv >/dev/null 2>&1; then
  echo "[setup] Installing uv..."
  curl -LsSf https://astral.sh/uv/install.sh | sh
  export PATH="$HOME/.local/bin:$PATH"
fi

echo "[setup] Syncing Python virtual environment (.venv)..."
SYNC_ARGS=(sync --extra pi)
if [[ "$WITH_VOICE" -eq 1 ]]; then
  SYNC_ARGS+=(--extra voice)
fi
uv "${SYNC_ARGS[@]}"

if [[ ! -f "$ROOT/.env" && -f "$ROOT/.env.example" ]]; then
  TOK="$(python3 -c 'import secrets; print(secrets.token_urlsafe(18))')"
  sed "s/^ROBOT_TOKEN=.*/ROBOT_TOKEN=${TOK}/" "$ROOT/.env.example" > "$ROOT/.env"
  chmod 600 "$ROOT/.env"
  echo "[setup] Created $ROOT/.env with generated ROBOT_TOKEN."
fi

if [[ "$INSTALL_SERVICE" -eq 1 ]]; then
  echo "[setup] Installing systemd unit /etc/systemd/system/fef4sd-robot.service..."
  TMP_SVC="$(mktemp)"
  sed \
    -e "s|^User=.*|User=${USER}|" \
    -e "s|/home/pi/robot-arm|${ROOT}|g" \
    "$ROOT/scripts/fef4sd-robot.service" > "$TMP_SVC"
  sudo cp "$TMP_SVC" /etc/systemd/system/fef4sd-robot.service
  rm -f "$TMP_SVC"
  sudo systemctl daemon-reload
  sudo systemctl enable fef4sd-robot.service
  echo "[setup] Service enabled. Start with: sudo systemctl restart fef4sd-robot"
fi

echo "[setup] Done. Re-login if group memberships changed."
