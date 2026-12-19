#!/usr/bin/env bash
# Unified cross-platform installer for the FEF-AI 4SD robot codebase.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/install.sh [options]

Installs system packages, Python .venv dependencies, environment config (.env),
and optional toolchains for the FEF-AI 4SD robot on Raspberry Pi 5, Linux, or macOS.

Profiles:
  --profile MODE      Preset bundle: auto (default), pi, dev, train, all
                        auto  : 'pi' on Raspberry Pi hardware, 'dev' otherwise
                        pi    : core + pi hardware extras + Pi OS libs/I2C/groups + dev
                        dev   : core + dev (pytest) + UI Tailwind toolchain
                        train : core + dev + ML training extras (torch/ultralytics/onnx/ncnn)
                        all   : pi/dev + ui + voice + arduino + ollama + tunnel

Feature toggles (combine freely with any profile):
  --with-pi           Install Raspberry Pi hardware extras & OS hardware packages
  --with-dev          Include dev/test dependencies (pytest)
  --with-ui           Install Node/Tailwind CSS v4 deps and build main/static/assets/app.css
  --with-voice        Install Voice STT/TTS (faster-whisper, sounddevice, Piper + voice model)
  --with-vosk         Also install lightweight offline Vosk STT + model (implies --with-voice)
  --with-ocr          Include pytesseract + tesseract-ocr fallback
  --with-yolo         Include ultralytics inference/export extra
  --with-train        Include full ML training stack (ultralytics, torch, matplotlib, onnx, ncnn)
  --with-arduino      Install arduino-cli, arduino:avr core, and AFMotor library
  --with-wokwi        Also install wokwi-cli for virtual UNO testing (implies --with-arduino)
  --with-ollama       Install Ollama and pull configured LLM model from config.json
  --with-tunnel       Install cloudflared for HTTPS dashboard tunneling
  --install-service   Install and enable systemd service `fef4sd-robot.service` (Linux/Pi)

Execution options:
  --skip-os           Skip OS package manager (apt/brew) and system group/I2C changes
  --skip-verify       Skip running scripts/dev/doctor.sh at the end
  --dry-run           Print actions without modifying the system
  -h, --help          Show this help message

Examples:
  ./scripts/setup/install.sh                                  # Auto-detect Pi vs Dev workstation
  ./scripts/setup/install.sh --profile pi --install-service   # Full Raspberry Pi 5 setup
  ./scripts/setup/install.sh --profile dev --with-arduino     # Local sim + UI + Arduino CLI
  ./scripts/setup/install.sh --profile train --with-ui        # ML training + dashboard dev setup
  ./scripts/setup/install.sh --profile all --install-service  # Everything enabled
EOF
}

is_raspberry_pi() {
  if [[ -r /proc/device-tree/model ]] && grep -qi "raspberry pi" /proc/device-tree/model 2>/dev/null; then
    return 0
  fi
  if uname -r 2>/dev/null | grep -qi "rpt-rpi"; then
    return 0
  fi
  return 1
}

OS="$(uname -s)"
ARCH="$(uname -m)"
IS_PI=0
if is_raspberry_pi; then
  IS_PI=1
fi

PROFILE="auto"
WITH_PI=0
WITH_DEV=0
WITH_UI=0
WITH_VOICE=0
WITH_VOSK=0
WITH_OCR=0
WITH_YOLO=0
WITH_TRAIN=0
WITH_ARDUINO=0
WITH_WOKWI=0
WITH_OLLAMA=0
WITH_TUNNEL=0
INSTALL_SERVICE=0
SKIP_OS=0
SKIP_VERIFY=0
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --profile)
      [[ $# -ge 2 ]] || { echo "Error: --profile requires a value" >&2; exit 2; }
      PROFILE="$2"; shift 2 ;;
    --with-pi) WITH_PI=1; shift ;;
    --with-dev) WITH_DEV=1; shift ;;
    --with-ui) WITH_UI=1; shift ;;
    --with-voice) WITH_VOICE=1; shift ;;
    --with-vosk) WITH_VOICE=1; WITH_VOSK=1; shift ;;
    --with-ocr) WITH_OCR=1; shift ;;
    --with-yolo) WITH_YOLO=1; shift ;;
    --with-train) WITH_TRAIN=1; shift ;;
    --with-arduino) WITH_ARDUINO=1; shift ;;
    --with-wokwi) WITH_ARDUINO=1; WITH_WOKWI=1; shift ;;
    --with-ollama) WITH_OLLAMA=1; shift ;;
    --with-tunnel) WITH_TUNNEL=1; shift ;;
    --install-service) INSTALL_SERVICE=1; shift ;;
    --skip-os) SKIP_OS=1; shift ;;
    --skip-verify) SKIP_VERIFY=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ "$PROFILE" == "auto" ]]; then
  if [[ "$IS_PI" -eq 1 ]]; then
    PROFILE="pi"
  else
    PROFILE="dev"
  fi
fi

case "$PROFILE" in
  pi)
    WITH_PI=1
    WITH_DEV=1
    ;;
  dev)
    WITH_DEV=1
    WITH_UI=1
    ;;
  train)
    WITH_DEV=1
    WITH_TRAIN=1
    ;;
  all)
    WITH_DEV=1
    WITH_UI=1
    WITH_VOICE=1
    WITH_OCR=1
    WITH_ARDUINO=1
    WITH_OLLAMA=1
    WITH_TUNNEL=1
    if [[ "$IS_PI" -eq 1 || "$OS" == "Linux" ]]; then
      WITH_PI=1
    fi
    if [[ "$IS_PI" -eq 0 ]]; then
      WITH_TRAIN=1
    fi
    ;;
  *)
    echo "Error: unknown profile '$PROFILE' (expected: auto, pi, dev, train, all)" >&2
    exit 2
    ;;
esac

run() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] $*"
  else
    "$@"
  fi
}

echo "[install] Platform: OS=${OS} ARCH=${ARCH} RaspberryPi=${IS_PI} Profile=${PROFILE}"
echo "[install] Features: pi=${WITH_PI} dev=${WITH_DEV} ui=${WITH_UI} voice=${WITH_VOICE} vosk=${WITH_VOSK} ocr=${WITH_OCR} yolo=${WITH_YOLO} train=${WITH_TRAIN} arduino=${WITH_ARDUINO} wokwi=${WITH_WOKWI} ollama=${WITH_OLLAMA} tunnel=${WITH_TUNNEL} service=${INSTALL_SERVICE}"

# 1. OS packages & hardware interfaces
if [[ "$SKIP_OS" -eq 0 ]]; then
  if [[ "$OS" == "Linux" ]] && command -v apt-get >/dev/null 2>&1; then
    APT_PKGS=(
      python3-venv
      libgl1
      libglib2.0-0
      libgomp1
      libopenblas-dev
      fonts-dejavu-core
      espeak-ng
      alsa-utils
      curl
      rsync
    )
    if [[ "$WITH_PI" -eq 1 ]]; then
      APT_PKGS+=(i2c-tools v4l-utils liblgpio-dev swig)
    fi
    if [[ "$WITH_VOICE" -eq 1 ]]; then
      APT_PKGS+=(libportaudio2 tar unzip)
    fi
    if [[ "$WITH_OCR" -eq 1 ]]; then
      APT_PKGS+=(tesseract-ocr)
    fi

    echo "[install] Installing Debian/Ubuntu/Raspberry Pi OS packages..."
    run sudo apt-get update
    run sudo apt-get install -y "${APT_PKGS[@]}"

    if [[ "$WITH_PI" -eq 1 ]]; then
      if command -v raspi-config >/dev/null 2>&1; then
        echo "[install] Enabling I2C interface..."
        if [[ "$DRY_RUN" -eq 1 ]]; then
          echo "[dry-run] sudo raspi-config nonint do_i2c 0"
        else
          sudo raspi-config nonint do_i2c 0 || true
        fi
      fi
      # Pi 5 is powered by a plain 5.1 V buck (no USB-PD negotiation): allow full USB current for the
      # ESP32-S3-CAMs and the UNO (docs/HARDWARE_BUILD.md D7).
      BOOT_CFG=/boot/firmware/config.txt
      [[ -f "$BOOT_CFG" ]] || BOOT_CFG=/boot/config.txt
      if [[ -f "$BOOT_CFG" ]] && ! grep -q '^usb_max_current_enable=1' "$BOOT_CFG"; then
        echo "[install] Setting usb_max_current_enable=1 in $BOOT_CFG (takes effect after reboot)..."
        if [[ "$DRY_RUN" -eq 1 ]]; then
          echo "[dry-run] echo usb_max_current_enable=1 | sudo tee -a $BOOT_CFG"
        else
          echo "usb_max_current_enable=1" | sudo tee -a "$BOOT_CFG" >/dev/null
        fi
      fi
      echo "[install] Adding $USER to hardware groups (dialout,i2c,gpio,audio,video)..."
      if [[ "$DRY_RUN" -eq 1 ]]; then
        echo "[dry-run] sudo usermod -aG dialout,i2c,gpio,audio,video $USER"
      else
        for grp in dialout i2c gpio audio video; do
          if getent group "$grp" >/dev/null 2>&1; then
            sudo usermod -aG "$grp" "$USER" || true
          fi
        done
      fi
    fi
  elif [[ "$OS" == "Darwin" ]]; then
    if command -v brew >/dev/null 2>&1; then
      BREW_PKGS=()
      [[ "$WITH_VOICE" -eq 1 ]] && BREW_PKGS+=(portaudio espeak-ng)
      [[ "$WITH_OCR" -eq 1 ]] && BREW_PKGS+=(tesseract)
      if [[ "${#BREW_PKGS[@]}" -gt 0 ]]; then
        echo "[install] Installing macOS Homebrew packages: ${BREW_PKGS[*]}"
        run brew install "${BREW_PKGS[@]}"
      fi
    else
      echo "[install] Homebrew not found; skipping optional macOS system packages."
    fi
  fi
else
  echo "[install] Skipping OS package installation (--skip-os)."
fi

# 2. Ensure uv is installed
if ! command -v uv >/dev/null 2>&1; then
  if [[ -x "$HOME/.local/bin/uv" ]]; then
    export PATH="$HOME/.local/bin:$PATH"
  else
    echo "[install] Installing uv..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] curl -LsSf https://astral.sh/uv/install.sh | sh"
    else
      curl -LsSf https://astral.sh/uv/install.sh | sh
      export PATH="$HOME/.local/bin:$PATH"
    fi
  fi
fi

# 3. Sync Python virtual environment (.venv)
SYNC_ARGS=(sync)
if [[ "$WITH_DEV" -eq 1 ]]; then
  SYNC_ARGS+=(--dev)
else
  SYNC_ARGS+=(--no-dev)
fi
[[ "$WITH_PI" -eq 1 ]] && SYNC_ARGS+=(--extra pi)
[[ "$WITH_VOICE" -eq 1 ]] && SYNC_ARGS+=(--extra voice)
[[ "$WITH_VOSK" -eq 1 ]] && SYNC_ARGS+=(--extra vosk)
[[ "$WITH_OCR" -eq 1 ]] && SYNC_ARGS+=(--extra ocr)
[[ "$WITH_YOLO" -eq 1 ]] && SYNC_ARGS+=(--extra yolo)
[[ "$WITH_TRAIN" -eq 1 ]] && SYNC_ARGS+=(--extra train)

echo "[install] Syncing Python virtual environment (.venv): uv ${SYNC_ARGS[*]}"
run uv "${SYNC_ARGS[@]}"

# 4. Ensure runtime directories and .env exist
echo "[install] Ensuring data/logs and output/models directories..."
run mkdir -p "$ROOT/data/logs" "$ROOT/output/models"

if [[ ! -f "$ROOT/.env" && -f "$ROOT/.env.example" ]]; then
  echo "[install] Generating $ROOT/.env with a random ROBOT_TOKEN..."
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] create .env from .env.example with generated ROBOT_TOKEN"
  else
    TOK="$(python3 -c 'import secrets; print(secrets.token_urlsafe(18))')"
    sed "s/^ROBOT_TOKEN=.*/ROBOT_TOKEN=${TOK}/" "$ROOT/.env.example" > "$ROOT/.env"
    chmod 600 "$ROOT/.env"
  fi
fi

# 5. Optional specialized toolchains
SUB_FLAGS=()
[[ "$SKIP_OS" -eq 1 ]] && SUB_FLAGS+=(--skip-os)
[[ "$DRY_RUN" -eq 1 ]] && SUB_FLAGS+=(--dry-run)

if [[ "$WITH_UI" -eq 1 ]]; then
  "$ROOT/scripts/setup/setup_ui.sh" "${SUB_FLAGS[@]}"
fi

if [[ "$WITH_VOICE" -eq 1 ]]; then
  VOICE_ARGS=(--skip-py --skip-os)
  [[ "$WITH_VOSK" -eq 1 ]] && VOICE_ARGS+=(--with-vosk)
  [[ "$DRY_RUN" -eq 1 ]] && VOICE_ARGS+=(--dry-run)
  "$ROOT/scripts/setup/setup_voice.sh" "${VOICE_ARGS[@]}"
fi

if [[ "$WITH_ARDUINO" -eq 1 ]]; then
  ARD_ARGS=()
  [[ "$WITH_WOKWI" -eq 1 ]] && ARD_ARGS+=(--with-wokwi)
  "$ROOT/scripts/setup/setup_arduino.sh" "${ARD_ARGS[@]}" "${SUB_FLAGS[@]}"
fi

if [[ "$WITH_OLLAMA" -eq 1 ]]; then
  "$ROOT/scripts/setup/setup_ollama.sh" "${SUB_FLAGS[@]}"
fi

if [[ "$WITH_TUNNEL" -eq 1 ]]; then
  "$ROOT/scripts/setup/setup_tunnel.sh" "${SUB_FLAGS[@]}"
fi

# 6. Optional systemd service on Linux/Pi
if [[ "$INSTALL_SERVICE" -eq 1 ]]; then
  if [[ "$OS" != "Linux" ]] || ! command -v systemctl >/dev/null 2>&1; then
    echo "[install] WARN: systemd not available on this platform; skipping --install-service." >&2
  else
    echo "[install] Installing systemd unit /etc/systemd/system/fef4sd-robot.service..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] render fef4sd-robot.service (User=${USER}, ROOT=${ROOT}) -> /etc/systemd/system/fef4sd-robot.service"
      echo "[dry-run] sudo systemctl daemon-reload && sudo systemctl enable fef4sd-robot.service"
    else
      TMP_SVC="$(mktemp)"
      sed \
        -e "s|^User=.*|User=${USER}|" \
        -e "s|/home/pi/robot-arm|${ROOT}|g" \
        "$ROOT/scripts/ops/fef4sd-robot.service" > "$TMP_SVC"
      sudo cp "$TMP_SVC" /etc/systemd/system/fef4sd-robot.service
      rm -f "$TMP_SVC"
      sudo systemctl daemon-reload
      sudo systemctl enable fef4sd-robot.service
      echo "[install] Service enabled. Start with: sudo systemctl restart fef4sd-robot"
    fi
  fi
fi

# 7. Verification
if [[ "$SKIP_VERIFY" -eq 0 && "$DRY_RUN" -eq 0 && -x "$ROOT/scripts/dev/doctor.sh" ]]; then
  echo ""
  "$ROOT/scripts/dev/doctor.sh" || true
fi

echo "[install] Done. Re-login if hardware group memberships were updated."
