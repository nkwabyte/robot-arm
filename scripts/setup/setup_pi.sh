#!/usr/bin/env bash
# First-time Raspberry Pi 5 (64-bit OS) environment & systemd bootstrap.
# Thin wrapper around scripts/setup/install.sh --profile pi for backward compatibility.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_pi.sh [options]

Bootstraps a Raspberry Pi 5 (Debian/Raspberry Pi OS 64-bit) by invoking
`scripts/setup/install.sh --profile pi`:
  1. Installs OS packages via apt (OpenCV libs, i2c-tools, v4l-utils, espeak-ng,
     alsa-utils, libopenblas-dev, liblgpio-dev, swig, fonts-dejavu-core, curl, rsync)
  2. Enables I2C and grants dialout/i2c/gpio/audio/video permissions
  3. Installs uv (if missing) and syncs .venv with `--extra pi --dev`
  4. Generates `.env` with a random ROBOT_TOKEN if absent
  5. Optional flags:
       --with-voice       Also install Voice STT/TTS (faster-whisper, sounddevice, Piper)
       --with-vosk        Also install offline Vosk STT + model
       --with-ocr         Also install pytesseract + tesseract-ocr fallback
       --with-arduino     Also install arduino-cli + arduino:avr core + AFMotor library
       --with-ollama      Also install Ollama + pull configured LLM model
       --with-tunnel      Also install cloudflared for HTTPS dashboard tunneling
       --all              Enable voice, ocr, arduino, ollama, and tunnel
       --install-service  Install and enable systemd unit `fef4sd-robot.service`
       --skip-os          Skip apt/raspi-config/usermod steps
       --skip-verify      Skip running scripts/dev/doctor.sh at the end
       --dry-run          Print actions without modifying the system
       -h, --help         Show this help message
EOF
}

ARGS=(--profile pi)

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --with-voice|--with-vosk|--with-ocr|--with-arduino|--with-ollama|--with-tunnel|--install-service|--skip-os|--skip-verify|--dry-run)
      ARGS+=("$arg") ;;
    --all)
      ARGS+=(--with-voice --with-ocr --with-arduino --with-ollama --with-tunnel) ;;
    *)
      echo "Unknown argument: $arg" >&2
      usage >&2
      exit 2 ;;
  esac
done

exec "$ROOT/scripts/setup/install.sh" "${ARGS[@]}"
