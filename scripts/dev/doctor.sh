#!/usr/bin/env bash
# Diagnostic check of Python dependencies, system tools, models, config, and Pi hardware.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/dev/doctor.sh [--strict]

Inspects the local environment for FEF-AI 4SD readiness:
  - Python >= 3.11 & .venv core, Pi hardware, dev, voice, and training packages
  - OpenCV contrib CSRT tracker support (needed for ClickTargeting)
  - System binaries (uv, espeak-ng, aplay, piper, i2cdetect, arduino-cli, cloudflared, ollama, npm)
  - Project config/assets (.env, config.json, data/workbench_map.json, main/static/assets/app.css)
  - Exported vision/digit models under output/models/
  - Linux/Raspberry Pi hardware nodes (/dev/i2c-1, /dev/ttyACM*, /dev/video*) and group membership

Options:
  --strict    Exit non-zero if any required core check fails (default: exits non-zero only on core FAIL)
  -h, --help  Show this help message
EOF
}

STRICT=0
for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --strict) STRICT=1 ;;
    *) echo "Unknown argument: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

FAILS=0
WARNS=0
ok()   { printf "  [OK]   %s\n" "$*"; }
warn() { printf "  [WARN] %s\n" "$*"; WARNS=$((WARNS + 1)); }
fail() { printf "  [FAIL] %s\n" "$*"; FAILS=$((FAILS + 1)); }

echo "=== FEF-AI 4SD Environment Doctor ==="
echo "Root: $ROOT"
echo "Host: $(uname -s) $(uname -m)"
echo ""

# 1. Python & .venv
echo "[1/5] Python & Virtual Environment"
if [[ -x "$ROOT/.venv/bin/python" ]]; then
  PY="$ROOT/.venv/bin/python"
  PY_VER="$("$PY" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}.{sys.version_info.micro}")')"
  if "$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 11) else 1)'; then
    ok ".venv Python $PY_VER ($PY)"
  else
    fail ".venv Python $PY_VER is older than required >= 3.11"
  fi
else
  PY="$(command -v python3 || true)"
  fail ".venv/bin/python not found (run: ./scripts/setup/install.sh)"
fi

if [[ -n "${PY:-}" ]]; then
  # Core Python modules
  for entry in \
    "flask:Flask web server" \
    "numpy:NumPy" \
    "cv2:OpenCV" \
    "PIL:Pillow" \
    "requests:requests"; do
    mod="${entry%%:*}"
    desc="${entry#*:}"
    if "$PY" -c "import ${mod}" >/dev/null 2>&1; then
      ok "core module: ${mod} (${desc})"
    else
      fail "missing core module: ${mod} (${desc}) — run: uv sync --dev"
    fi
  done

  # OpenCV contrib CSRT tracker check
  if "$PY" -c "import cv2, sys; ok=any(hasattr(m, 'TrackerCSRT_create') for m in (cv2, getattr(cv2, 'legacy', None)) if m is not None); sys.exit(0 if ok else 1)" >/dev/null 2>&1; then
    ok "OpenCV contrib tracker (TrackerCSRT_create)"
  else
    warn "OpenCV CSRT tracker missing (opencv-contrib-python needed for generic ClickTargeting)"
  fi

  # Dev / test
  if "$PY" -c "import pytest" >/dev/null 2>&1; then
    ok "dev module: pytest"
  else
    warn "dev module missing: pytest — run: uv sync --dev"
  fi

  # Pi hardware modules
  for mod in serial smbus2 gpiozero lgpio; do
    if "$PY" -c "import ${mod}" >/dev/null 2>&1; then
      ok "pi module: ${mod}"
    else
      warn "pi module missing: ${mod} (needed on Raspberry Pi 5 — run: uv sync --extra pi)"
    fi
  done

  # Optional Voice / ML modules
  for entry in \
    "sounddevice:voice" \
    "faster_whisper:voice" \
    "vosk:vosk" \
    "pytesseract:ocr" \
    "ultralytics:yolo/train" \
    "torch:train"; do
    mod="${entry%%:*}"
    extra="${entry#*:}"
    if "$PY" -c "import ${mod}" >/dev/null 2>&1; then
      ok "optional module: ${mod} (${extra})"
    else
      printf "  [INFO] optional module not installed: %s (--extra %s)\n" "$mod" "$extra"
    fi
  done
fi
echo ""

# 2. System binaries
echo "[2/5] System Binaries & Toolchains"
for entry in \
  "uv:Python package manager (https://astral.sh/uv)" \
  "espeak-ng:Fallback TTS engine (apt install espeak-ng)" \
  "aplay:ALSA audio playback for Piper TTS (apt install alsa-utils)" \
  "i2cdetect:I2C bus diagnostics (apt install i2c-tools)"; do
  bin="${entry%%:*}"
  desc="${entry#*:}"
  if command -v "$bin" >/dev/null 2>&1; then
    ok "binary: ${bin} ($(command -v "$bin"))"
  else
    warn "missing binary: ${bin} — ${desc}"
  fi
done

for entry in \
  "piper:Piper neural TTS (./scripts/setup/setup_voice.sh)" \
  "arduino-cli:Arduino UNO CLI (./scripts/setup/setup_arduino.sh)" \
  "wokwi-cli:Wokwi UNO virtual test (./scripts/setup/setup_arduino.sh --with-wokwi)" \
  "cloudflared:Cloudflare HTTPS tunnel (./scripts/setup/setup_tunnel.sh)" \
  "ollama:Local LLM planner (./scripts/setup/setup_ollama.sh)" \
  "npm:Tailwind CSS v4 UI build (./scripts/setup/setup_ui.sh)" \
  "tesseract:Classic OCR fallback (apt install tesseract-ocr)"; do
  bin="${entry%%:*}"
  desc="${entry#*:}"
  if command -v "$bin" >/dev/null 2>&1; then
    ok "optional binary: ${bin} ($(command -v "$bin"))"
  else
    printf "  [INFO] optional binary not installed: %s — %s\n" "$bin" "$desc"
  fi
done
echo ""

# 3. Config, Assets & Offline UI
echo "[3/5] Configuration & Assets"
for req in config.json data/workbench_map.json main/static/assets/app.css; do
  if [[ -s "$ROOT/$req" ]]; then
    ok "present: $req"
  else
    fail "missing or empty: $req"
  fi
done

if [[ -f "$ROOT/.env" ]]; then
  ok "present: .env"
else
  warn "missing .env (copy from .env.example or run ./scripts/setup/install.sh)"
fi
echo ""

# 4. Models
echo "[4/5] Vision & Voice Models (output/models/)"
for m in \
  output/models/vial_detector.onnx \
  output/models/vial_detector.json \
  output/models/vial_detector_ssd.onnx \
  output/models/vial_detector_ssd.json \
  output/models/vial_embedder.onnx \
  output/models/vial_embeddings.npz \
  output/models/printed_digits.onnx \
  output/models/label_crnn.onnx; do
  if [[ -e "$ROOT/$m" ]]; then
    ok "model ready: $m"
  else
    warn "model missing: $m"
  fi
done

if [[ -f "$ROOT/output/models/vial_detector.json" ]]; then
  META_INFO="$(python3 -c "import json; d=json.load(open('$ROOT/output/models/vial_detector.json')); print(f\"version={d.get('version','unknown')} imgsz={d.get('imgsz','?')} classes={d.get('names',[])}\")" 2>/dev/null || true)"
  if [[ -n "$META_INFO" ]]; then
    ok "Stage 1 metadata: $META_INFO"
  fi
fi

if [[ -f "$ROOT/output/models/vial_detector_ssd.json" ]]; then
  BACKUP_META="$(python3 -c "import json; d=json.load(open('$ROOT/output/models/vial_detector_ssd.json')); print(f\"version={d.get('version','unknown')} imgsz={d.get('imgsz','?')} classes={d.get('names',[])}\")" 2>/dev/null || true)"
  if [[ -n "$BACKUP_META" ]]; then
    ok "Stage 1 backup metadata: $BACKUP_META"
  fi
fi

for opt_m in \
  output/models/hand_digits.npz \
  output/models/digit_knn.npz \
  output/models/piper/en_US-lessac-medium.onnx \
  output/models/vosk-model-small-en-us-0.15; do
  if [[ -e "$ROOT/$opt_m" ]]; then
    ok "optional/sim model ready: $opt_m"
  else
    printf "  [INFO] optional/sim model not present: %s\n" "$opt_m"
  fi
done
echo ""

# 5. Hardware interfaces (Linux)
echo "[5/5] Hardware Interfaces"
if [[ "$(uname -s)" == "Linux" ]]; then
  [[ -e /dev/i2c-1 ]] && ok "I2C bus: /dev/i2c-1" || warn "I2C bus /dev/i2c-1 not found"
  SERIAL_DEVS=()
  for d in /dev/ttyACM* /dev/ttyUSB*; do
    [[ -e "$d" ]] && SERIAL_DEVS+=("$d")
  done
  if [[ "${#SERIAL_DEVS[@]}" -gt 0 ]]; then
    ok "Arduino serial: ${SERIAL_DEVS[*]}"
  else
    warn "No /dev/ttyACM* or /dev/ttyUSB* serial device detected"
  fi
  if ls /dev/video* >/dev/null 2>&1; then
    ok "Camera device(s): $(ls /dev/video* 2>/dev/null | tr '\n' ' ')"
  else
    warn "No /dev/video* camera device detected"
  fi
  GROUPS_STR=" $(id -Gn 2>/dev/null || true) "
  MISSING_GRPS=()
  for g in dialout i2c gpio audio video; do
    if getent group "$g" >/dev/null 2>&1 && [[ "$GROUPS_STR" != *" $g "* ]]; then
      MISSING_GRPS+=("$g")
    fi
  done
  if [[ "${#MISSING_GRPS[@]}" -eq 0 ]]; then
    ok "Hardware groups OK ($(id -Gn 2>/dev/null | tr ' ' ','))"
  else
    warn "User '$USER' missing hardware groups: ${MISSING_GRPS[*]} (run ./scripts/setup/setup_pi.sh and re-login)"
  fi
else
  printf "  [INFO] Non-Linux host (%s); skipping Pi /dev hardware checks.\n" "$(uname -s)"
fi

echo ""
echo "=== Summary: ${FAILS} failed, ${WARNS} warnings ==="
if [[ "$FAILS" -gt 0 ]]; then
  echo "Suggested fix: ./scripts/setup/install.sh"
  exit 1
fi
if [[ "$STRICT" -eq 1 && "$WARNS" -gt 0 ]]; then
  exit 1
fi
exit 0
