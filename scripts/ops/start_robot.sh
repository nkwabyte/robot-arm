#!/usr/bin/env bash
# Production launcher for the physical FEF-AI4SD Raspberry Pi 5 robot.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/ops/start_robot.sh [run.py options...]

Loads .env (if present), applies Raspberry Pi 5 threading caps, runs non-fatal
hardware & model preflight checks, and launches run.py with .venv/bin/python.

Examples:
  scripts/ops/start_robot.sh
  scripts/ops/start_robot.sh --port 8080 --console
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

if [[ -f "$ROOT/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$ROOT/.env"
  set +a
fi

export PYTHONUNBUFFERED="${PYTHONUNBUFFERED:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-3}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-3}"

# Non-fatal hardware & model preflight summary
warn() { echo "[preflight] WARN: $*" >&2; }
info() { echo "[preflight] $*"; }

if [[ ! -e /dev/i2c-1 ]]; then
  warn "I2C bus /dev/i2c-1 not found (PCA9685 servos will be disabled unless enabled in raspi-config)"
else
  info "I2C OK (/dev/i2c-1)"
fi

SERIAL_DEVS=()
for d in /dev/ttyACM* /dev/ttyUSB*; do
  [[ -e "$d" ]] && SERIAL_DEVS+=("$d")
done
if [[ "${#SERIAL_DEVS[@]}" -gt 0 ]]; then
  info "Arduino serial device(s): ${SERIAL_DEVS[*]}"
else
  warn "No /dev/ttyACM* or /dev/ttyUSB* serial device detected"
fi

if ls /dev/video* >/dev/null 2>&1; then
  info "Camera device(s): $(ls /dev/video* 2>/dev/null | tr '\n' ' ')"
else
  warn "No /dev/video* camera device detected"
fi

for req in \
  "$ROOT/output/models/vial_detector.onnx" \
  "$ROOT/output/models/vial_detector.json" \
  "$ROOT/output/models/vial_detector_ssd.onnx" \
  "$ROOT/output/models/vial_detector_ssd.json" \
  "$ROOT/output/models/vial_embedder.onnx" \
  "$ROOT/output/models/vial_embeddings.npz" \
  "$ROOT/output/models/printed_digits.onnx" \
  "$ROOT/output/models/label_crnn.onnx"; do
  if [[ -e "$req" ]]; then
    info "Model ready: ${req#"$ROOT/"}"
  else
    warn "Model missing: ${req#"$ROOT/"} (needed when vision.detector='vial')"
  fi
done

if [[ -f "$ROOT/output/models/vial_detector.json" ]]; then
  META_INFO="$(python3 -c "import json; d=json.load(open('$ROOT/output/models/vial_detector.json')); print(f\"Stage 1 {d.get('version','unknown')} ({d.get('imgsz','?')}px, classes={d.get('names',[])})\")" 2>/dev/null || true)"
  if [[ -n "$META_INFO" ]]; then
    info "Active vision metadata: $META_INFO"
  fi
fi

if [[ -f "$ROOT/output/models/vial_detector_ssd.json" ]]; then
  BACKUP_META="$(python3 -c "import json; d=json.load(open('$ROOT/output/models/vial_detector_ssd.json')); print(f\"Backup {d.get('version','unknown')} ({d.get('imgsz','?')}px, classes={d.get('names',[])})\")" 2>/dev/null || true)"
  if [[ -n "$BACKUP_META" ]]; then
    info "Backup vision metadata: $BACKUP_META"
  fi
fi

if [[ -x "$ROOT/.venv/bin/python" ]]; then
  PY="$ROOT/.venv/bin/python"
else
  PY="$(command -v python3)"
fi

info "Mode: HARDWARE (live data only — simulated slots & floor guide disabled)"
exec "$PY" "$ROOT/run.py" "$@"
