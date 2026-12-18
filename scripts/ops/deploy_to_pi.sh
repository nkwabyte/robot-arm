#!/usr/bin/env bash
# Deploy robot code, compiled Tailwind assets, and exported inference models to a Raspberry Pi 5.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/ops/deploy_to_pi.sh <user@host> [remote_dir] [--restart] [--dry-run]

Syncs code, compiled UI assets (main/static/assets/app.css), workbench map,
and exported Raspberry Pi inference models via rsync while excluding .venv,
raw datasets, PyTorch .pt checkpoints, node_modules, runs/, and .env.

Defaults:
  remote_dir   /home/pi/robot-arm
Options:
  --restart    Restart `fef4sd-robot` systemd service on the Pi after syncing
  --dry-run    Preview transferred files without writing to the remote host
EOF
}

TARGET=""
REMOTE_DIR="/home/pi/robot-arm"
RESTART=0
DRY_RUN=0

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --restart) RESTART=1 ;;
    --dry-run) DRY_RUN=1 ;;
    *@*) TARGET="$arg" ;;
    *) REMOTE_DIR="$arg" ;;
  esac
done

if [[ -z "$TARGET" ]]; then
  echo "Error: <user@host> target required." >&2
  usage >&2
  exit 2
fi

if [[ ! -s "$ROOT/main/static/assets/app.css" ]]; then
  echo "[deploy] Building missing app.css..."
  "$ROOT/scripts/dev/build_ui.sh"
fi

RSYNC_OPTS=(-avz --delete)
if [[ "$DRY_RUN" -eq 1 ]]; then
  RSYNC_OPTS+=(--dry-run)
fi

RSYNC_EXCLUDES=(
  --exclude='.git/'
  --exclude='.venv/'
  --exclude='.pytest_cache/'
  --exclude='__pycache__/'
  --exclude='node_modules/'
  --exclude='runs/'
  --exclude='.env'
  --exclude='.DS_Store'
  --exclude='*.pt'
  --exclude='output/models/'
  --exclude='output/weigths/'
  --exclude='output/weights/'
  --exclude='data/logs/'
  --exclude='data/robot.db*'
  --exclude='data/dataset/'
  --exclude='data/dataset_yolo/'
  --exclude='data/dataset_vial_yolo/'
  --exclude='data/dataset_vial_dod/'
  --exclude='data/files/'
)

echo "[deploy] Syncing codebase -> ${TARGET}:${REMOTE_DIR}/"
rsync "${RSYNC_OPTS[@]}" "${RSYNC_EXCLUDES[@]}" "$ROOT/" "${TARGET}:${REMOTE_DIR}/"

# Explicitly push the hardware ONNX/NPZ models (Stage 1 YOLO, Embedder verifier, Stage 2 OCR)
MODEL_FILES=()
for item in \
  output/models/vial_detector.onnx \
  output/models/vial_detector.json \
  output/models/vial_detector_ssd.onnx \
  output/models/vial_detector_ssd.json \
  output/models/vial_embedder.onnx \
  output/models/vial_embeddings.npz \
  output/models/printed_digits.onnx \
  output/models/label_crnn.onnx; do
  if [[ -e "$ROOT/$item" ]]; then
    MODEL_FILES+=("$item")
  fi
done

if [[ "${#MODEL_FILES[@]}" -gt 0 ]]; then
  echo "[deploy] Syncing ${#MODEL_FILES[@]} inference model artifact(s)..."
  rsync "${RSYNC_OPTS[@]}" -R "${MODEL_FILES[@]}" "${TARGET}:${REMOTE_DIR}/"
fi

if [[ "$RESTART" -eq 1 && "$DRY_RUN" -eq 0 ]]; then
  echo "[deploy] Restarting fef4sd-robot service on ${TARGET}..."
  ssh "$TARGET" "sudo systemctl restart fef4sd-robot && sudo systemctl status --no-pager -n 10 fef4sd-robot"
fi

echo "[deploy] Done."
