#!/usr/bin/env bash
# End-to-end local ML training & evaluation pipeline (Apple Silicon MPS / GPU / CPU).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/dev/train_pipeline.sh [options]

Runs the full 3-stage perception build pipeline using `.venv/bin/python`:
  1. Extract workbench map (tools/data/extract_workbench_map.py)
  2. Prepare 2-class Vial vs DOD dataset from Roboflow export (tools/data/prepare_vial_dod_dataset.py)
  3. Train Stage 1 YOLO11n Vial vs DOD detector -> ONNX + JSON (tools/train/train_yolo.py)
  4. Train Stage 2 3-layer DigitCNN -> ONNX (tools/train/train_printed_cnn.py)
  5. Evaluate end-to-end 3-stage pipeline (tools/eval/evaluate_vial_pipeline.py)

Options:
  --device DEV        PyTorch device: mps, cpu, 0 (default: auto-detect mps on Apple Silicon)
  --model PT          Base YOLO model (default: output/results/yolo11n.pt)
  --epochs N          YOLO training epochs (default: 220)
  --cnn-epochs N      DigitCNN epochs (default: 35)
  --skip-dataset      Skip map extraction and dataset build
  --skip-yolo         Skip Stage 1 YOLO training
  --skip-cnn          Skip Stage 2 DigitCNN training
  --skip-eval         Skip final end-to-end evaluation
  -h, --help          Show this help message
EOF
}

DEVICE=""
MODEL="output/results/yolo11n.pt"
EPOCHS="220"
CNN_EPOCHS="35"
SKIP_DATASET=0
SKIP_YOLO=0
SKIP_CNN=0
SKIP_EVAL=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --device) DEVICE="$2"; shift 2 ;;
    --model) MODEL="$2"; shift 2 ;;
    --epochs) EPOCHS="$2"; shift 2 ;;
    --cnn-epochs) CNN_EPOCHS="$2"; shift 2 ;;
    --skip-dataset) SKIP_DATASET=1; shift ;;
    --skip-yolo) SKIP_YOLO=1; shift ;;
    --skip-cnn) SKIP_CNN=1; shift ;;
    --skip-eval) SKIP_EVAL=1; shift ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -x "$ROOT/.venv/bin/python" ]]; then
  PY="$ROOT/.venv/bin/python"
else
  PY="$(command -v python3)"
fi

if [[ -z "$DEVICE" ]]; then
  DEVICE="$("$PY" -c "import torch; print('mps' if getattr(torch.backends, 'mps', None) and torch.backends.mps.is_available() else 'cpu')" 2>/dev/null || echo cpu)"
fi

export PYTORCH_ENABLE_MPS_FALLBACK=1
echo "[train] Device=$DEVICE Model=$MODEL YOLO_epochs=$EPOCHS CNN_epochs=$CNN_EPOCHS"

if [[ "$SKIP_DATASET" -eq 0 ]]; then
  "$PY" tools/data/extract_workbench_map.py
  "$PY" tools/data/prepare_vial_dod_dataset.py
fi

if [[ "$SKIP_YOLO" -eq 0 ]]; then
  "$PY" tools/train/train_yolo.py \
    --data data/dataset_vial_dod/data.yaml \
    --model "$MODEL" \
    --imgsz 640 \
    --batch 6 \
    --nbs 6 \
    --epochs "$EPOCHS" \
    --device "$DEVICE" \
    --optimizer AdamW \
    --lr0 0.0005 \
    --lrf 0.01 \
    --weight-decay 0.001 \
    --warmup-epochs 15 \
    --cos-lr \
    --erasing 0.0 \
    --fliplr 0.5 \
    --degrees 5.0 \
    --scale 0.35 \
    --translate 0.08 \
    --hsv-h 0.01 \
    --hsv-s 0.3 \
    --hsv-v 0.3 \
    --mosaic 0.35 \
    --close-mosaic 70 \
    --cls 1.0 \
    --patience 0 \
    --name v7_yolo11n_640_vial_dod_refined \
    --out output/models/vial_detector.pt \
    --export onnx
fi

if [[ "$SKIP_CNN" -eq 0 ]]; then
  "$PY" tools/train/train_printed_cnn.py --device "$DEVICE" --epochs "$CNN_EPOCHS" --evaluate
fi

if [[ "$SKIP_EVAL" -eq 0 ]]; then
  "$PY" tools/eval/evaluate_vial_pipeline.py --out output/e2e_vial_pipeline.jpg
fi

echo "[train] Complete."
