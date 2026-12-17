# `v1_yolo26n_416_ood52` — Vial vs OOD Vision Training & Evaluation Results

[← All Training Versions](../README.md)

This report documents the baseline camera-frame **Stage 1 (`vial` vs `ood`)** object detector (`YOLO26n`, `imgsz=416`) paired with **Stage 2 (`DigitCNN`)** printed-digit OCR, trained on indoor tabletop scenes and deployed to Raspberry Pi 4 (ONNX / FP16 NCNN).

> **Git tracking policy:** `output/results/` and all charts, samples, and metrics files under it are **tracked in Git**. `output/models/` and `output/weigths/` directories remain tracked via placeholder files (`.gitkeep` / `info.md`), while their binary weights (`.pt`, `.onnx`, NCNN binaries, Roboflow archives) stay gitignored.

---

## 1. Architecture Overview

| Stage | Model | Purpose | Target |
| :--- | :--- | :--- | :--- |
| **Stage 1** | `YOLO26n` (`416x416`, 2 classes) | Classify camera detections into `0: vial` or `1: ood` before touching anything | ONNX / NCNN (Pi 4 CPU) |
| **Stage 2** | `DigitCNN` (`printed_digits.onnx`) | Read printed vial ID digits **only inside `vial` boxes** (never executed on `ood` boxes) | ONNX (Pi 4 CPU) |

Any non-vial object (`ood`) — even when carrying a white printed/handwritten numbered sticker — is classified as `ood` in Stage 1 and ignored for grasping.

---

## 2. Dataset Composition & OOD Curation

The training and evaluation dataset was built with `tools/build_vial_ood_dataset.py` using purely indoor tabletop + wall camera scenes (no workbench edge-placement synthesis):

| Split / Pool | Images | `vial` Boxes | `ood` Boxes | Source / Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Real Roboflow `train`** | 11 | 27 | 12 | `data/dataset/RobotArm.v1i.coco-segmentation/train` (`Sample1/2/3 -> vial`, `DOD -> ood`) |
| **Real Roboflow `val`** | 3 | 4 | 1 | Untouched held-out Roboflow validation split |
| **Real Roboflow `test`** | 2 | 6 | 2 | Untouched held-out Roboflow test split |
| **Synthetic Tabletop `train`** | 1,000 | 1,302 | 1,480 | Real `train` vial & `DOD` cutouts + **52 curated physical OOD sprites** across 13 categories (`~50%` wearing adversarial numbered white paper stickers `"1, 2, 3, 6, 9, 12, 26, 105"`) |
| **Held-out `test_hard_ood`** | 40 | 14 | 84 | **12 unseen physical OOD sprites** (strictly disjoint from train), 50% with adversarial numbered white labels |

---

## 3. Training Configuration & Convergence

- **Base model / device:** `yolo26n.pt` on Apple M4 Pro (`device=mps`), `imgsz=416`, `epochs=60`, `batch=16`
- **Duration:** `1139.8 s` (`19m 00s` training loop; `19m 24s` including ONNX + NCNN exports)
- **Augmentations:** `mosaic=1.0` (`close_mosaic=10`), `erasing=0.4`, `degrees=8.0`, `translate=0.1`, `scale=0.35`, `fliplr=0.5`, `flipud=0.0` (keeps vials upright), `hsv_h=0.015`, `hsv_s=0.4`, `hsv_v=0.4`

| Checkpoint | Epoch | Precision | Recall | mAP@0.5 | mAP@0.5:0.95 | Val Box Loss | Val Cls Loss |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Best Validation (`best.pt`)** | 49 | `0.9807` | `1.0000` | `0.9950` | `0.9637` | `0.3426` | `0.1310` |
| **Final Epoch (`last.pt`)** | 60 | `0.9576` | `1.0000` | `0.9950` | `0.9140` | `0.4501` | `0.1494` |

Full epoch metrics and run hyperparameters are stored in [`data/results.csv`](data/results.csv), [`data/args.yaml`](data/args.yaml), and [`data/eval_metrics.json`](data/eval_metrics.json).

---

## 4. Training & Validation Charts

### Combined Training & End-to-End Evaluation Summary
![Training and End-to-End Evaluation Summary](charts/eval_summary_chart.png)

### Loss & Metric Progression (60 Epochs)
![Training Curves](charts/training_curves.png)

### Precision-Recall & F1 Confidence Curves
| Precision-Recall (`BoxPR_curve`) | F1-Confidence (`BoxF1_curve`) |
| :---: | :---: |
| ![Box PR Curve](charts/BoxPR_curve.png) | ![Box F1 Curve](charts/BoxF1_curve.png) |

| Precision-Confidence (`BoxP_curve`) | Recall-Confidence (`BoxR_curve`) |
| :---: | :---: |
| ![Box P Curve](charts/BoxP_curve.png) | ![Box R Curve](charts/BoxR_curve.png) |

### Validation Confusion Matrices & Label Distribution
| Confusion Matrix (Counts) | Normalized Confusion Matrix | Training Label Distribution |
| :---: | :---: | :---: |
| ![Confusion Matrix](charts/confusion_matrix.png) | ![Normalized Confusion Matrix](charts/confusion_matrix_normalized.png) | ![Labels Distribution](charts/labels_distribution.jpg) |

---

## 5. End-to-End Camera-Frame Evaluation (`vial_detector.onnx`, `conf=0.35`)

Evaluated across all three suites with `tools/test_vial_frame.py`:

| Suite | Images | Vial TP / GT | Vial Recall | OOD TP / GT | OOD Recall | `OOD -> Vial` FP | `BG -> Vial` FP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Real Roboflow `val`** | 3 | `4 / 4` | **100.0%** | `1 / 1` | **100.0%** | **0** | **0** |
| **Real Roboflow `test`** | 2 | `6 / 6` | **100.0%** | `2 / 2` | **100.0%** | **0** | **0** |
| **Unseen Hard-OOD (`test_hard_ood`)** | 40 | `14 / 14` | **100.0%** | `83 / 84` | **98.81%** | **0** | **0** |

### Visual Test Samples

#### Real Roboflow Validation (`samples/eval_real_val.jpg`)
![Real Val Evaluation](samples/eval_real_val.jpg)

#### Real Roboflow Test (`samples/eval_real_test.jpg`)
![Real Test Evaluation](samples/eval_real_test.jpg)

#### Unseen Hard-OOD Frames with Adversarial Numbered Stickers (`samples/eval_hard_ood.jpg`)
![Hard OOD Evaluation](samples/eval_hard_ood.jpg)

#### YOLO Validation Ground Truth vs Predictions (`val_batch0`)
| Validation Ground Truth | Validation Predictions |
| :---: | :---: |
| ![Val Ground Truth](samples/val_ground_truth.jpg) | ![Val Predictions](samples/val_predictions.jpg) |

#### Curated Physical OOD Pool & Training Mosaic Sample
| Curated OOD Sprites (`52 train + 12 unseen`) | Sample Training Batch (`train_batch0`) |
| :---: | :---: |
| ![Curated OOD Sprites](samples/ood_curated_sprites.jpg) | ![Training Batch Sample](samples/train_batch_sample.jpg) |

---

## 6. Exported Deployment Artifacts (Gitignored Binaries in `output/models/`)

| File / Directory | Size | Role |
| :--- | :---: | :--- |
| `output/models/vial_detector.pt` | 5.11 MB | Best `YOLO26n` PyTorch checkpoint (`epoch 49`) |
| `output/models/vial_detector.onnx` | 9.26 MB | ONNX inference model (`imgsz=416`) |
| `output/models/vial_detector_ncnn_model/` | 4.69 MB | FP16 NCNN model (`2.264 GFLOPs`) for Raspberry Pi 4 CPU |
| `output/models/printed_digits.onnx` | 0.09 MB | 3-layer `DigitCNN` for vial number recognition |

---

## 7. Reproduction Commands

```bash
# 1. Build clean indoor tabletop + adversarial-OOD dataset
uv run --no-sync python tools/build_vial_ood_dataset.py --synth 1000 --hard-ood 40 --seed 42

# 2. Train YOLO26n on Apple Silicon (MPS) and export ONNX + FP16 NCNN
PYTORCH_ENABLE_MPS_FALLBACK=1 uv run --no-sync python tools/train_yolo.py \
  --data data/dataset_vial_ood_yolo/data.yaml --model yolo26n.pt --imgsz 416 \
  --epochs 60 --batch 16 --device mps --name vial_ood_yolo26n \
  --out output/models/vial_detector.pt --export onnx

# 3. Evaluate end-to-end (Stage 1 vial/ood + Stage 2 printed digit OCR)
uv run --no-sync python tools/test_vial_frame.py \
  --source data/dataset_vial_ood_yolo/images/test_hard_ood \
  --labels-dir data/dataset_vial_ood_yolo/labels/test_hard_ood

# 4. Run full verification test suite
./scripts/check.sh
```
