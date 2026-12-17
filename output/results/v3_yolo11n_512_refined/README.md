# `v3_yolo11n_512_refined` — Vial vs OOD Vision Training & Evaluation Results

[← All Training Versions](../README.md)

**Notes:** v3: YOLO11n@512 (native NMS), visibility>=45% occlusion filter, 45% printed vials, cls=0.8, 1500 synth + 10x real.

## 1. Training Configuration & Convergence

- **Base model:** `yolo11n.pt` (`imgsz=512`, `epochs=80`)
- **Duration:** `2423.4 s`

| Checkpoint | Epoch | Precision | Recall | mAP@0.5 | mAP@0.5:0.95 | Val Box Loss | Val Cls Loss |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Best Validation (`best.pt`)** | 70 | `0.9921` | `0.9817` | `0.9929` | `0.9338` | `0.3294` | `0.3693` |
| **Final Epoch (`last.pt`)** | 80 | `0.9894` | `0.9782` | `0.9891` | `0.9229` | `0.3264` | `0.3728` |

Raw metrics: [`data/results.csv`](data/results.csv), [`data/args.yaml`](data/args.yaml), [`data/eval_metrics.json`](data/eval_metrics.json).

## 2. Training & Validation Charts

![Training & Evaluation Summary](charts/eval_summary_chart.png)

![Training Curves](charts/training_curves.png)

| Box PR Curve | Box F1 Curve |
| :---: | :---: |
| ![Box PR](charts/BoxPR_curve.png) | ![Box F1](charts/BoxF1_curve.png) |

| Confusion Matrix | Normalized Confusion Matrix |
| :---: | :---: |
| ![Confusion Matrix](charts/confusion_matrix.png) | ![Normalized Confusion Matrix](charts/confusion_matrix_normalized.png) |

## 3. End-to-End Camera-Frame Evaluation (`conf=0.35`)

| Suite | Images | Vial TP / GT | Vial Recall | OOD TP / GT | OOD Recall | `OOD -> Vial` FP | `BG -> Vial` FP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Real Roboflow `val`** | 3 | `4 / 4` | **100.0%** | `1 / 1` | **100.0%** | **0** | **0** |
| **Real Roboflow `test`** | 2 | `6 / 6` | **100.0%** | `2 / 2` | **100.0%** | **0** | **0** |
| **Unseen Hard-OOD (`test_hard_ood`)** | 40 | `14 / 14` | **100.0%** | `83 / 84` | **98.8%** | **0** | **0** |

### Visual Samples

#### `val_ground_truth.jpg`
![val_ground_truth.jpg](samples/val_ground_truth.jpg)

#### `val_predictions.jpg`
![val_predictions.jpg](samples/val_predictions.jpg)

#### `train_batch_sample.jpg`
![train_batch_sample.jpg](samples/train_batch_sample.jpg)

#### `eval_real_val.jpg`
![eval_real_val.jpg](samples/eval_real_val.jpg)

#### `eval_real_test.jpg`
![eval_real_test.jpg](samples/eval_real_test.jpg)

#### `eval_hard_ood.jpg`
![eval_hard_ood.jpg](samples/eval_hard_ood.jpg)

## 4. Artifact Sizes (Gitignored in `output/models/`)

- `vial_detector.pt`: `5.20 MB`
- `vial_detector.onnx`: `10.06 MB`
- `vial_detector_ncnn_model`: `5.09 MB`
- `printed_digits.onnx`: `0.09 MB`
