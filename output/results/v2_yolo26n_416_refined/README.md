# `v2_yolo26n_416_refined` — Vial vs OOD Vision Training & Evaluation Results

[← All Training Versions](../README.md)

**Notes:** Refined v2: 120-img val split, 8x real oversampling, AdamW+cos_lr, batch=32, mosaic=0.65, close_mosaic=20, erasing=0.15, ONNX NMS dedup.

## 1. Training Configuration & Convergence

- **Base model:** `yolo26n.pt` (`imgsz=416`, `epochs=80`)
- **Duration:** `1513.0 s`

| Checkpoint | Epoch | Precision | Recall | mAP@0.5 | mAP@0.5:0.95 | Val Box Loss | Val Cls Loss |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Best Validation (`best.pt`)** | 68 | `0.9664` | `0.9596` | `0.9819` | `0.9161` | `0.4048` | `0.2245` |
| **Final Epoch (`last.pt`)** | 80 | `0.9707` | `0.9577` | `0.9821` | `0.9140` | `0.4078` | `0.2237` |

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

- `vial_detector.pt`: `5.11 MB`
- `vial_detector.onnx`: `9.26 MB`
- `vial_detector_ncnn_model`: `4.69 MB`
- `printed_digits.onnx`: `0.09 MB`
