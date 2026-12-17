# `v5_yolo11n_640_tuned` — Fine-Tuned Single Final Vial Model (`RobotArm.v1i.yolo26`)

- **Date:** 2026-12-17
- **Dataset:** `data/dataset/RobotArm.v1i.yolo26/data.yaml` (11 train / 3 valid / 2 test real images; 4 classes: `DOD`, `Sample1`, `Sample2`, `Sample3`; zero offline augmentation, zero synthetic dataset generation, zero extra OOD dataset)
- **Base model:** `output/results/yolo11n.pt` @ `640×640` (`epochs=200`, `batch=4`, `nbs=4`, `AdamW`, `lr0=0.0008`, `warmup_epochs=10`, `cos_lr`, `erasing=0.0`, `fliplr=0.0`, `flipud=0.0`, `cls=1.5`, `close_mosaic=50`; `last.pt` exported to ONNX)
- **Deployed artifacts:** `output/models/vial_detector.onnx` (`10.12 MB`) + `output/models/vial_detector.json`

## `v5` vs `v4` Comparison

| Metric | `v4_final_vials_only` | `v5_yolo11n_640_tuned` | Delta |
| :--- | :---: | :---: | :---: |
| Best Validation `mAP@0.5` | `0.6219` (ep 131) | **`0.8706`** (ep 160) | `+0.2487` |
| Best Validation `mAP@0.5:0.95` | `0.5410` (ep 131) | **`0.8209`** (ep 160) | `+0.2799` |
| Final Epoch `val/box_loss` / `val/cls_loss` | `0.685` / `4.149` | **`0.372`** / **`2.045`** | `-45.7%` / `-50.7%` |
| Final Epoch `train/box_loss` / `train/cls_loss` | `0.591` / `2.427` | **`0.392`** / **`1.141`** | `-33.7%` / `-53.0%` |
| ONNX `train` Sample1–3 Exact ID | `77.8%` (`1` bg FP) | **`100.0%`** (`0` bg FP) | `+22.2%` |
| ONNX `valid` Sample1–3 Exact ID | `50.0%` | **`75.0%`** | `+25.0%` |
| ONNX `test` Vial / OOD / Sample1–3 ID / FP | `100%` / `100%` / `100%` / `0` | **`100%` / `100%` / `100%` / `0`** | — |

## OpenCV DNN Evaluation (`output/models/vial_detector.onnx`, `conf=0.35`, `imgsz=640`)

| Split | Images | GT Vials | Vial Recall | Sample1–3 Exact ID | GT OOD (`DOD`) | OOD Recall | `DOD` -> Vial FP | Background FP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `train` | 11 | 27 | `100.0%` | `100.0%` | 12 | `100.0%` | **0** | **0** |
| `valid` | 3 | 4 | `100.0%` | `75.0%` | 1 | `100.0%` | **0** | **0** |
| `test` | 2 | 6 | `100.0%` | `100.0%` | 2 | `100.0%` | **0** | **0** |

## Artifacts

- Training curves & confusion matrices: [`charts/results.png`](charts/results.png), [`charts/confusion_matrix.png`](charts/confusion_matrix.png), [`charts/BoxPR_curve.png`](charts/BoxPR_curve.png)
- Annotated ONNX predictions on `valid` and `test`: [`samples/`](samples/)
- Full metrics JSON & CSV: [`metrics.json`](metrics.json), [`results.csv`](results.csv)
