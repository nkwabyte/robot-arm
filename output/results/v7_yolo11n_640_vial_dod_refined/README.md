# `v7_yolo11n_640_vial_dod_refined` — Refined 2-Class `Vial` vs `DOD` Stage 1 Detector

- **Date:** 2026-12-18
- **Status:** **Active** (`output/models/vial_detector.onnx` + `output/models/vial_detector.json` + Stage 2 `output/models/printed_digits.onnx`)
- **Dataset:** `data/dataset_vial_dod/data.yaml` (exact 16 Roboflow real images from `RobotArm.v1i.yolo26`: `DOD`, `Vial`; `11` train / `3` valid / `2` test; zero offline augmentation or synthetic images)
- **Refinements vs `v6`:** Balanced batches `batch=6` / `nbs=6`, smoother `lr0=0.0005` + `warmup_epochs=15` + `weight_decay=0.001`, tighter geometric jitter (`scale=0.35`, `translate=0.08`, `degrees=5.0`, `mosaic=0.35`), longer clean tail (`epochs=220`, `close_mosaic=70`), `last.pt` exported to ONNX.

## `v7` vs `v6` Comparison

| Metric | `v6_yolo11n_640_vial_dod` | `v7_yolo11n_640_vial_dod_refined` | Delta |
| :--- | :---: | :---: | :---: |
| Max `val/box_loss` after ep 15 | `5.3487` | **`0.8983`** | **-83.2%** (spike removed) |
| Max `val/cls_loss` after ep 15 | `10.1450` | **`6.7410`** | **-33.6%** |
| Final `train/box_loss` | `0.3269` | **`0.2638`** | **-19.3%** |
| Final `val/box_loss` | `0.3058` | **`0.2302`** | **-24.7%** |
| Best Validation `mAP@0.5` | `0.9950` | **`0.9950`** | `0.0000` |
| Best Validation `mAP@0.5:0.95` | `0.9825` | **`0.9950`** | **+0.0125** |
| All-Split PT Mean Confidence (`52` objs) | `0.9487` (min `0.9002`) | **`0.9601`** (min `0.9168`) | **+0.0114** |
| All-Split PT Mean IoU (`52` objs) | `0.9568` | **`0.9653`** | **+0.0085** |
| Active ONNX Calibration (all `52` objs) | — | **`mean_conf=0.9606` / `min_conf=0.9210` / `mean_iou=0.9712`** | — |

## Stage 1 OpenCV DNN Evaluation (`output/models/vial_detector.onnx`, `conf=0.35`, `imgsz=640`)

| Split | Images | GT Vials | Vial Recall | GT OOD (`DOD`) | OOD Recall | `DOD` -> Vial FP | Background FP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `train` | 11 | 27 | **`100.0%`** | 12 | **`100.0%`** | **0** | **0** |
| `valid` | 3 | 4 | **`100.0%`** | 1 | **`100.0%`** | **0** | **0** |
| `test` | 2 | 6 | **`100.0%`** | 2 | **`100.0%`** | **0** | **0** |

## Artifacts

- Training curves & confusion matrices: [`charts/results.png`](charts/results.png), [`charts/confusion_matrix.png`](charts/confusion_matrix.png), [`charts/BoxPR_curve.png`](charts/BoxPR_curve.png)
- Annotated ONNX predictions on `valid` and `test`: [`samples/`](samples/)
- Full metrics JSON & CSV: [`metrics.json`](metrics.json), [`results.csv`](results.csv)
