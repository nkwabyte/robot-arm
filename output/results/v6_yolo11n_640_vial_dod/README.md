# `v6_yolo11n_640_vial_dod` — 2-Class `Vial` vs `DOD` Stage 1 + Printed Digit Reader Stage 2

- **Date:** 2026-12-18
- **Dataset:** `data/dataset_vial_dod/data.yaml` (exact 16 Roboflow real images from `RobotArm.v1i.yolo26` remapped to 2 classes: `DOD`, `Vial` (`Sample1`–`3`); `11` train / `3` valid / `2` test; zero synthetic images or offline augmentation)
- **Base model:** `output/results/yolo11n.pt` @ `640×640` (`epochs=200`, `batch=4`, `nbs=4`, `AdamW`, `lr0=0.0008`, `warmup_epochs=10`, `cos_lr`, `erasing=0.0`, `fliplr=0.5`, `flipud=0.0`, `cls=1.0`, `close_mosaic=50`; `last.pt` exported to ONNX)
- **Deployed artifacts:** `output/models/vial_detector.onnx` (`10.11 MB`) + `output/models/vial_detector.json` + Stage 2 `output/models/printed_digits.onnx` (`DigitCNN` covering all 123 workbench IDs)

## `v6` vs `v5` & `v4` Comparison

| Metric | `v4_final_vials_only` | `v5_yolo11n_640_tuned` | `v6_yolo11n_640_vial_dod` |
| :--- | :---: | :---: | :---: |
| Best Validation `mAP@0.5` | `0.6219` | `0.8706` | **`0.9950`** |
| Best Validation `mAP@0.5:0.95` | `0.5410` | `0.8209` | **`0.9825`** |
| Validation `Precision` / `Recall` | `0.607` / `0.692` | `0.741` / `0.750` | **`0.979` / `1.000`** |
| Supports all `123` Workbench Labels | No (`Sample1`–`3` only) | No (`Sample1`–`3` only) | **Yes** (`Vial` + Stage 2 CNN) |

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
