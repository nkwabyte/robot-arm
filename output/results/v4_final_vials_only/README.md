# `v4_final_vials_only` — Single Final Vial Model (`RobotArm.v1i.yolo26`)

- **Date:** 2026-12-17
- **Dataset:** `data/dataset/RobotArm.v1i.yolo26/data.yaml` (11 train / 3 valid / 2 test real images; 4 classes: `DOD`, `Sample1`, `Sample2`, `Sample3`; zero offline augmentation, zero synthetic dataset generation, zero extra OOD dataset)
- **Base model:** `output/results/yolo11n.pt` @ `640×640` (`epochs=200`, `AdamW`, `lr0=0.002`, `cos_lr`, `fliplr=0.0`, `flipud=0.0`, `last.pt` exported to ONNX)
- **Deployed artifacts:** `output/models/vial_detector.onnx` (`10.12 MB`) + `output/models/vial_detector.json` (single-model hardware pipeline on Raspberry Pi 5; no secondary OCR/digit model)

## OpenCV DNN Evaluation (`output/models/vial_detector.onnx`, `conf=0.35`, `imgsz=640`)

| Split | Images | GT Vials | Vial Recall | Sample1-3 Exact ID | GT OOD (`DOD`) | OOD Recall | `DOD` -> Vial FP | Background FP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `train` | 11 | 27 | `100.0%` | `77.8%` | 12 | `100.0%` | **0** | 1 |
| `valid` | 3 | 4 | `100.0%` | `50.0%` | 1 | `100.0%` | **0** | **0** |
| `test` | 2 | 6 | `100.0%` | `100.0%` | 2 | `100.0%` | **0** | **0** |

## Artifacts

- Training curves & confusion matrices: [`charts/results.png`](charts/results.png), [`charts/confusion_matrix.png`](charts/confusion_matrix.png), [`charts/BoxPR_curve.png`](charts/BoxPR_curve.png)
- Annotated ONNX predictions on `valid` and `test`: [`samples/`](samples/)
- Full metrics JSON & CSV: [`metrics.json`](metrics.json), [`results.csv`](results.csv)
