# Model Training & Evaluation Archive (`output/results/`)

Versioned experiment archive for the camera-frame **Stage 1 (`vial` vs `ood`)** detector. Every training run is archived into its own `v<N>_<model>_<imgsz>_<variant>/` directory alongside [`versions.json`](versions.json) so improvements across datasets, hyperparameters, and architectures can be compared directly.

> **Git tracking policy:** `output/results/**` (charts, evaluation samples, metrics JSON/CSV, and reports) is **tracked in Git**. `output/models/` and `output/weigths/` directories stay tracked via `.gitkeep` / `info.md` placeholders while their binary weights (`.pt`, `.onnx`, NCNN models, Roboflow archives) remain gitignored.

---

## Experiment Comparison

| Version | Date | Model | ImgSz | Epochs | Best mAP@0.5 / 50:95 | Real Val (Vial / OOD / FP) | Real Test (Vial / OOD / FP) | Hard-OOD (Vial / OOD / FP) | ONNX / NCNN | Notes |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| [`v1_yolo26n_416_ood52`](v1_yolo26n_416_ood52/README.md) | 2026-12-16 | `yolo26n.pt` | 416 | 60 | `0.995` / `0.964` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | `100.0%` / `98.8%` / **0** (n=40) | `9.26 MB` / `4.69 MB` | Baseline camera-frame Stage 1 vial vs OOD detector with zero workbench synthesis. |
| [`v2_yolo26n_416_refined`](v2_yolo26n_416_refined/README.md) | 2026-12-16 | `yolo26n.pt` | 416 | 80 | `0.982` / `0.916` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | `100.0%` / `98.8%` / **0** (n=40) | `9.26 MB` / `4.69 MB` | Refined v2: 120-img val split, 8x real oversampling, AdamW+cos_lr, batch=32, mosaic=0.65, close_mosaic=20, erasing=0.15, ONNX NMS dedup. |
| [`v3_yolo11n_512_refined`](v3_yolo11n_512_refined/README.md) | 2026-12-16 | `yolo11n.pt` | 512 | 80 | `0.993` / `0.934` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | `100.0%` / `98.8%` / **0** (n=40) | `10.06 MB` / `5.09 MB` | v3: YOLO11n@512 (native NMS), visibility>=45% occlusion filter, 45% printed vials, cls=0.8, 1500 synth + 10x real. |
| [`v4_final_vials_only`](v4_final_vials_only/README.md) | 2026-12-17 | `yolo11n.pt` | 640 | 200 | `0.622` / `0.541` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | — | `10.12 MB` / — | Single final model trained directly on `RobotArm.v1i.yolo26` (`DOD`, `Sample1`–`3`, `fliplr=0.0`, no offline aug/OOD); `last.pt` ONNX deployed solo to Raspberry Pi 5. |
| [`v5_yolo11n_640_tuned`](v5_yolo11n_640_tuned/README.md) | 2026-12-17 | `yolo11n.pt` | 640 | 200 | `0.871` / `0.821` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | — | `10.12 MB` / — | Tuned `nbs=4`, `lr0=0.0008`, `warmup=10`, `erasing=0.0`, `cls=1.5`, `close_mosaic=50`: +0.280 mAP50-95, 100% train & test Sample IDs, 75% val Sample IDs. |
| [`v6_yolo11n_640_vial_dod`](v6_yolo11n_640_vial_dod/README.md) | 2026-12-18 | `yolo11n.pt` | 640 | 200 | `0.995` / `0.983` | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | — | `10.11 MB` / — | 2-class `Vial` vs `DOD` Stage 1 + Stage 2 `printed_digits.onnx` CNN (all 123 labels); `mAP50=0.995`, `mAP50-95=0.983`, `0` FP across all splits. |
| [`v7_yolo11n_640_vial_dod_refined`](v7_yolo11n_640_vial_dod_refined/README.md) | 2026-12-18 | `yolo11n.pt` | 640 | 220 | `0.995` / **`0.995`** | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | — | `10.11 MB` / — | Refined `batch=6/nbs=6`, `lr0=0.0005`, `warmup=15`, `close_mosaic=70`: eliminates val spike (-83% max box), `mAP50-95=0.995`, ONNX `mean_iou=0.971`. |
| [`backup_ssdlite320_mobilenetv3`](backup_ssdlite320_mobilenetv3/README.md) | 2026-12-18 | `ssdlite320_mobilenet_v3_large` | 320 | 140 | `0.995` / — | `100.0%` / `100.0%` / **0** | `100.0%` / `100.0%` / **0** | — | `8.55 MB` / — | **Backup non-YOLO Stage 1 detector:** custom vial anchors `[0.10..1.0]`, `SSDMatcher(0.40)`, baked Layout B ONNX (`16.15 ms` CPU), `0` FP on val & test. |

---

## Latest Run Summary (`v7_yolo11n_640_vial_dod_refined`)

![v7_yolo11n_640_vial_dod_refined Results](v7_yolo11n_640_vial_dod_refined/charts/results.png)

- Full report: [`v7_yolo11n_640_vial_dod_refined/README.md`](v7_yolo11n_640_vial_dod_refined/README.md)
- Backup model report: [`backup_ssdlite320_mobilenetv3/README.md`](backup_ssdlite320_mobilenetv3/README.md)
- Machine-readable registry: [`versions.json`](versions.json)
