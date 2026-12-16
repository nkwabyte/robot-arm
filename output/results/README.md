# Model Training & Evaluation Archive (`output/results/`)

Versioned experiment archive for the camera-frame **Stage 1 (`vial` vs `ood`)** detector. Every training run is archived into its own immutable `v<N>_<model>_<imgsz>_<variant>/` directory alongside [`versions.json`](versions.json) so improvements across datasets, hyperparameters, and architectures can be compared directly.

> **Git tracking policy:** `output/results/**` (charts, evaluation samples, metrics JSON/CSV, and reports) is **tracked in Git**. `output/models/` and `output/weigths/` directories stay tracked via `.gitkeep` / `info.md` placeholders while their binary weights (`.pt`, `.onnx`, NCNN models, Roboflow archives) remain gitignored.

---

## Experiment Comparison

| Version | Date | Model | ImgSz | Epochs | Best mAP@0.5 / 50:95 | Real Val (Vial / OOD / FP) | Real Test (Vial / OOD / FP) | Hard-OOD n=40 (Vial / OOD / FP) | ONNX / NCNN | Notes |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| [`v1_yolo26n_416_ood52`](v1_yolo26n_416_ood52/README.md) | 2026-12-16 | `yolo26n.pt` | 416 | 60 | `0.995` / `0.964` | `100%` / `100%` / **0** | `100%` / `100%` / **0** | `100%` / `98.8%` / **0** | `9.26 MB` / `4.69 MB` | Baseline camera-frame Stage 1 vial vs OOD detector with zero workbench synthesis. |

---

## Latest Run Summary (`v1_yolo26n_416_ood52`)

![v1_yolo26n_416_ood52 Summary](v1_yolo26n_416_ood52/charts/eval_summary_chart.png)

- Full report: [`v1_yolo26n_416_ood52/README.md`](v1_yolo26n_416_ood52/README.md)
- Machine-readable registry: [`versions.json`](versions.json)

---

## Archiving New Training Variants

Use `tools/archive_results.py` after any training + export run to archive all charts, evaluation montages, metrics JSON, and update this table automatically:

```bash
uv run --no-sync python tools/archive_results.py \
  --version v2_yolo26n_512_oversample \
  --run-dir runs/vial_ood_yolo26n_v2 \
  --data-dir data/dataset_vial_ood_yolo \
  --notes "Real train oversampling x6, close_mosaic=15, cos_lr=True, harder glass OODs"
```
