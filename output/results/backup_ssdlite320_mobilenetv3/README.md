# `backup_ssdlite320_mobilenetv3_vial_dod` — Backup Stage 1 Detector (`SSDLite320-MobileNetV3-Large`)

- **Date:** 2026-12-18 | **Device:** `mps` | **Duration:** `189.71 s` (`best_epoch=70/140`)
- **Dataset:** `data/dataset_vial_dod/data.yaml` (`11` train, `3` valid, `2` test; `nc=2: ['DOD', 'Vial']`)
- **Anchors & Matcher:** Custom vial-matched scales `[0.10, 0.16, 0.24, 0.36, 0.54, 0.76, 1.0]`, `SSDMatcher(0.40)`
- **ONNX Parity (`cv2.dnn` vs PyTorch):** `prob_max_diff=7.71e-07`, `box_max_diff_px=2.44e-04` | **CPU Latency:** `16.15 ms` | **Size:** `8.55 MB`

## Split Evaluation (`OnnxBoxBackend`, `conf=0.35`)

| Split | mAP@50 | F1 | Vial Recall | DOD Recall | DOD→Vial FP | Mean IoU |
|---|---:|---:|---:|---:|---:|---:|
| Train | `0.995` | `1.0` | `27/27` (`100.0%`) | `12/12` (`100.0%`) | **0** | `0.918` |
| Valid | `0.995` | `1.0` | `4/4` (`100.0%`) | `1/1` (`100.0%`) | **0** | `0.8237` |
| Test (unseen) | `0.995` | `1.0` | `6/6` (`100.0%`) | `2/2` (`100.0%`) | **0** | `0.8754` |
| Test + Embedder | `0.995` | `1.0` | `6/6` (`100.0%`) | `2/2` (`100.0%`) | **0** | `0.8754` |

## Comparison vs. Primary Detector (`v7_yolo11n_640_vial_dod_refined`)

| Metric | Primary (`YOLO11n@640`) | Backup (`SSDLite320-MobileNetV3`) |
|---|---:|---:|
| ONNX Size | `10.11 MB` | `8.55 MB` |
| Input Size | `640px` | `320px` |
| Test Vial Recall | `100.0%` | `100.0%` |
| Test DOD→Vial FP | **0** | **0** |

## Artifacts
- Training curves: `charts/training_curves.png`
- Validation predictions: `samples/val_predictions.jpg`
- Test predictions: `samples/test_predictions.jpg`
- Epoch log & metrics: `results.csv`, `metrics.json`
