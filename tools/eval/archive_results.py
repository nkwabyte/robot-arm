#!/usr/bin/env python3
"""Archive a completed YOLO training run into a versioned `output/results/<version>/` folder.

Copies Ultralytics training plots and logs, evaluates the exported ONNX detector across
Real Val, Real Test, and Held-out Unseen Hard-OOD suites, generates the 3-panel
`eval_summary_chart.png`, writes `<version>/README.md` + `data/eval_metrics.json`,
and updates `output/results/versions.json` and the top-level `output/results/README.md`.

Usage:
    uv run --no-sync python tools/archive_results.py \
      --version v2_yolo26n_512_oversample \
      --run-dir runs/vial_ood_yolo26n_v2 \
      --notes "Real train oversampling x6, cos_lr=True, close_mosaic=15"
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

RESULTS_ROOT = ROOT / "output" / "results"


def _dir_size_mb(path: Path) -> float:
    if path.is_dir():
        total = sum(f.stat().st_size for f in path.rglob("*") if f.is_file())
        return round(total / (1024 * 1024), 2)
    return round(path.stat().st_size / (1024 * 1024), 2) if path.exists() else 0.0


def _parse_args_yaml(path: Path) -> dict[str, str]:
    parsed: dict[str, str] = {}
    if not path.exists():
        return parsed
    for line in path.read_text(encoding="utf-8").splitlines():
        if ":" not in line or line.lstrip().startswith("#"):
            continue
        k, v = line.split(":", 1)
        parsed[k.strip()] = v.strip()
    return parsed


def _load_results_csv(csv_path: Path) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    with csv_path.open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            rows.append({k.strip(): float(v) for k, v in row.items()})
    if not rows:
        raise ValueError(f"No rows found in {csv_path}")
    return rows


def _plot_summary(rows: list[dict[str, float]], suites: dict[str, dict], best_m5095: float, out_png: Path, title: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.font_manager as fm
    if hasattr(fm, "_get_macos_fonts"):
        fm._get_macos_fonts = lambda: []
    import matplotlib.pyplot as plt
    import numpy as np

    epochs = [int(r["epoch"]) for r in rows]
    tr_box = [r["train/box_loss"] for r in rows]
    va_box = [r["val/box_loss"] for r in rows]
    tr_cls = [r["train/cls_loss"] for r in rows]
    va_cls = [r["val/cls_loss"] for r in rows]
    prec = [r["metrics/precision(B)"] for r in rows]
    rec = [r["metrics/recall(B)"] for r in rows]
    map50 = [r["metrics/mAP50(B)"] for r in rows]
    map5095 = [r["metrics/mAP50-95(B)"] for r in rows]

    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.25})
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6), dpi=160)

    ax = axes[0]
    ax.plot(epochs, tr_box, label="Train Box", color="#2563eb", lw=1.8)
    ax.plot(epochs, va_box, label="Val Box", color="#60a5fa", lw=1.8, ls="--")
    ax.plot(epochs, tr_cls, label="Train Cls", color="#d97706", lw=1.8)
    ax.plot(epochs, va_cls, label="Val Cls", color="#f59e0b", lw=1.8, ls="--")
    ax.set_title(f"Box & Classification Loss ({len(epochs)} Epochs)", fontweight="bold")
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Loss")
    ax.set_ylim(bottom=0)
    ax.legend(loc="upper right", fontsize=8, frameon=True)

    ax = axes[1]
    ax.plot(epochs, map50, label=f"mAP50 (final {map50[-1]:.3f})", color="#16a34a", lw=2.0)
    ax.plot(epochs, map5095, label=f"mAP50-95 (best {best_m5095:.3f})", color="#0d9488", lw=2.0)
    ax.plot(epochs, prec, label=f"Precision (final {prec[-1]:.3f})", color="#2563eb", lw=1.4, ls=":")
    ax.plot(epochs, rec, label=f"Recall (final {rec[-1]:.3f})", color="#9333ea", lw=1.4, ls="-.")
    ax.set_title("Validation Detection Metrics", fontweight="bold")
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Score")
    ax.set_ylim(0.35, 1.03)
    ax.legend(loc="lower right", fontsize=8, frameon=True)

    ax = axes[2]
    suite_defs = [("real_val", "Real Val"), ("real_test", "Real Test"), ("hard_ood", "Hard-OOD")]
    active = [(k, f"{lbl}\n(n={suites[k]['images']})") for k, lbl in suite_defs if k in suites]
    labels = [lbl for _, lbl in active]
    vial_recs = [float(suites[k].get("vial_recall") or 0.0) * 100.0 for k, _ in active]
    ood_recs = [float(suites[k].get("ood_recall") or 0.0) * 100.0 for k, _ in active]
    fp_rates = [(suites[k]["ood_to_vial_fp"] / max(1, suites[k]["ood_gt"])) * 100.0 for k, _ in active]

    x = np.arange(len(labels))
    w = 0.25
    b1 = ax.bar(x - w, vial_recs, w, label="Vial Recall %", color="#16a34a")
    b2 = ax.bar(x, ood_recs, w, label="OOD Recall %", color="#2563eb")
    b3 = ax.bar(x + w, fp_rates, w, label="OOD->Vial FP %", color="#dc2626")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2.0, h + 1.5, f"{h:.1f}%", ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.5)
    ax.set_ylim(0, 116)
    ax.set_ylabel("Percentage (%)")
    ax.set_title("End-to-End Camera-Frame Eval (ONNX)", fontweight="bold")
    ax.legend(loc="center right", bbox_to_anchor=(1.0, 0.56), fontsize=8, frameon=True)

    fig.suptitle(title, fontsize=11.5, fontweight="bold", y=1.01)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_png), bbox_inches="tight", dpi=160)


def _fmt_suite(suite: dict | None) -> str:
    if not suite:
        return "—"
    vr = f"{suite['vial_recall'] * 100:.1f}%" if suite.get("vial_recall") is not None else "—"
    orr = f"{suite['ood_recall'] * 100:.1f}%" if suite.get("ood_recall") is not None else "—"
    return f"`{vr}` / `{orr}` / **{suite.get('ood_to_vial_fp', 0)}**"


def _render_master_readme(versions: list[dict]) -> str:
    rows_md = []
    for v in versions:
        be = v.get("best_epoch", {})
        ev = v.get("evaluation", {})
        art = v.get("artifacts_mb", {})
        ho = ev.get("hard_ood", {})
        ho_n = ho.get("images", "?")
        rows_md.append(
            f"| [`{v['version']}`]({v['path']}/README.md) | {v.get('date', '')} | `{v.get('model', '')}` | "
            f"{v.get('imgsz', '')} | {v.get('epochs', '')} | `{be.get('mAP50', 0):.3f}` / `{be.get('mAP50_95', 0):.3f}` | "
            f"{_fmt_suite(ev.get('real_val'))} | {_fmt_suite(ev.get('real_test'))} | {_fmt_suite(ho)} (n={ho_n}) | "
            f"`{art.get('vial_detector.onnx', 0):.2f} MB` / `{art.get('vial_detector_ncnn_model', 0):.2f} MB` | "
            f"{v.get('notes', '')} |"
        )
    latest = versions[-1]
    return (
        "# Model Training & Evaluation Archive (`output/results/`)\n\n"
        "Versioned experiment archive for the camera-frame **Stage 1 (`vial` vs `ood`)** detector. "
        "Every training run is archived into its own `v<N>_<model>_<imgsz>_<variant>/` directory alongside "
        "[`versions.json`](versions.json) so improvements across datasets, hyperparameters, and architectures can be compared directly.\n\n"
        "> **Git tracking policy:** `output/results/**` (charts, evaluation samples, metrics JSON/CSV, and reports) is **tracked in Git**. "
        "`output/models/` and `output/weigths/` directories stay tracked via `.gitkeep` / `info.md` placeholders while their binary weights "
        "(`.pt`, `.onnx`, NCNN models, Roboflow archives) remain gitignored.\n\n"
        "---\n\n"
        "## Experiment Comparison\n\n"
        "| Version | Date | Model | ImgSz | Epochs | Best mAP@0.5 / 50:95 | Real Val (Vial / OOD / FP) | "
        "Real Test (Vial / OOD / FP) | Hard-OOD (Vial / OOD / FP) | ONNX / NCNN | Notes |\n"
        "| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |\n"
        + "\n".join(rows_md)
        + "\n\n---\n\n"
        f"## Latest Run Summary (`{latest['version']}`)\n\n"
        f"![{latest['version']} Summary]({latest['path']}/charts/eval_summary_chart.png)\n\n"
        f"- Full report: [`{latest['path']}/README.md`]({latest['path']}/README.md)\n"
        "- Machine-readable registry: [`versions.json`](versions.json)\n"
    )


def _render_version_readme(version: str, payload: dict, notes: str, samples_present: list[str]) -> str:
    be = payload["best_epoch"]
    fe = payload["final_epoch"]
    ev = payload["evaluation"]
    art = payload["artifacts_mb"]

    eval_rows = []
    for key, title in [("real_val", "Real Roboflow `val`"), ("real_test", "Real Roboflow `test`"), ("hard_ood", "Unseen Hard-OOD (`test_hard_ood`)")]:
        if key not in ev:
            continue
        s = ev[key]
        vr = f"**{s['vial_recall'] * 100:.1f}%**" if s.get("vial_recall") is not None else "—"
        orr = f"**{s['ood_recall'] * 100:.1f}%**" if s.get("ood_recall") is not None else "—"
        eval_rows.append(
            f"| **{title}** | {s['images']} | `{s['vial_tp']} / {s['vial_gt']}` | {vr} | "
            f"`{s['ood_tp']} / {s['ood_gt']}` | {orr} | **{s['ood_to_vial_fp']}** | **{s['bg_to_vial_fp']}** |"
        )

    sample_blocks = "\n\n".join(
        f"#### `{name}`\n![{name}](samples/{name})" for name in samples_present
    )

    return (
        f"# `{version}` — Vial vs OOD Vision Training & Evaluation Results\n\n"
        "[← All Training Versions](../README.md)\n\n"
        f"**Notes:** {notes or 'Training and evaluation snapshot.'}\n\n"
        "## 1. Training Configuration & Convergence\n\n"
        f"- **Base model:** `{payload['model']}` (`imgsz={payload['imgsz']}`, `epochs={payload['epochs']}`)\n"
        f"- **Duration:** `{payload['duration_sec']} s`\n\n"
        "| Checkpoint | Epoch | Precision | Recall | mAP@0.5 | mAP@0.5:0.95 | Val Box Loss | Val Cls Loss |\n"
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n"
        f"| **Best Validation (`best.pt`)** | {be['epoch']} | `{be['precision']:.4f}` | `{be['recall']:.4f}` | `{be['mAP50']:.4f}` | `{be['mAP50_95']:.4f}` | `{be['val_box_loss']:.4f}` | `{be['val_cls_loss']:.4f}` |\n"
        f"| **Final Epoch (`last.pt`)** | {fe['epoch']} | `{fe['precision']:.4f}` | `{fe['recall']:.4f}` | `{fe['mAP50']:.4f}` | `{fe['mAP50_95']:.4f}` | `{fe['val_box_loss']:.4f}` | `{fe['val_cls_loss']:.4f}` |\n\n"
        "Raw metrics: [`data/results.csv`](data/results.csv), [`data/args.yaml`](data/args.yaml), [`data/eval_metrics.json`](data/eval_metrics.json).\n\n"
        "## 2. Training & Validation Charts\n\n"
        "![Training & Evaluation Summary](charts/eval_summary_chart.png)\n\n"
        "![Training Curves](charts/training_curves.png)\n\n"
        "| Box PR Curve | Box F1 Curve |\n| :---: | :---: |\n"
        "| ![Box PR](charts/BoxPR_curve.png) | ![Box F1](charts/BoxF1_curve.png) |\n\n"
        "| Confusion Matrix | Normalized Confusion Matrix |\n| :---: | :---: |\n"
        "| ![Confusion Matrix](charts/confusion_matrix.png) | ![Normalized Confusion Matrix](charts/confusion_matrix_normalized.png) |\n\n"
        "## 3. End-to-End Camera-Frame Evaluation (`conf=0.35`)\n\n"
        "| Suite | Images | Vial TP / GT | Vial Recall | OOD TP / GT | OOD Recall | `OOD -> Vial` FP | `BG -> Vial` FP |\n"
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n"
        + "\n".join(eval_rows)
        + "\n\n### Visual Samples\n\n"
        + sample_blocks
        + "\n\n## 4. Artifact Sizes (Gitignored in `output/models/`)\n\n"
        + "\n".join(f"- `{k}`: `{v['mb']:.2f} MB`" for k, v in art.items())
        + "\n"
    )


def archive_run(
    version: str,
    run_dir: Path,
    data_dir: Path,
    vial_onnx: Path,
    digit_onnx: Path,
    dataset_desc: str,
    notes: str,
    conf: float = 0.35,
    overwrite: bool = False,
) -> Path:
    from tools.eval.test_vial_frame import evaluate_source

    dest = RESULTS_ROOT / version
    if dest.exists():
        if not overwrite:
            raise FileExistsError(f"{dest} already exists; pass --overwrite to replace it")
        shutil.rmtree(dest)

    for sub in ("charts", "samples", "data"):
        (dest / sub).mkdir(parents=True, exist_ok=True)

    chart_map = {
        "results.png": "training_curves.png",
        "BoxPR_curve.png": "BoxPR_curve.png",
        "BoxF1_curve.png": "BoxF1_curve.png",
        "BoxP_curve.png": "BoxP_curve.png",
        "BoxR_curve.png": "BoxR_curve.png",
        "confusion_matrix.png": "confusion_matrix.png",
        "confusion_matrix_normalized.png": "confusion_matrix_normalized.png",
        "labels.jpg": "labels_distribution.jpg",
    }
    for src_name, dst_name in chart_map.items():
        src = run_dir / src_name
        if src.exists():
            shutil.copy2(src, dest / "charts" / dst_name)

    sample_map = {
        "val_batch0_labels.jpg": "val_ground_truth.jpg",
        "val_batch0_pred.jpg": "val_predictions.jpg",
        "train_batch0.jpg": "train_batch_sample.jpg",
    }
    samples_present: list[str] = []
    for src_name, dst_name in sample_map.items():
        src = run_dir / src_name
        if src.exists():
            shutil.copy2(src, dest / "samples" / dst_name)
            samples_present.append(dst_name)

    for fname in ("results.csv", "args.yaml"):
        src = run_dir / fname
        if src.exists():
            shutil.copy2(src, dest / "data" / fname)

    rows = _load_results_csv(dest / "data" / "results.csv")
    args_cfg = _parse_args_yaml(dest / "data" / "args.yaml")
    best_row = max(rows, key=lambda r: (r["metrics/mAP50-95(B)"], r["metrics/mAP50(B)"]))
    final_row = rows[-1]
    best_m5095 = best_row["metrics/mAP50-95(B)"]
    imgsz = int(float(args_cfg.get("imgsz", 416)))

    suites: dict[str, dict] = {}
    val_split = "real_val" if (data_dir / "images" / "real_val").exists() else "val"
    for key, split, sample_name in (
        ("real_val", val_split, "eval_real_val.jpg"),
        ("real_test", "test", "eval_real_test.jpg"),
        ("hard_ood", "test_hard_ood", "eval_hard_ood.jpg"),
    ):
        img_dir = data_dir / "images" / split
        lbl_dir = data_dir / "labels" / split
        if img_dir.exists() and any(img_dir.iterdir()):
            suites[key] = evaluate_source(
                img_dir,
                vial_onnx,
                digit_model=digit_onnx if digit_onnx.exists() else None,
                labels_dir=lbl_dir if lbl_dir.exists() else None,
                conf=conf,
                imgsz=imgsz,
                out_path=dest / "samples" / sample_name,
            )
            samples_present.append(sample_name)

    _plot_summary(
        rows,
        suites,
        best_m5095,
        dest / "charts" / "eval_summary_chart.png",
        title=f"{version} — Training & Evaluation Summary",
    )

    artifacts = {
        "vial_detector.pt": {"mb": _dir_size_mb(ROOT / "output" / "models" / "vial_detector.pt")},
        "vial_detector.onnx": {"mb": _dir_size_mb(vial_onnx)},
        "vial_detector_ncnn_model": {"mb": _dir_size_mb(ROOT / "output" / "models" / "vial_detector_ncnn_model")},
        "printed_digits.onnx": {"mb": _dir_size_mb(digit_onnx)},
    }

    payload = {
        "version": version,
        "model": args_cfg.get("model", "yolo26n.pt"),
        "imgsz": int(float(args_cfg.get("imgsz", 416))),
        "epochs": len(rows),
        "duration_sec": round(final_row["time"], 1),
        "best_epoch": {
            "epoch": int(best_row["epoch"]),
            "precision": round(best_row["metrics/precision(B)"], 4),
            "recall": round(best_row["metrics/recall(B)"], 4),
            "mAP50": round(best_row["metrics/mAP50(B)"], 4),
            "mAP50_95": round(best_m5095, 4),
            "val_box_loss": round(best_row["val/box_loss"], 4),
            "val_cls_loss": round(best_row["val/cls_loss"], 4),
        },
        "final_epoch": {
            "epoch": int(final_row["epoch"]),
            "precision": round(final_row["metrics/precision(B)"], 4),
            "recall": round(final_row["metrics/recall(B)"], 4),
            "mAP50": round(final_row["metrics/mAP50(B)"], 4),
            "mAP50_95": round(final_row["metrics/mAP50-95(B)"], 4),
            "train_box_loss": round(final_row["train/box_loss"], 4),
            "train_cls_loss": round(final_row["train/cls_loss"], 4),
            "val_box_loss": round(final_row["val/box_loss"], 4),
            "val_cls_loss": round(final_row["val/cls_loss"], 4),
        },
        "evaluation": suites,
        "artifacts_mb": artifacts,
    }
    (dest / "data" / "eval_metrics.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    (dest / "README.md").write_text(_render_version_readme(version, payload, notes, samples_present), encoding="utf-8")

    reg_path = RESULTS_ROOT / "versions.json"
    versions = json.loads(reg_path.read_text(encoding="utf-8")) if reg_path.exists() else []
    versions = [v for v in versions if v.get("version") != version]
    versions.append({
        "version": version,
        "date": dt.date.today().isoformat(),
        "model": payload["model"],
        "imgsz": payload["imgsz"],
        "epochs": payload["epochs"],
        "duration_sec": payload["duration_sec"],
        "dataset": dataset_desc,
        "notes": notes,
        "best_epoch": {
            "epoch": payload["best_epoch"]["epoch"],
            "precision": payload["best_epoch"]["precision"],
            "recall": payload["best_epoch"]["recall"],
            "mAP50": payload["best_epoch"]["mAP50"],
            "mAP50_95": payload["best_epoch"]["mAP50_95"],
        },
        "evaluation": {
            k: {
                mk: s[mk]
                for mk in ("images", "vial_recall", "ood_recall", "ood_to_vial_fp", "bg_to_vial_fp")
            }
            for k, s in suites.items()
        },
        "artifacts_mb": {
            k: artifacts[k]["mb"]
            for k in ("vial_detector.pt", "vial_detector.onnx", "vial_detector_ncnn_model")
        },
        "path": version,
    })
    reg_path.write_text(json.dumps(versions, indent=2) + "\n", encoding="utf-8")
    (RESULTS_ROOT / "README.md").write_text(_render_master_readme(versions), encoding="utf-8")
    return dest


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--version", required=True, help="Version folder name (e.g. v2_yolo26n_512_oversample)")
    ap.add_argument("--run-dir", type=Path, required=True, help="Ultralytics run directory (e.g. runs/vial_ood_yolo26n)")
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data" / "dataset_vial_ood_yolo")
    ap.add_argument("--vial-onnx", type=Path, default=ROOT / "output" / "models" / "vial_detector.onnx")
    ap.add_argument("--digit-onnx", type=Path, default=ROOT / "output" / "models" / "printed_digits.onnx")
    ap.add_argument("--dataset-desc", default="data/dataset_vial_ood_yolo")
    ap.add_argument("--notes", default="")
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--overwrite", action="store_true")
    a = ap.parse_args()

    dest = archive_run(
        a.version, a.run_dir, a.data_dir, a.vial_onnx, a.digit_onnx,
        a.dataset_desc, a.notes, conf=a.conf, overwrite=a.overwrite,
    )
    print(f"Archived results -> {dest}")


if __name__ == "__main__":
    main()
