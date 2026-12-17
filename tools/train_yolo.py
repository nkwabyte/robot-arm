#!/usr/bin/env python3
"""Train a Raspberry Pi 5-ready YOLO detector (`vial` vs `ood`) and optionally export to NCNN/ONNX.

  pip install ultralytics   # (recommended on a GPU PC or Apple Silicon Mac; Pi 5 only runs inference)
  python tools/build_workbench_dataset.py --synth 600
  python tools/train_yolo.py --data data/dataset_vial_yolo/data.yaml --model yolo11n.pt --imgsz 416 --epochs 100 --export ncnn
"""
import argparse
import json
import shutil
from pathlib import Path


def _safe_call(fn):
    try:
        return fn()
    except KeyError:
        return []


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", required=True, help="path to YOLO data.yaml")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=416, help="416 (balanced) or 320 (fastest) for Raspberry Pi 5")
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="", help="auto (''), 'mps', 'cpu', or GPU index '0'")
    ap.add_argument("--model", default="yolo11n.pt", help="e.g. yolo11n.pt, yolo26n.pt, yolov8n.pt")
    ap.add_argument("--name", default="vial_detector", help="run name under runs/")
    ap.add_argument("--out", default="output/models/vial_detector.pt", help="output .pt path")
    ap.add_argument("--export", choices=("none", "ncnn", "onnx"), default="none",
                    help="export best weights for Raspberry Pi 5 CPU deployment")
    ap.add_argument("--optimizer", default=None)
    ap.add_argument("--lr0", type=float, default=None)
    ap.add_argument("--lrf", type=float, default=None)
    ap.add_argument("--weight-decay", type=float, default=None)
    ap.add_argument("--warmup-epochs", type=float, default=None)
    ap.add_argument("--cos-lr", action="store_true")
    ap.add_argument("--mosaic", type=float, default=None)
    ap.add_argument("--close-mosaic", type=int, default=None)
    ap.add_argument("--erasing", type=float, default=None)
    ap.add_argument("--fliplr", type=float, default=None)
    ap.add_argument("--scale", type=float, default=None)
    ap.add_argument("--translate", type=float, default=None)
    ap.add_argument("--degrees", type=float, default=None)
    ap.add_argument("--hsv-h", type=float, default=None)
    ap.add_argument("--hsv-s", type=float, default=None)
    ap.add_argument("--hsv-v", type=float, default=None)
    ap.add_argument("--cls", type=float, default=None)
    ap.add_argument("--nbs", type=int, default=None, help="nominal batch size controlling gradient accumulation")
    ap.add_argument("--patience", type=int, default=None)
    ap.add_argument("--no-augment", action="store_true",
                    help="disable all online training augmentations (use raw exported dataset images as-is)")
    a = ap.parse_args()

    import matplotlib.font_manager as _fm
    if hasattr(_fm, "_get_macos_fonts"):
        _orig_macos_fonts = _fm._get_macos_fonts
        _fm._get_macos_fonts = lambda: _safe_call(_orig_macos_fonts)

    from ultralytics import YOLO

    train_kw = dict(
        data=a.data,
        epochs=a.epochs,
        imgsz=a.imgsz,
        batch=a.batch,
        project=str(Path("runs").resolve()),
        name=a.name,
        exist_ok=True,
        flipud=0.0,         # keep upright vials & printed labels right-side up
        fliplr=0.5 if a.fliplr is None else a.fliplr,
        degrees=8.0 if a.degrees is None else a.degrees,
        scale=0.35 if a.scale is None else a.scale,
        hsv_h=0.015 if a.hsv_h is None else a.hsv_h,
        hsv_s=0.4 if a.hsv_s is None else a.hsv_s,
        hsv_v=0.4 if a.hsv_v is None else a.hsv_v,
    )
    if a.translate is not None:
        train_kw["translate"] = a.translate
    if a.device:
        train_kw["device"] = a.device
    for opt_k, opt_v in (
        ("optimizer", a.optimizer),
        ("lr0", a.lr0),
        ("lrf", a.lrf),
        ("weight_decay", a.weight_decay),
        ("warmup_epochs", a.warmup_epochs),
        ("mosaic", a.mosaic),
        ("close_mosaic", a.close_mosaic),
        ("erasing", a.erasing),
        ("cls", a.cls),
        ("nbs", a.nbs),
        ("patience", a.patience),
    ):
        if opt_v is not None:
            train_kw[opt_k] = opt_v
    if a.cos_lr:
        train_kw["cos_lr"] = True
    if a.no_augment:
        train_kw.update(
            augment=False,
            mosaic=0.0,
            mixup=0.0,
            copy_paste=0.0,
            erasing=0.0,
            degrees=0.0,
            translate=0.0,
            scale=0.0,
            shear=0.0,
            perspective=0.0,
            flipud=0.0,
            fliplr=0.0,
            bgr=0.0,
            hsv_h=0.0,
            hsv_s=0.0,
            hsv_v=0.0,
            auto_augment=None,
            close_mosaic=0,
        )

    res = YOLO(a.model).train(**train_kw)
    best = Path(res.save_dir) / "weights" / "best.pt"
    out_pt = Path(a.out)
    out_pt.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best, out_pt)
    print(f"Saved PyTorch weights -> {out_pt}")

    best_model = YOLO(str(out_pt))
    names_dict = getattr(best_model, "names", None) or {}
    names_list = [str(names_dict[i]) for i in sorted(names_dict)] if isinstance(names_dict, dict) else [str(x) for x in names_dict]
    meta_path = out_pt.with_suffix(".json")
    meta_path.write_text(
        json.dumps(
            {
                "names": names_list,
                "imgsz": int(a.imgsz),
                "model": str(a.model),
                "dataset": str(a.data),
            },
            indent=2,
        ) + "\n",
        encoding="utf-8",
    )
    print(f"Saved model class metadata -> {meta_path}")

    if a.export != "none":
        export_kw = dict(format=a.export, imgsz=a.imgsz)
        if a.export == "ncnn":
            export_kw["half"] = True
        exported = Path(best_model.export(**export_kw))
        if exported.is_dir():
            dst = out_pt.parent / f"{out_pt.stem}_{a.export}_model"
            if exported.resolve() != dst.resolve():
                shutil.rmtree(dst, ignore_errors=True)
                shutil.copytree(exported, dst)
        else:
            dst = out_pt.with_suffix(exported.suffix)
            if exported.resolve() != dst.resolve():
                shutil.copy2(exported, dst)
        print(f"Saved {a.export.upper()} deployment artifact -> {dst}")


if __name__ == "__main__":
    main()
