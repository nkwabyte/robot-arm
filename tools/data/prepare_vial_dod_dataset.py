#!/usr/bin/env python3
"""Remap the exported 4-class Roboflow dataset (`DOD`, `Sample1`, `Sample2`, `Sample3`)
into a 2-class (`DOD`, `Vial`) dataset at `data/dataset_vial_dod/` without generating any
synthetic or offline-augmented images.
"""
import argparse
import shutil
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SRC = ROOT / "data" / "dataset" / "RobotArm.v1i.yolo26"
DEFAULT_DST = ROOT / "data" / "dataset_vial_dod"


def build_vial_dod_dataset(src: Path = DEFAULT_SRC, dst: Path = DEFAULT_DST) -> dict[str, dict]:
    if not src.exists():
        raise FileNotFoundError(f"Source dataset not found: {src}")
    if dst.exists():
        shutil.rmtree(dst)
    dst.mkdir(parents=True, exist_ok=True)

    summary: dict[str, dict] = {}
    for split in ("train", "valid", "test"):
        img_src = src / split / "images"
        lbl_src = src / split / "labels"
        img_dst = dst / split / "images"
        lbl_dst = dst / split / "labels"
        img_dst.mkdir(parents=True, exist_ok=True)
        lbl_dst.mkdir(parents=True, exist_ok=True)

        counts: Counter[int] = Counter()
        img_files = sorted(p for p in img_src.iterdir() if p.is_file())
        for img_p in img_files:
            shutil.copy2(img_p, img_dst / img_p.name)
            lbl_p = lbl_src / f"{img_p.stem}.txt"
            remapped_lines: list[str] = []
            if lbl_p.exists():
                for raw in lbl_p.read_text(encoding="utf-8").splitlines():
                    parts = raw.strip().split()
                    if not parts:
                        continue
                    old_cls = int(parts[0])
                    new_cls = 0 if old_cls == 0 else 1
                    counts[new_cls] += 1
                    remapped_lines.append(" ".join([str(new_cls)] + parts[1:]))
            (lbl_dst / f"{img_p.stem}.txt").write_text(
                ("\n".join(remapped_lines) + "\n") if remapped_lines else "",
                encoding="utf-8",
            )
        summary[split] = {
            "images": len(img_files),
            "DOD": counts[0],
            "Vial": counts[1],
        }

    yaml_text = (
        f"path: {dst.resolve()}\n"
        f"train: train/images\n"
        f"val: valid/images\n"
        f"test: test/images\n\n"
        f"nc: 2\n"
        f"names: ['DOD', 'Vial']\n"
    )
    (dst / "data.yaml").write_text(yaml_text, encoding="utf-8")
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--src", default=str(DEFAULT_SRC), help="source Roboflow YOLO26 directory")
    ap.add_argument("--dst", default=str(DEFAULT_DST), help="output 2-class dataset directory")
    args = ap.parse_args()

    summary = build_vial_dod_dataset(Path(args.src), Path(args.dst))
    for split, info in summary.items():
        print(f"{split}: {info['images']} imgs / {info['DOD']} DOD + {info['Vial']} Vial")


if __name__ == "__main__":
    main()
