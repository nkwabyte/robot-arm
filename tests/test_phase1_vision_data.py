"""Tests for Phase 1 vision & workbench blueprint tools."""
import json
from pathlib import Path

import cv2
import numpy as np

from tools.data.build_workbench_dataset import build_dataset, map_category
from tools.data.extract_workbench_map import DEFAULT_IMAGE, DEFAULT_OUT, extract_map

ROOT = Path(__file__).resolve().parents[1]


def test_workbench_map_extraction_counts_and_geometry():
    wb = extract_map(DEFAULT_IMAGE, grid_pitch_cm=10.0)
    assert wb["counts"] == {"pink": 11, "blue": 11, "red": 4, "green": 74, "grey": 23}
    assert wb["total_nodes"] == 123
    assert wb["grid"]["missing_ids"] == [106, 107, 108, 207]
    assert wb["cylinder"]["radius_px"] > 100.0

    by_id = {n["id"]: n for n in wb["nodes"]}
    # Pink (1..11) and blue (21..31) arcs run strictly left-to-right
    pink_us = [by_id[i]["u"] for i in range(1, 12)]
    blue_us = [by_id[i]["u"] for i in range(21, 32)]
    assert pink_us == sorted(pink_us)
    assert blue_us == sorted(blue_us)
    assert {105, 109, 206, 208}.issubset(by_id)

    # Generated artifact in data/workbench_map.json matches
    saved = json.loads(DEFAULT_OUT.read_text(encoding="utf-8"))
    assert saved["total_nodes"] == 123
    assert saved["valid_ids"] == wb["valid_ids"]


def test_category_mapping():
    assert map_category("Sample1") == 0
    assert map_category("Sample3") == 0
    assert map_category("vial") == 0
    assert map_category("DOD") == 1
    assert map_category("ood") == 1
    assert map_category("unknown") is None


def test_build_workbench_dataset_self_contained(tmp_path):
    # Minimal self-contained COCO-segmentation fixture (works even without gitignored data/dataset/)
    coco = tmp_path / "coco"
    for split, items in (
        ("train", [("tr1.jpg", "Sample1", [40, 60, 40, 110]), ("tr2.jpg", "DOD", [110, 50, 45, 120])]),
        ("valid", [("va1.jpg", "Sample2", [50, 60, 40, 100])]),
        ("test", [("te1.jpg", "Sample3", [60, 50, 40, 100])]),
    ):
        sdir = coco / split
        sdir.mkdir(parents=True)
        images, anns = [], []
        for idx, (fname, cat_name, (x, y, w, h)) in enumerate(items, start=1):
            img = np.full((240, 240, 3), 210, np.uint8)
            cv2.rectangle(img, (x, y), (x + w, y + h), (60, 80, 90), -1)
            cv2.imwrite(str(sdir / fname), img)
            images.append({"id": idx, "file_name": fname, "width": 240, "height": 240})
            anns.append({
                "id": idx, "image_id": idx, "category_id": 1 if cat_name == "DOD" else 2,
                "bbox": [x, y, w, h],
                "segmentation": [[x, y, x + w, y, x + w, y + h, x, y + h]],
            })
        (sdir / "_annotations.coco.json").write_text(json.dumps({
            "categories": [{"id": 1, "name": "DOD"}, {"id": 2, "name": "Sample1"}],
            "images": images, "annotations": anns,
        }), encoding="utf-8")

    out_dir = tmp_path / "yolo_out"
    res = build_dataset(
        coco_dir=coco,
        workbench_path=ROOT / "data" / "assets" / "workbench.jpg",
        bottle_src_path=ROOT / "data" / "assets" / "bottle_source.jpg",
        map_path=DEFAULT_OUT,
        out_dir=out_dir,
        synth_count=6,
        seed=7,
    )
    assert res["synth_images"] == 6
    assert len(list((out_dir / "images" / "train").glob("*.jpg"))) == 8
    assert len(list((out_dir / "images" / "val").glob("*.jpg"))) == 1
    assert len(list((out_dir / "images" / "test").glob("*.jpg"))) == 1

    yaml_text = (out_dir / "data.yaml").read_text(encoding="utf-8")
    assert "nc: 2" in yaml_text
    assert "['vial', 'ood']" in yaml_text

    seen_classes = set()
    for lbl in (out_dir / "labels").rglob("*.txt"):
        for line in lbl.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            assert len(parts) == 5
            cls = int(parts[0])
            assert cls in (0, 1)
            seen_classes.add(cls)
            vals = [float(v) for v in parts[1:]]
            assert all(0.0 <= v <= 1.0 for v in vals)
    assert seen_classes == {0, 1}
