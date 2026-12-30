#!/usr/bin/env python3
"""Single-frame label reading on the real photos, split by whether the photo was in the readers' training data.
Both readers were trained on synthetic labels plus crops from the original 11 training photos.
Output: output/results/paper/label_reading.json"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.core.settings import load_config  # noqa: E402
from main.vision.printed_digits import PrintedDigitReader  # noqa: E402
from main.vision.seq_ocr import CompositeDigitReader, SeqLabelOCR  # noqa: E402
from tools.paper.detector_cv import COCO, load_all  # noqa: E402

v = load_config(None, {})["vision"]
ids = sorted(set(map(int, json.loads((ROOT / "data/workbench_map.json").read_text())["valid_ids"])) | set(map(int, v.get("extra_vial_numbers", []))))
cnn = PrintedDigitReader(ROOT / v["printed_digit_model"], valid_ids=ids, min_conf=float(v.get("hand_min_conf", 0.55)))
crnn = SeqLabelOCR(ROOT / v["seq_ocr_model"], valid_ids=ids, min_conf=float(v.get("seq_ocr_min_conf", 0.50)))
items, out = load_all(), {}
for name, reader in (("cnn", cnn), ("crnn", crnn), ("ensemble", CompositeDigitReader(crnn, cnn, mode="ensemble"))):
    res = {"seen": [0, 0, 0], "held_out": [0, 0, 0]}               # right, wrong, unread
    for split in ("train", "valid", "test"):
        ann = json.loads(next((COCO / split).glob("*.json")).read_text())
        cat = {c["id"]: c["name"] for c in ann["categories"]}
        fn = {i["id"]: i["file_name"][:8] for i in ann["images"]}
        for a in ann["annotations"]:
            if not cat[a["category_id"]].startswith("Sample"):
                continue
            x, y, w, h = [int(round(t)) for t in a["bbox"]]
            n = reader.read_vial(items[fn[a["image_id"]]]["bgr"][max(0, y):y + h, max(0, x):x + w], ids)[0]
            r = res["seen" if split == "train" else "held_out"]
            r[2 if n is None else 0 if n == int(cat[a["category_id"]][6:]) else 1] += 1
    out[name] = res
    print(name, res)
(ROOT / "output/results/paper/label_reading.json").write_text(json.dumps(out, indent=1))
