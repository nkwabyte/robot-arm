#!/usr/bin/env python3
"""Metrics for the paper from the raw cross-validation predictions (tools/paper/detector_cv.py).

All folds are pooled, so every labelled photo counts once per seed. A detection is correct when its class matches and
IoU >= 0.5. Operating point: score >= 0.35, the deployed threshold. Intervals: Wilson for recall, bootstrap over
photos for AP and F1. The embedder is rebuilt for each fold from that fold's training crops only.
Output: output/results/paper/cv_summary.json
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
CV = ROOT / "output/results/paper/cv"
CONF, IOUS = 0.35, [0.5 + 0.05 * i for i in range(10)]
DOD, VIAL = 0, 1


def iou(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    i = w * h
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)


def match(preds, gts, thr):
    """Greedy by score. -> [(score, tp, iou)], matched gt count"""
    used, out = set(), []
    for p in sorted(preds, key=lambda d: -d["score"]):
        best, j = max(((iou(p["box"], g["box"]), j) for j, g in enumerate(gts) if j not in used), default=(0.0, -1))
        ok = best >= thr
        if ok:
            used.add(j)
        out.append((p["score"], ok, best))
    return out, len(used)


def ap(images, cls, thr):
    rows, n = [], 0
    for r in images:
        g = [x for x in r["gt"] if x["cls"] == cls]
        n += len(g)
        rows += match([x for x in r["pred"] if x["cls"] == cls], g, thr)[0]
    if not n:
        return float("nan")
    rows.sort(key=lambda t: -t[0])
    tp = np.cumsum([t[1] for t in rows]) if rows else np.zeros(0)
    if not len(tp):
        return 0.0
    rec, prec = tp / n, tp / np.arange(1, len(tp) + 1)
    prec = np.maximum.accumulate(prec[::-1])[::-1]
    return float(np.mean([prec[rec >= t - 1e-9].max() if (rec >= t - 1e-9).any() else 0.0 for t in np.linspace(0, 1, 101)]))


def point(images):
    s = {k: 0 for k in ("vial_tp", "vial_n", "dod_tp", "dod_n", "fp", "dod_as_vial")}
    ious = []
    for r in images:
        P = [p for p in r["pred"] if p["score"] >= CONF]
        for cls, k in ((VIAL, "vial"), (DOD, "dod")):
            rows, tp = match([p for p in P if p["cls"] == cls], [g for g in r["gt"] if g["cls"] == cls], 0.5)
            s[k + "_tp"] += tp
            s[k + "_n"] += sum(g["cls"] == cls for g in r["gt"])
            s["fp"] += sum(not t[1] for t in rows)
            ious += [t[2] for t in rows if t[1]]
        s["dod_as_vial"] += sum(any(p["cls"] == VIAL and iou(p["box"], g["box"]) >= 0.5 for p in P) for g in r["gt"] if g["cls"] == DOD)
    tp, n = s["vial_tp"] + s["dod_tp"], s["vial_n"] + s["dod_n"]
    s["precision"], s["recall"] = tp / max(1, tp + s["fp"]), tp / max(1, n)
    s["f1"] = 2 * tp / max(1, tp + s["fp"] + n)
    s["mean_iou"] = float(np.mean(ious)) if ious else 0.0
    return s


def wilson(k, n, z=1.96):
    if not n:
        return [0.0, 1.0]
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / 2 / n) / d, z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / d
    return [max(0.0, c - h), min(1.0, c + h)]


def map50(im):
    return (ap(im, DOD, 0.5) + ap(im, VIAL, 0.5)) / 2


def boot(images, fn, n=3000):
    rng, v = np.random.default_rng(0), []
    for _ in range(n):
        s = [images[i] for i in rng.integers(0, len(images), len(images))]
        x = fn(s)
        if x == x:
            v.append(x)
    return [float(np.percentile(v, 2.5)), float(np.percentile(v, 97.5))]


def hard_gt():
    d, out = ROOT / "data/dataset_vial_ood_yolo", {}
    for p in sorted((d / "images/test_hard_ood").glob("*.jpg")):
        h, w = cv2.imread(str(p)).shape[:2]
        g = []
        for line in (d / "labels/test_hard_ood" / f"{p.stem}.txt").read_text().splitlines():
            c, x, y, bw, bh = [float(v) for v in line.split()[:5]]
            g.append({"cls": VIAL if int(c) == 0 else DOD, "box": [(x - bw / 2) * w, (y - bh / 2) * h, (x + bw / 2) * w, (y + bh / 2) * h]})
        out[p.name] = g
    return out


class FoldEmbedder:
    """The deployed MobileNetV2 look-alike check with a bank and thresholds from one fold's training photos."""
    def __init__(self, items, ids):
        from main.vision.vial_embedder import VialEmbedVerifier
        self.v = VialEmbedVerifier(ROOT / "output/models/vial_embedder.onnx")
        E = {DOD: [], VIAL: []}
        for i in ids:
            for c, b in zip(items[i]["labels"], items[i]["boxes"].round().astype(int)):
                crop = items[i]["bgr"][max(0, b[1]):b[3], max(0, b[0]):b[2]]
                E[int(c)] += [self.v.embed(crop), self.v.embed(cv2.flip(crop, 1))]
        V, D = np.array(E[VIAL]), np.array(E[DOD])
        sims, margins = [], []
        for i in range(len(V) // 2):                     # leave one crop out, as tools/train/build_vial_embeddings.py
            keep = [j for j in range(len(V)) if j // 2 != i]
            s = float(np.mean(np.sort(V[keep] @ V[2 * i])[::-1][:3]))
            sims.append(s)
            margins.append(s - float((D @ V[2 * i]).max()))
        self.v.vial_embs, self.v.dod_embs = V, D
        self.v.min_vial_sim = max(0.55, float(np.percentile(sims, 10)) - 0.10)
        self.v.min_margin = max(0.05, float(np.percentile(margins, 10)) - 0.08)

    def filter(self, preds, bgr):
        out = []
        for p in preds:
            if p["cls"] == VIAL and p["score"] >= CONF:
                x1, y1, x2, y2 = [int(round(v)) for v in p["box"]]
                if not self.v.verify(bgr[max(0, y1):y2, max(0, x1):x2])["is_vial"]:
                    p = dict(p, cls=DOD)
            out.append(p)
        return out


def says_vial(preds):
    return any(p["cls"] == VIAL and p["score"] >= CONF for p in preds)


def main():
    from tools.paper.detector_cv import load_all
    items, hard, web, emb, res = load_all(), hard_gt(), {}, {}, {}
    hard_img = {n: cv2.imread(str(ROOT / "data/dataset_vial_ood_yolo/images/test_hard_ood" / n)) for n in hard}
    for d in sorted(p for p in CV.iterdir() if p.is_dir()):
        seeds = {}
        for sd in sorted(d.glob("seed*")):
            folds = [json.loads(f.read_text()) for f in sorted(sd.glob("fold*.json"))]
            if len(folds) < 5:
                print(f"skipping {sd}: {len(folds)}/5 folds")
                continue
            for f in folds:                              # boxes under 6 px, as the deployed decoders drop them (regions in the
                for r in f["images"] + f["ood_web"] + f["hard_ood"]:       # letterbox padding clip to zero width)
                    r["pred"] = [p for p in r["pred"] if min(p["box"][2] - p["box"][0], p["box"][3] - p["box"][1]) >= 6]
            ims = [r for f in folds for r in f["images"]]
            s = point(ims)
            s["ap50_vial"], s["ap50_dod"] = ap(ims, VIAL, 0.5), ap(ims, DOD, 0.5)
            s["map50"] = (s["ap50_vial"] + s["ap50_dod"]) / 2
            s["map50_95"] = float(np.mean([(ap(ims, DOD, t) + ap(ims, VIAL, t)) / 2 for t in IOUS]))
            s["map50_ci"], s["f1_ci"] = boot(ims, map50), boot(ims, lambda x: point(x)["f1"])
            s["vial_recall_ci"] = wilson(s["vial_tp"], s["vial_n"])
            s["per_fold_f1"] = [point(f["images"])["f1"] for f in folds]
            s["train_s_per_fold"] = float(np.mean([f["train_s"] for f in folds]))
            if "pixels" in ims[0]:
                for n in ("DOD", "Vial"):
                    a = np.sum([r["pixels"][n] for r in ims], 0)
                    s[f"dice_{n.lower()}"] = float(2 * a[0] / max(1, a[1] + a[2]))
            # look-alikes: photos without any vial (web) and composited frames with unseen distractors (hard)
            web_fp = web_fp_e = web_n = h_fp = h_fp_e = h_dod = h_v = h_v_e = h_vn = 0
            e_ims = []
            for f in folds:
                if f["fold"] not in emb:
                    emb[f["fold"]] = FoldEmbedder(items, f["train_ids"])
                e = emb[f["fold"]]
                for r in f["ood_web"]:
                    web_n += 1
                    if says_vial(r["pred"]):
                        web_fp += 1
                        if r["id"] not in web:
                            web[r["id"]] = cv2.imread(str(ROOT / "data/ood_web/raw" / r["id"]))
                        web_fp_e += says_vial(e.filter(r["pred"], web[r["id"]]))
                for r in f["hard_ood"]:
                    g = hard[r["id"]]
                    for flag, P in ((0, r["pred"]), (1, e.filter(r["pred"], hard_img[r["id"]]))):
                        q = point([{"gt": g, "pred": P}])
                        if flag:
                            h_fp_e, h_v_e = h_fp_e + q["dod_as_vial"], h_v_e + q["vial_tp"]
                        else:
                            h_fp, h_v, h_vn, h_dod = h_fp + q["dod_as_vial"], h_v + q["vial_tp"], h_vn + q["vial_n"], h_dod + q["dod_n"]
                e_ims += [dict(r, pred=e.filter(r["pred"], items[r["id"]]["bgr"])) for r in f["images"]]
            # a segmentation score is the mean probability of the winning class of three, so 0.35 rejects nothing there
            s["by_threshold"] = {}
            for t in (0.35, 0.5, 0.7, 0.9):
                cut = [dict(r, pred=[p for p in r["pred"] if p["score"] >= t]) for r in ims]
                q = point(cut)
                s["by_threshold"][str(t)] = {"found": q["vial_tp"] + q["dod_tp"], "fp": q["fp"], "web_vial_rate": sum(
                    any(p["cls"] == VIAL and p["score"] >= t for p in r["pred"]) for f in folds for r in f["ood_web"]) / web_n}
            s["web"] = {"photos": web_n // 5, "vial_rate": web_fp / web_n, "vial_rate_embedder": web_fp_e / web_n}
            s["hard"] = {"distractors": h_dod // 5, "as_vial_rate": h_fp / h_dod, "as_vial_rate_embedder": h_fp_e / h_dod,
                         "vial_recall": h_v / h_vn, "vial_recall_embedder": h_v_e / h_vn}
            q = point(e_ims)
            s["embedder_real"] = {k: q[k] for k in ("vial_tp", "vial_n", "dod_as_vial", "fp", "f1")}
            s["misses"] = [{"id": r["id"], "cls": g["cls"], "box": g["box"]} for r in ims for g in r["gt"]
                           if not any(p["cls"] == g["cls"] and p["score"] >= CONF and iou(p["box"], g["box"]) >= 0.5 for p in r["pred"])]
            s["false"] = [{"id": r["id"], **p} for r in ims for p in r["pred"] if p["score"] >= CONF
                          and not any(p["cls"] == g["cls"] and iou(p["box"], g["box"]) >= 0.5 for g in r["gt"])]
            seeds[sd.name] = s
            print(f"{d.name:10s} {sd.name} mAP50 {s['map50']:.3f} mAP50-95 {s['map50_95']:.3f} F1 {s['f1']:.3f} vial {s['vial_tp']}/{s['vial_n']} dod {s['dod_tp']}/{s['dod_n']} "
                  f"fp {s['fp']} | web {s['web']['vial_rate']:.3f}->{s['web']['vial_rate_embedder']:.3f} hard {s['hard']['as_vial_rate']:.3f}->{s['hard']['as_vial_rate_embedder']:.3f}", flush=True)
        if seeds:
            res[d.name] = seeds
    (CV.parent / "cv_summary.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
