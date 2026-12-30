#!/usr/bin/env python3
"""Scene-grouped 5-fold cross-validation of the vial detectors: YOLO11n, YOLO26n, SSDLite320, LR-ASPP, two U-Nets.

Why: the original split puts near-duplicates of both test photos in the training set, and 5 held-out photos are too
few to compare models. Here photos of the same arrangement always share a fold, every photo is tested exactly once,
and the last epoch is used (no checkpoint is chosen on a test fold).

The segmentation models predict background / DOD / vial per pixel; each connected region becomes one box, scored by
its mean class probability, so all models go through the same box metrics.

  .venv/bin/python tools/paper/detector_cv.py --model unet            # one model, all folds
  .venv/bin/python tools/paper/detector_cv.py --model unet --fold 0 --epochs 2   # smoke test
Output: output/results/paper/cv/<model>/seed<S>/fold<k>.json (raw predictions), plus weights in runs/paper_cv/ (untracked)
"""
import argparse
import json
import random
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.vision.vial_detector import _letterbox  # noqa: E402

COCO = ROOT / "data/dataset/RobotArm.v1i.coco-segmentation"
OUT = ROOT / "output/results/paper/cv"
WORK = ROOT / "runs/paper_cv"
NAMES = ["DOD", "Vial"]
# Photos of one arrangement stay together (grouped by eye from the 16 photos; ids are the file-name prefixes).
FOLDS = [
    ["a8cb5589", "a9dbe8fd", "2ffae583"],              # 2-V-3-I-1 row (the leaked test photo and its twin); single 2
    ["96ce128f", "e3c7795f", "e96e4d21"],              # 2-1-3 row (the other leaked pair); single 3
    ["36c3c0e1", "b62418f0", "c7595211"],              # 2-3-1 row and its close-up; top view
    ["43b75098", "6d004e96", "7fe0da9b"],              # capped 1, 2 and the far row
    ["59253318", "4e12cdac", "e5512989", "ec648153"],  # labelled inhaler beside vials
]
EPOCHS = {"yolo11n": 220, "yolo26n": 220, "ssdlite": 140, "unet": 120, "unet_mnv2": 120, "lraspp": 120}
SEG_SIZE = 384
MIN_SCORE = 0.05
MIN_AREA = 60                                          # pixels at SEG_SIZE: smaller regions are specks


def load_all():
    items = {}
    for split in ("train", "valid", "test"):
        ann = json.loads(next((COCO / split).glob("*.json")).read_text())
        names = {c["id"]: c["name"] for c in ann["categories"]}
        for im in ann["images"]:
            bgr = cv2.imread(str(COCO / split / im["file_name"]))
            mask = np.zeros(bgr.shape[:2], np.uint8)
            boxes, labels = [], []
            for a in (a for a in ann["annotations"] if a["image_id"] == im["id"]):
                cls = 0 if names[a["category_id"]] == "DOD" else 1
                for poly in a["segmentation"]:
                    cv2.fillPoly(mask, [np.round(np.array(poly).reshape(-1, 2)).astype(np.int32)], cls + 1)
                x, y, w, h = a["bbox"]
                boxes.append([x, y, x + w, y + h])
                labels.append(cls)
            items[im["file_name"][:8]] = {"id": im["file_name"][:8], "bgr": bgr, "mask": mask, "split": split,
                                          "boxes": np.array(boxes, np.float32), "labels": np.array(labels)}
    assert sorted(items) == sorted(i for f in FOLDS for i in f), "folds must cover every photo once"
    return items


# ---------------------------------------------------------------- segmentation models
def conv(i, o):
    return nn.Sequential(nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True),
                         nn.Conv2d(o, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True))


class UNet(nn.Module):
    """U-Net (Ronneberger et al. 2015) with batch norm and same padding, from scratch."""
    def __init__(self, n=3, b=32):
        super().__init__()
        w = [b, 2 * b, 4 * b, 8 * b, 16 * b]
        self.down = nn.ModuleList([conv(3, w[0])] + [conv(w[i], w[i + 1]) for i in range(4)])
        self.up = nn.ModuleList([nn.ConvTranspose2d(w[i + 1], w[i], 2, 2) for i in reversed(range(4))])
        self.dec = nn.ModuleList([conv(2 * w[i], w[i]) for i in reversed(range(4))])
        self.out = nn.Conv2d(w[0], n, 1)

    def forward(self, x):
        x, skips = (x - 0.5) / 0.25, []
        for i, d in enumerate(self.down):
            x = d(x if i == 0 else F.max_pool2d(x, 2))
            skips.append(x)
        for up, dec, s in zip(self.up, self.dec, reversed(skips[:-1])):
            x = dec(torch.cat([up(x), s], 1))
        return self.out(x)


class Norm(nn.Module):
    def __init__(self):
        super().__init__()
        self.register_buffer("m", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("s", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))

    def forward(self, x):
        return (x - self.m) / self.s


class UNetMobile(nn.Module):
    """U-Net decoder on an ImageNet-pretrained MobileNetV2 encoder."""
    def __init__(self, n=3):
        super().__init__()
        from torchvision.models import MobileNet_V2_Weights, mobilenet_v2
        f = mobilenet_v2(weights=MobileNet_V2_Weights.DEFAULT).features
        self.norm = Norm()
        self.enc = nn.ModuleList([f[:2], f[2:4], f[4:7], f[7:14], f[14:18]])     # strides 2 4 8 16 32
        ch = [16, 24, 32, 96, 320]
        self.up = nn.ModuleList([nn.ConvTranspose2d(ch[i + 1], ch[i], 2, 2) for i in reversed(range(4))])
        self.dec = nn.ModuleList([conv(2 * ch[i], ch[i]) for i in reversed(range(4))])
        self.last = nn.Sequential(nn.ConvTranspose2d(16, 16, 2, 2), conv(16, 16), nn.Conv2d(16, n, 1))

    def forward(self, x):
        x, skips = self.norm(x), []
        for e in self.enc:
            x = e(x)
            skips.append(x)
        for up, dec, s in zip(self.up, self.dec, reversed(skips[:-1])):
            x = dec(torch.cat([up(x), s], 1))
        return self.last(x)


class LRASPP(nn.Module):
    """LR-ASPP on MobileNetV3-Large, pretrained on COCO (VOC classes), new classifier head."""
    def __init__(self, n=3):
        super().__init__()
        from torchvision.models.segmentation import LRASPP_MobileNet_V3_Large_Weights, lraspp_mobilenet_v3_large
        self.norm, self.net = Norm(), lraspp_mobilenet_v3_large(weights=LRASPP_MobileNet_V3_Large_Weights.DEFAULT)
        c = self.net.classifier
        c.low_classifier = nn.Conv2d(c.low_classifier.in_channels, n, 1)
        c.high_classifier = nn.Conv2d(c.high_classifier.in_channels, n, 1)

    def forward(self, x):
        return self.net(self.norm(x))["out"]


SEG = {"unet": UNet, "unet_mnv2": UNetMobile, "lraspp": LRASPP}


def seg_augment(img, mask, rng):
    """Same kind and strength of augmentation as the detectors: flip, scale, shift, small rotation, colour."""
    n = SEG_SIZE
    M = cv2.getRotationMatrix2D((n / 2, n / 2), rng.uniform(-5, 5), rng.uniform(0.65, 1.35))
    M[:, 2] += [rng.uniform(-0.1, 0.1) * n, rng.uniform(-0.1, 0.1) * n]
    img = cv2.warpAffine(img, M, (n, n), borderValue=(114, 114, 114))
    mask = cv2.warpAffine(mask, M, (n, n), flags=cv2.INTER_NEAREST, borderValue=0)
    if rng.random() < 0.5:
        img, mask = img[:, ::-1], mask[:, ::-1]
    hsv = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[..., 0] = (hsv[..., 0] + rng.uniform(-3, 3)) % 180
    hsv[..., 1] = np.clip(hsv[..., 1] * rng.uniform(0.7, 1.3), 0, 255)
    hsv[..., 2] = np.clip(hsv[..., 2] * rng.uniform(0.7, 1.3), 0, 255)
    return cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR), np.ascontiguousarray(mask)


def to_tensor(bgr):
    return torch.from_numpy(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).transpose(2, 0, 1).copy()).float() / 255


def seg_loss(logits, y):
    ce = F.cross_entropy(logits, y, weight=torch.tensor([0.3, 1.0, 1.0], device=logits.device))
    p, t = logits.softmax(1)[:, 1:], F.one_hot(y, 3).permute(0, 3, 1, 2)[:, 1:].float()
    dice = (2 * (p * t).sum((0, 2, 3)) + 1) / (p.sum((0, 2, 3)) + t.sum((0, 2, 3)) + 1)
    return ce + 1 - dice.mean()


def seg_train(name, train, epochs, dev, seed):
    rng, net = random.Random(seed), SEG[name]().to(dev)
    lb = []
    for s in train:
        img, sc, px, py = _letterbox(s["bgr"], SEG_SIZE)
        h, w = s["mask"].shape
        m = np.zeros((SEG_SIZE, SEG_SIZE), np.uint8)
        nw, nh = int(round(w * sc)), int(round(h * sc))
        m[py:py + nh, px:px + nw] = cv2.resize(s["mask"], (nw, nh), interpolation=cv2.INTER_NEAREST)
        lb.append((img, m))
    lr = 1e-3 if name == "unet" else 5e-4
    opt = torch.optim.AdamW(net.parameters(), lr=lr, weight_decay=1e-4)
    reps, bs = 8, 6
    steps = epochs * max(1, len(lb) * reps // bs)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, lr, total_steps=steps, pct_start=0.1)
    hist, step = [], 0
    for ep in range(epochs):
        net.train()
        items = [seg_augment(*lb[i], rng) for _ in range(reps) for i in range(len(lb))]
        rng.shuffle(items)
        tot, k = 0.0, 0
        for i in range(0, len(items) - bs + 1, bs):
            if step >= steps:
                break
            x = torch.stack([to_tensor(a) for a, _ in items[i:i + bs]]).to(dev)
            y = torch.stack([torch.from_numpy(m).long() for _, m in items[i:i + bs]]).to(dev)
            loss = seg_loss(net(x), y)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 5.0)
            opt.step()
            sched.step()
            step, tot, k = step + 1, tot + float(loss.item()), k + 1
        hist.append(round(tot / max(1, k), 4))
        if ep % 20 == 0 or ep == epochs - 1:
            print(f"  ep {ep + 1}/{epochs} loss {hist[-1]}", flush=True)
    return net.eval(), hist


def seg_boxes(prob, scale, px, py, shape):
    """Class map -> one box per connected region, in photo pixels."""
    H, W = shape
    cls, out = prob.argmax(0), []
    for c in (1, 2):
        n, lab, st, _ = cv2.connectedComponentsWithStats((cls == c).astype(np.uint8), connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = st[i]
            if area >= MIN_AREA:
                b = [(x - px) / scale, (y - py) / scale, (x + w - px) / scale, (y + h - py) / scale]
                out.append({"cls": c - 1, "score": round(float(prob[c][lab == i].mean()), 4),
                            "box": [round(float(np.clip(v, 0, m)), 1) for v, m in zip(b, (W, H, W, H))]})
    return out


def seg_predict(net, bgr, dev, want_mask=False):
    img, sc, px, py = _letterbox(bgr, SEG_SIZE)
    with torch.no_grad():
        prob = net(to_tensor(img)[None].to(dev)).softmax(1)[0].cpu().numpy()
    out = seg_boxes(prob, sc, px, py, bgr.shape[:2])
    if not want_mask:
        return out
    h, w = bgr.shape[:2]
    m = prob.argmax(0).astype(np.uint8)[py:py + int(round(h * sc)), px:px + int(round(w * sc))]
    return out, cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)


# ---------------------------------------------------------------- box detectors (the project's own recipes)
def yolo_train(name, train, test, epochs, fold, seed):
    import matplotlib.font_manager as fm                       # same macOS font workaround as tools/train/train_yolo.py
    if hasattr(fm, "_get_macos_fonts"):
        orig = fm._get_macos_fonts

        def fonts():
            try:
                return orig()
            except KeyError:
                return []
        fm._get_macos_fonts = fonts
    from ultralytics import YOLO
    d = WORK / "data" / f"{name}_s{seed}_f{fold}"
    shutil.rmtree(d, ignore_errors=True)
    for sp, items in (("train", train), ("val", test)):
        for sub in ("images", "labels"):
            (d / sp / sub).mkdir(parents=True)
        for s in items:
            h, w = s["bgr"].shape[:2]
            cv2.imwrite(str(d / sp / "images" / f"{s['id']}.png"), s["bgr"])
            (d / sp / "labels" / f"{s['id']}.txt").write_text("".join(
                f"{c} {(b[0] + b[2]) / 2 / w:.6f} {(b[1] + b[3]) / 2 / h:.6f} {(b[2] - b[0]) / w:.6f} {(b[3] - b[1]) / h:.6f}\n"
                for c, b in zip(s["labels"], s["boxes"])))
    (d / "data.yaml").write_text(f"path: {d}\ntrain: train/images\nval: val/images\nnc: 2\nnames: ['DOD', 'Vial']\n")
    # settings of the deployed v7 model; val=False and last.pt, so the test fold cannot influence training
    YOLO(str(ROOT / f"{name}.pt")).train(
        data=str(d / "data.yaml"), epochs=epochs, imgsz=640, batch=6, nbs=6, device="mps", optimizer="AdamW", lr0=5e-4, lrf=0.01,
        weight_decay=1e-3, warmup_epochs=min(15, epochs // 4), cos_lr=True, close_mosaic=min(70, epochs // 3), mosaic=0.35, erasing=0.0,
        fliplr=0.5, flipud=0.0, scale=0.35, translate=0.08, degrees=5.0, hsv_h=0.01, hsv_s=0.3, hsv_v=0.3, cls=1.0, patience=0, seed=seed,
        val=False, plots=False, verbose=False, project=str(WORK / "yolo"), name=f"{name}_s{seed}_f{fold}", exist_ok=True)
    last = WORK / "yolo" / f"{name}_s{seed}_f{fold}" / "weights" / "last.pt"
    csv = (last.parents[1] / "results.csv")
    hist = []
    if csv.exists():
        rows = [r.split(",") for r in csv.read_text().strip().splitlines()]
        cols = [i for i, c in enumerate(rows[0]) if c.strip().startswith("train/")]
        hist = [round(sum(float(r[i]) for i in cols), 4) for r in rows[1:]]
    return YOLO(str(last)), hist, last


def yolo_predict(model, bgr):
    r = model.predict(bgr, imgsz=640, conf=MIN_SCORE, iou=0.45, device="mps", verbose=False)[0].boxes
    return [{"cls": int(c), "score": round(float(s), 4), "box": [round(float(v), 1) for v in b]}
            for b, s, c in zip(r.xyxy.cpu().numpy(), r.conf.cpu().numpy(), r.cls.cpu().numpy())]


def ssd_train(train, epochs, dev, seed):
    from tools.train import train_ssdlite as T
    samples = []
    for s in train:
        img, sc, px, py = _letterbox(s["bgr"], T.IMGSZ)
        samples.append({"lb_bgr": img, "boxes_lb": s["boxes"] * sc + np.array([px, py, px, py], np.float32), "labels_ssd": s["labels"].astype(np.int64) + 1})
    net, rng, warm = T.build_ssdlite_model().to(dev), random.Random(seed), min(20, epochs)
    wrap = T.SSDLiteOnnxWrapper(net, T._compute_anchors_xyxy(net)).to(dev)
    for p in net.backbone.parameters():
        p.requires_grad = False
    opt, sched, hist = torch.optim.AdamW(net.head.parameters(), lr=1.5e-3, weight_decay=1e-4), None, []
    for ep in range(1, epochs + 1):
        if ep == warm + 1:
            for p in net.backbone.parameters():
                p.requires_grad = True
            opt = torch.optim.AdamW([{"params": list(net.backbone.parameters()), "lr": 2.5e-4},
                                     {"params": list(net.head.parameters()), "lr": 7.5e-4}], weight_decay=1e-4)
            sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, max(1, epochs - warm), 1e-5)
        net.train()
        if ep <= warm:
            net.backbone.eval()
        items = [T._augment_letterboxed(s, rng) for _ in range(8) for s in samples]
        items = [i for i in items if len(i[1])]
        rng.shuffle(items)
        tot, k = 0.0, 0
        for i in range(0, len(items), 6):
            ch = items[i:i + 6]
            if len(ch) < 2:
                continue
            loss = sum(net([torch.from_numpy(c[0]).to(dev) for c in ch],
                           [{"boxes": torch.from_numpy(c[1]).float().to(dev), "labels": torch.from_numpy(c[2]).to(dev)} for c in ch]).values())
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 5.0)
            opt.step()
            tot, k = tot + float(loss.item()), k + 1
        if sched:
            sched.step()
        hist.append(round(tot / max(1, k), 4))
        if ep % 20 == 0:
            print(f"  ep {ep}/{epochs} loss {hist[-1]}", flush=True)
    return wrap.eval(), hist


def ssd_predict(wrap, bgr, dev):
    from tools.train import train_ssdlite as T
    img, *_ = _letterbox(bgr, T.IMGSZ)
    with torch.no_grad():
        raw = wrap(T._to_chw_tensor(img)[None].to(dev)).cpu().numpy()
    return [{"cls": d["cls_id"], "score": d["score"], "box": [float(v) for v in d["box"]]} for d in T._decode_raw_layout_b(raw, bgr.shape[:2], conf=MIN_SCORE)]


def fit(model, train, test, epochs, fold, seed, dev):
    """-> (predict(bgr) -> detections, module or path to save, loss history)"""
    if model.startswith("yolo"):
        m, hist, path = yolo_train(model, train, test, epochs, fold, seed)
        return (lambda im: yolo_predict(m, im)), path, hist
    if model == "ssdlite":
        m, hist = ssd_train(train, epochs, dev, seed)
        return (lambda im: ssd_predict(m, im, dev)), m, hist
    m, hist = seg_train(model, train, epochs, dev, seed)
    return (lambda im: seg_predict(m, im, dev)), m, hist


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, choices=list(EPOCHS))
    ap.add_argument("--fold", type=int, help="only this fold (default: all)")
    ap.add_argument("--epochs", type=int)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=str(OUT))
    a = ap.parse_args()
    items, dev = load_all(), torch.device("mps" if torch.backends.mps.is_available() else "cpu")
    epochs = a.epochs or EPOCHS[a.model]
    ood = [(p, cv2.imread(str(p))) for p in sorted((ROOT / "data/ood_web/raw").glob("*/*"))]
    ood = [(p, im) for p, im in ood if im is not None]
    hard = [(p, cv2.imread(str(p))) for p in sorted((ROOT / "data/dataset_vial_ood_yolo/images/test_hard_ood").glob("*.jpg"))]
    for k in ([a.fold] if a.fold is not None else range(len(FOLDS))):
        random.seed(a.seed), np.random.seed(a.seed), torch.manual_seed(a.seed)
        test = [items[i] for i in FOLDS[k]]
        train = [s for i, s in sorted(items.items()) if i not in FOLDS[k]]
        print(f"[{a.model}] seed {a.seed} fold {k}: {len(train)} train / {len(test)} test, {epochs} epochs", flush=True)
        t0 = time.time()
        predict, net, hist = fit(a.model, train, test, epochs, k, a.seed, dev)
        sec = round(time.time() - t0, 1)
        rec = {"model": a.model, "seed": a.seed, "fold": k, "epochs": epochs, "train_s": sec, "train_ids": [s["id"] for s in train], "loss": hist, "images": [], "ood_web": [], "hard_ood": []}
        for s in test:
            r = {"id": s["id"], "gt": [{"cls": int(c), "box": [float(v) for v in b]} for c, b in zip(s["labels"], s["boxes"])], "pred": predict(s["bgr"])}
            if a.model in SEG:
                _, m = seg_predict(net, s["bgr"], dev, want_mask=True)
                r["pixels"] = {n: [int(((m == c) & (s["mask"] == c)).sum()), int((m == c).sum()), int((s["mask"] == c).sum())] for c, n in ((1, "DOD"), (2, "Vial"))}
            rec["images"].append(r)
        rec["ood_web"] = [{"id": f"{p.parent.name}/{p.name}", "pred": predict(im)} for p, im in ood]
        rec["hard_ood"] = [{"id": p.name, "pred": predict(im)} for p, im in hard]
        d = Path(a.out) / a.model / f"seed{a.seed}"
        d.mkdir(parents=True, exist_ok=True)
        (d / f"fold{k}.json").write_text(json.dumps(rec))
        if isinstance(net, nn.Module):
            WORK.mkdir(parents=True, exist_ok=True)
            torch.save(net.state_dict(), WORK / f"{a.model}_s{a.seed}_f{k}.pt")
        n = sum(len(r["gt"]) for r in rec["images"])
        print(f"  done in {sec}s: {sum(sum(p['score'] >= 0.35 for p in r['pred']) for r in rec['images'])} detections at 0.35 for {n} objects", flush=True)


if __name__ == "__main__":
    main()
