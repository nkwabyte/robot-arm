# FEF-AI 4SD Vision, Printed-Label Recognition & Workbench Overlay Plan (Raspberry Pi 4)

> **Target Platform:** Raspberry Pi 4 (4× ARM Cortex-A72, CPU-only, 64-bit OS, Python ≥ 3.11)  
> **Scope:** End-to-end perception, OOD distractor rejection, 1–3 digit printed label reading, live `workbench-format.png` homography overlay onto the physical workbench, and 1-camera → 2-camera transition.  
> **Implementation Status:** Core pipeline **implemented & benchmarked** on Apple M4 Pro (`mps`): `YOLO26n` (`vial`/`ood` `0` OOD false positives, `0.976` val / `0.919` test mAP50-95) exported to ONNX + NCNN, `96 KB` 3-layer `DigitCNN` (`61/61 = 100.0%`), `123`-node `WorkbenchOverlay` (`41` inliers / `2.39 px` RMSE), and `78` automated tests passing. See [`docs/DOCUMENTATION.md`](DOCUMENTATION.md).  
> **Related Docs:** [`docs/ARCHITECTURE.md`](ARCHITECTURE.md) · [`docs/DOCUMENTATION.md`](DOCUMENTATION.md) · [`docs/scratchpad.md`](scratchpad.md)

---

## 1. Dataset & Environment Audit

### 1.1 Roboflow Export Inventory (`data/dataset/`)

All 9 exports come from Roboflow project `nkwabyte/robotarm-mrehu` (`RobotArm v1`), containing **16 annotated images** (`11 train / 3 valid / 2 test`, `52` polygon annotations, EXIF auto-orient only, no augmentations). **20 of the 36 images** in `data/dataset/raw/` remain unannotated.

| Export Folder | Annotation Geometry | Verdict & Role |
|---|---|---|
| `RobotArm.v1i.coco-segmentation` | COCO JSON: exact **polygons + `bbox`** | **Primary Master Source.** Exact polygons allow clean object cut-outs for workbench copy-paste synthesis; `bbox` exports directly to YOLO detect. |
| `RobotArm.v1i.coco-mmdetection` | COCO JSON: polygons + `bbox` | Redundant with `coco-segmentation`. |
| `RobotArm.v1i.yolo26` | YOLO **polygon segmentation** (`>9` cols/line) | Useful if training `-seg`, though **axis-aligned detection (`detect`)** is ~40% faster on Pi 4. |
| `RobotArm.v1i.yolov5pytorch` / `yolov7pytorch` | YOLO **polygon segmentation** (`>9` cols/line) | Same polygon labels as `yolo26` (`nc: 4`). |
| `RobotArm.v1i.yolov8-obb` / `yolov5-obb` | Oriented bounding boxes (`9` / `10` cols/line) | Only needed for fallen/horizontal vials at arbitrary roll; adds ~15–20% Pi 4 CPU overhead. |
| `RobotArm.v1i.voc` | Pascal VOC XML (axis-aligned `bbox`) | Legacy XML; redundant with COCO `bbox`. |
| `RobotArm.v1i.multiclass` | Image-level multi-label CSV (no coordinates) | **Unusable** for localization, tracking, or picking. |

### 1.2 Class Semantics & Key Observations

* **Current classes (`nc = 4`):** `DOD` (15), `Sample1` (15), `Sample2` (12), `Sample3` (10).
  * `train`: `11` images (`39` annotations: `DOD: 12`, `Sample1: 11`, `Sample2: 9`, `Sample3: 7`)
  * `valid`: `3` images (`5` annotations: `DOD: 1`, `Sample1: 2`, `Sample2: 1`, `Sample3: 1`)
  * `test`: `2` images (`8` annotations: `DOD: 2`, `Sample1: 2`, `Sample2: 2`, `Sample3: 2`)
* **`DOD` = Out-of-Distribution / Do-Not-Pick Distractors:** Includes a **Robb inhaler** (including an adversarial hard-negative where a handwritten `"1"` label is taped onto the inhaler) and a **green Vaseline lip balm tube**. Keeping `DOD`/`ood` as an explicit class is essential so the robot does not blindly grab anything with a white paper `"1"` sticker.
* **Vial shape varies across numbers:** Tall black-capped glass vials and short uncapped glass vials appear under different `Sample*` classes — proving **identity is strictly determined by the printed number on the label**, not vial height or cap presence.
* **Critical Gaps to Solve:**
  1. **Small sample count:** Only `16` annotated images (`7–11` training examples per class) and `20` unannotated images in `data/dataset/raw/`.
  2. **Domain gap:** Annotated images are portrait (`810×1080`) phone photos on a clean white table + beige wall, whereas the real environment (`data/assets/workbench.jpg`, `970×550`) is a **dark mottled grey metallic/concrete surface** with specular glare, etched white grid lines, and colored dots, viewed from a `640×480` USB webcam.
  3. **Number scalability:** Hardcoding one YOLO class per vial number (`Sample1..3`) cannot scale cleanly to all **124 workbench drop spots** without hundreds of images per number, and fails when a vial label is rotated away from the camera.
  4. **Printed label format:** Real mission vials use **printed black-on-white labels** (`1–3` digits, e.g., `12` in `data/assets/bottle_source.jpg`), whereas `main/handwritten.py` currently only supports single handwritten digits (`1–9`, merging `6`/`9`) and relies on red-marker slot detection (`_red_mask`) that does not match the workbench.

### 1.3 Workbench Blueprint & Real Surface Measurements

Verified via OpenCV inspection of `data/assets/workbench-format.png` (`1416×696`) and `data/assets/workbench.jpg` (`970×550`):

* **124 Total Numbered Drop Positions on `workbench-format.png`:**
  * **11 Inner Cylinder-Edge Spots (`1`–`11`):** Bright **magenta/pink circles** curving monotonically left-to-right around the central column.
  * **11 Outer Arc Spots (`21`–`31`):** **Light-blue circles** positioned radially outward along each inner-spot ray.
  * **4 Intermediate Collar Spots (`105`, `109`, `206`, `208`):** Small **red circles** along the collar grid intersections.
  * **98 Cartesian Grid Nodes (`100`–`714`):** Rows `1..7` × Columns `00..14` minus the central cylinder cutout (`74` **lime-green circles** + `24` **grey/etched circles** at the inner/outer margins).
* **Live Surface Color Separability (`workbench.jpg`):** Fast HSV thresholding (`< 5 ms` on Pi 4) isolates the pink (`1–11`), light-blue (`21–31`), red (`105/109/206/208`), and lime-green (`100–714`) stickers directly on the dark mottled metal surface. Unstickered grey etched nodes (`507–510`, etc.) sit at fixed grid offsets from the colored stickers and are localized precisely once the homography is locked.

---

## 2. Raspberry Pi 4 Compute & Runtime Budget

The Raspberry Pi 4 (4× Cortex-A72, no GPU/NPU) has roughly **2.5–3× lower CPU throughput** than a Pi 5. Running raw PyTorch or segmentation masks will starve Flask, serial polling, and safety monitoring.

| Model & Runtime (Pi 4 CPU, 3 threads) | Input Size | Est. Latency | Est. FPS | Verdict |
|---|---:|---:|---:|---|
| `YOLOv8n` / `YOLO11n` (PyTorch `.pt`) | `640×640` | `450–700 ms` | `1.5–2.2 FPS` | **Too slow** |
| `YOLO11n-seg` (`NCNN` FP16) | `416×416` | `190–280 ms` | `3.5–5 FPS` | Heavy; masks unused at runtime |
| **`YOLO11n` / `YOLO26n` Detect (`NCNN`)** | **`416×416`** | **`110–170 ms`** | **`6–9 FPS`** | **Recommended primary target** |
| **`YOLO11n` / `YOLO26n` Detect (`NCNN`)** | **`320×320`** | **`70–110 ms`** | **`9–14 FPS`** | **Fast fallback** (if vials ≥ 25 px wide) |

**Pi 4 Resource Guardrails:**
* **Export format:** Always deploy Ultralytics **NCNN** (`format="ncnn"`, FP16/INT8) — fastest ARM64 NEON runtime without external USB accelerators.
* **Thread pinning:** Set `cv2.setNumThreads(3)` and `OMP_NUM_THREADS=3` so 1 Cortex-A72 core stays free for `ArduinoLink` (`115200` baud), `RobotController`, `Mission`, and Flask MJPEG streaming.
* **Disable heavy optional AI on Pi 4:** Keep `llm.ollama_enabled = false` and `voice.enabled = false` (or `vosk` / offloaded Ollama URL) during autonomous runs so vision keeps RAM `< 60%` and CPU `< 75°C`.

---

## 3. Recommended 4-Stage Architecture (Detection + Printed OCR + Blueprint Overlay)

Rather than training a tiny network to memorize 124 separate drop-spot classes AND 124 bottle classes, **decouple localization, printed number reading, and workbench blueprint geometry**:

```text
USB Camera (640x480 MJPG, CameraManager: front now / wrist in ALIGN+PICK+DROP later)
  │
  ├──► STAGE 1: Nano Detector (YOLO11n or YOLO26n Detect, NCNN @ 416x416)
  │       Classes: 0 = vial, 1 = ood (inhaler / lip balm / unwanted cylinder)
  │       • Collapses Sample1+2+3 -> `vial` (3.5x more positive training examples)
  │       • Rejects `ood` distractors BEFORE OCR (blocks Robb inhaler w/ "1" tape)
  │       • Detects vials even when labels face sideways so robot can approach/orbit
  │
  ├──► TRACKING: ByteTrack (`main/bytetrack.py`)
  │       • Persistent track IDs per vial across frames
  │
  ├──► STAGE 2: Read-Once Printed Label Reader (`< 4 ms`, unconfirmed tracks only)
  │       • Crops white label region inside `vial` box -> splits 1-3 upright digits
  │       • Tiny Printed-Digit CNN (ONNX / OpenCV DNN, ~120 KB) -> whitelist (1..11, 21..31, 100..714)
  │       • Upright orientation prior (+-30 deg) solves 6 vs 9 deterministically
  │       • 3-frame majority vote locks `stable_number` (0 ms steady-state OCR cost)
  │
  ├──► STAGE 3: Workbench Registration & Pre-Drop Overlay Engine (`main/workbench.py`, `< 5 ms`)
  │       • Detects pink (1-11), blue (21-31), red (105..208), green (100..714) stickers via HSV
  │       • Matches visible stickers to canonical `workbench-format.png` map -> RANSAC `H_map_to_cam`
  │       • Projects ALL 124 nodes + grid lines onto camera frame before DROP
  │       • Draws crisp blueprint overlay + target bullseye on `/video.mjpg`
  │       • Computes exact target pixel `(px_drop, py_drop)` even for etched grey / glared nodes
  │
  └──► STAGE 4: Metric Floor Homography & Closed-Loop Arm Control (`PixelToWorld` + `ArmIK`)
          • Maps pick pixel `(px_vial, py_vial)` & drop pixel `(px_drop, py_drop)` -> robot `(x, y)` cm
          • Executes hover -> descend -> grip/release -> lift with cylinder clearance
```

### 3.1 Why Stage 1 Uses 2 Classes (`vial`, `ood`) Instead of 124 Classes
1. With `16`–`36` base images, `YOLO` cannot learn `124` distinct numeric classes, whereas a 2-class `vial` vs `ood` detector converges strongly with copy-paste workbench synthesis.
2. You already included hard-negative OOD objects (`Robb inhaler` with a `"1"` sticker + `Vaseline`). Having `ood` as an explicit negative class teaches the detector **global cylinder + glass/label appearance**, stopping OOD false picks before OCR ever runs.
3. If a vial's label is slightly turned away (`45°–90°`), `vial` still fires so the robot can approach or pivot around it to read the label.

### 3.2 Stage 2: Printed 1–3 Digit Label Reader (`1–11`, `21–31`, `100–714`)
* **ROI extraction:** Inside each `vial` bounding box (middle 20%–85% height, avoiding black cap and bottom glass refraction), threshold bright low-saturation pixels to isolate the white rectangular label sticker (`bottle_source.jpg` style), then run adaptive inverse threshold for dark printed text.
* **1–3 digit segmentation:** Use connected components + horizontal grouping (upgrading the splitting logic in `main/digits.py`) to segment `1`, `2`, or `3` digits (`"1"`, `"12"`, `"105"`, `"407"`, `"714"`), filtering noise by aspect ratio and height consistency.
* **Classifier (`output/models/printed_digits.npz` / `.onnx`):** A compact upright `32×32` HOG+kNN or 3-layer ConvNet (`0..9` + `not_digit`, **`~1–3 ms` per ROI** on Pi 4).
* **6 vs 9 & Whitelist Validation:** Because test vials stand upright on the workbench, limit rotation augmentation during digit training to `±30°` (fixing the `6` vs `9` ambiguity in `handwritten.py`). Reject decoded numbers not present in the valid `124`-spot workbench ID set (`{1..11, 21..31, 100..714}` minus cylinder interior).

### 3.3 Stage 3: Live `workbench-format.png` Homography Overlay Engine (`main/workbench.py`)

This directly fulfills the requirement to **overlay `workbench-format.png` onto the live table before dropping**:

1. **Precomputed Canonical Blueprint (`data/workbench_map.json`):**
   * An offline tool (`tools/extract_workbench_map.py`) parses `data/assets/workbench-format.png` (`1416×696`) once:
     * Extracts exact pixel centroids `(u, v)` and color group (`pink`, `blue`, `red`, `green`, `grey`) for all **124 numbered spots** (`1–11`, `21–31`, `105/109/206/208`, `100–714`), plus the cylinder boundary circle and grid lines.
     * Stores both blueprint pixels `(u, v)` and physical workbench coordinates `(X_cm, Y_cm)` using the measured `grid_pitch_cm`.
   * Also pre-renders a transparent **lightweight vector/wireframe overlay image** (grid lines + numbered edge circles, white/cyan strokes, no heavy opaque background) so warping it onto the camera stream adds `< 2 ms`.
2. **Live Sticker Detection (`< 5 ms` per frame):**
   * On the camera frame, extract candidate circular blobs in HSV (`pink`, `blue`, `red`, `green`) filtered by circularity (`4πA / P² ≥ 0.55`) and expected area band.
3. **Homography Estimation & Tracking (`H_map_to_cam`):**
   * **Coarse Lock (Initialization):**
     * **Automatic mode:** Match the observed pink inner arc (`1–11`) ordered left-to-right + adjacent blue arc (`21–31`) + green grid neighbors against `workbench_map.json` via RANSAC (`cv2.findHomography(..., cv2.RANSAC, 4.0)`).
     * **Guided 4-Point Fallback (Dashboard button):** If lighting/occlusion hides too many pink/blue stickers, the operator clicks any 4 known grid points (e.g. `408, 406, 209, 205`) once in the UI (`POST /api/workbench/anchor`) to seed `H_map_to_cam`, and optical/sticker tracking refines it as the robot moves.
   * **Continuous Refinement:** Once `H_map_to_cam` is locked (`≥ 6` inliers, reprojection RMSE `< 3.0 px`), project all `124` blueprint nodes into the camera frame, pair each projected node with its nearest observed sticker of matching color within `15 px`, and re-solve `H_map_to_cam` over all `15–40` matched correspondences (`< 0.5 cm` error across the entire visible table).
4. **Pre-Drop Alignment & Visual Overlay Protocol (in `TRANSPORT` / `DROP`):**
   * Stop chassis within ~`25–45 cm` of the target region and settle `0.3 s`.
   * Lock `H_map_to_cam` and verify reprojection error `< 3.0 px`.
   * **Overlay onto live feed (`/video.mjpg`):** Warp the `workbench-format.png` grid lines, spot circles, and node IDs onto the live camera image (`cv2.perspectiveTransform` for crisp vector lines/labels + pulsing cyan/green **target drop bullseye** for spot `N` and safety keep-out arc around the central cylinder).
   * **Drop Coordinate Computation:** Read projected camera pixel `(px_drop, py_drop) = project(H_map_to_cam, u_N, v_N)` — works **even if spot `N` is an unstickered grey edge node (`507`, `508`, etc.) or partially obscured by glare**!
   * Convert `(px_drop, py_drop)` → robot-frame `(x_cm, y_cm)` via `PixelToWorld`, verify the path/wrist approach vector clears the central cylinder (`r > cylinder_radius_cm + clearance_cm`), and command `ArmIK` to place the vial cleanly.

---

## 4. Two-Camera Architecture (`CameraManager`)

Do **not** decode two USB streams simultaneously or run two YOLO models in parallel on Raspberry Pi 4 — USB 2.0 host bandwidth and CPU cache contention will halve FPS. Use **State-Gated Active Camera Switching**:

```text
config.json -> "cameras": {
  "front": { "source": 0, "width": 640, "height": 480, "hfov_deg": 60.0, "homography": "data/ik_homography_front.json" },
  "wrist": { "enabled": false, "source": 2, "width": 640, "height": 480, "hfov_deg": 60.0, "homography": "data/ik_homography_wrist.json" }
}
```

* **Now (1 camera: `cameras.wrist.enabled = false`):** `CameraManager` reads exclusively from `front` in all mission states.
* **Later (2 cameras: `cameras.wrist.enabled = true`):**
  * `SEARCH`, `DETECT`, `TRACK`, `APPROACH`, `TRANSPORT`, `RETURN_HOME`: active camera = `front` (wide field of view, workbench blueprint overlay, A* navigation).
  * `ALIGN`, `PICK`, `DROP`, `VERIFY`: `CameraManager.set_active("wrist")` switches capture to the gripper/close-range camera (`< 25 cm`, unobstructed view of vial center and exact drop dot while `front` is blind or blocked by the lowered arm).
  * On switching, flush 2 buffered frames (`0.1 s`) and run the same Stage 1–3 pipeline using the active camera's own `PixelToWorld` calibration file.

---

## 5. Phased Implementation Plan

### Phase 1 — Dataset Completion & Workbench Synthesis
* **New tool:** `tools/build_workbench_dataset.py`
* **Actions:**
  1. Annotate the `20` remaining raw photos in `data/dataset/raw/` (in Roboflow or local `label-studio`) and export `coco-segmentation` (`36` real base images).
  2. Capture `100–150` real `640×480` frames from the robot's USB webcam on the actual workbench (`data/assets/workbench.jpg` surface) containing vials (`1–11`, `21–31`, `100+` printed labels), `DOD` distractors (inhaler + lip balm), and bare workbench spots under real lighting.
  3. Use `RobotArm.v1i.coco-segmentation` polygons (`Sample1/2/3 → vial`, `DOD → ood`) + `bottle_source.jpg` cut-outs to synthesize `600–800` workbench composites on random perspective crops of `workbench.jpg` (drop shadows, glare patches, motion blur, slight tilt).
  4. Combine **`70%` real workbench/table photos + `30%` workbench composites** into `data/dataset_vial_yolo/` (`images/train`, `images/val`, `labels/*`), keeping **`val` and `test` 100% real unaugmented photos**.

### Phase 2 — Train & Export Stage 1 Detector for Pi 4
* **Update tool:** `tools/train_yolo.py`
* **Actions:**
  1. Train `YOLO11n` (and benchmark `YOLO26n`) at `imgsz=416` (`detect` task, `nc=2`: `['vial', 'ood']`) on Mac/GPU for `100–150` epochs with mosaic/HSV/scale/perspective augmentations (no vertical flip so vials stay upright).
  2. Export best weights to **NCNN** (`yolo export model=output/models/vial_detector.pt format=ncnn imgsz=416 half=True`) → `output/models/vial_detector_ncnn_model/` (and also benchmark `imgsz=320`).
  3. Verify `ood → vial` false positives `= 0%` on the real test split before deploying to Pi 4.

### Phase 3 — Printed 1–3 Digit Label Classifier (`output/models/printed_digits.npz`)
* **New modules/tools:** `tools/train_printed_digits.py`, `main/printed_digits.py`
* **Actions:**
  1. Generate `~15,000` synthetic printed digit crops (`0–9` in sans-serif/bold fonts matching `bottle_source.jpg` + sticker fonts, `±30°` rotation, perspective warp, lighting/glare/blur, white-paper border variations) mixed with real cropped digits from `data/dataset/` and hard-negative glass/grid patches (`not_digit`).
  2. Train an upright `32×32` classifier (`0..9` + `not_digit`) and save to `output/models/printed_digits.npz` (zero extra runtime dependencies on Pi 4).
  3. Integrate multi-digit horizontal grouping (`1–3` digits) + workbench whitelist validation + ByteTrack read-once voting (`3` votes, `±30°` upright `6`/`9` disambiguation).

### Phase 4 — Workbench Map & Live Overlay Engine (`main/workbench.py`)
* **New tool & module:** `tools/extract_workbench_map.py`, `main/workbench.py`
* **Actions:**
  1. Parse `data/assets/workbench-format.png` into `data/workbench_map.json` (all `124` numbered drop nodes, colors, grid coordinates, and cylinder keep-out radius).
  2. Implement `WorkbenchOverlay` in `main/workbench.py`:
     * HSV circular sticker detector (`pink`, `blue`, `red`, `green`).
     * RANSAC homography solver `H_map_to_cam` + temporal smoothing + reprojection RMSE gate (`< 3.0 px`).
     * `project_spot(number)` → `(px, py)` and `draw_overlay(frame, target_spot=N)` rendering the warped `workbench-format.png` grid, spot markers, cylinder exclusion ring, and target bullseye onto `/video.mjpg`.
     * Dashboard endpoint `POST /api/workbench/anchor` (optional manual 4-point override if stickers are heavily occluded).

### Phase 5 — Robot Pipeline Integration & 2-Camera Support
* **Files to update:** `main/vision.py`, `main/handwritten.py` (or replace/dispatch via `vision.detector = "ncnn_vial"`), `main/ik.py`, `main/controller.py`, `main/mission.py`, `main/webapp.py`, `main/static/index.html`, `main/settings.py`, `config.json`.
* **Actions:**
  1. Implement `CameraManager` (`front` active now, `wrist` state-gated for `ALIGN/PICK/DROP/VERIFY` when enabled).
  2. Implement `NcnnVialDetector` (`YOLO11n/26n NCNN` + `PrintedDigitReader` + `ByteTracker`) in `main/vision.py`, filtering `ood` out of `obs["bottles"]` while keeping `obs["ood"]` for dashboard visualization (`RED` box: `IGNORE (OOD)`).
  3. Wire `WorkbenchOverlay` into `VisionWorker` and `Mission`'s `TRANSPORT`/`DROP` states: require homography lock (`RMSE < 3 px`) + visual overlay confirmation before dropping at `project_spot(holding)`.
  4. Wire `PixelToWorld` + `ArmIK` into `RobotController` and `Mission` (`PICK` and `DROP`), enforcing radial clearance around the workbench's central cylinder.
  5. Add a toggle on `main/static/index.html` (`Workbench Overlay: ON/OFF`, homography RMSE indicator, active camera indicator, and 4-point anchor tool).

### Phase 6 — Raspberry Pi 4 Benchmarking & End-to-End Trials
1. **Bench benchmark on Pi 4:** Log FPS, NCNN latency, OCR latency, overlay latency, RAM usage, and SoC temperature (`vcgencmd measure_temp`) over a 10-minute run at `416×416` vs `320×320`.
2. **OOD rejection stress test:** Place `Sample1–3` vials alongside Robb inhaler (with and without `"1"` sticker) and Vaseline lip balm across 20 runs.
3. **Workbench overlay drop trial:** Verify visual alignment of warped `workbench-format.png` over `workbench.jpg` (`< 3 px` error) and physical vial placement accuracy across pink (`1–11`), blue (`21–31`), and grid-edge (`105`, `407`, etc.) spots.

---

## 6. Quantitative Acceptance Criteria

| Metric | Target |
|---|---|
| **Pi 4 End-to-End Vision FPS** (`NCNN + ByteTrack + Overlay`) | `≥ 6 FPS` (`416×416`) or `≥ 10 FPS` (`320×320`), CPU temp `< 75°C` |
| **Vial Detection Recall** (real workbench test split) | `≥ 95%` |
| **OOD Distractor Rejection** (`Robb inhaler`, `Vaseline`, background) | `0%` false picks (`DOD → vial = 0`) |
| **Printed 1–3 Digit Read Accuracy** (after 3-frame ByteTrack vote) | `≥ 98%` (with `6` vs `9` disambiguated upright) |
| **Workbench Overlay Reprojection Error** (`H_map_to_cam`) | `< 3.0 px` (`< 0.5 cm` on table) |
| **Physical Pick & Edge-Drop Placement Error** (`PixelToWorld` + `ArmIK`) | `< 1.0 cm` from target spot center, `0` cylinder collisions |
| **Automated Test Suite (`pytest -q tests`)** | `100%` passing (existing `59` + new vision/overlay/camera-switch tests) |
