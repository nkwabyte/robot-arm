"""Phase 5 integration tests: VialDetector + OOD rejection, synchronized ArmIK, Mission dual-cam, and /api/workbench."""
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from main.app import Robot
from main.hardware.arm import ArmController
from main.hardware.pca9685 import NullPCA9685
from main.vision.printed_digits import PrintedDigitReader
from main.core.settings import load_config
from main.vision.vial_detector import OnnxBoxBackend, TrackedVialDetector
from main.vision import annotate
from main.interface.webapp import create_app
from tools.data.build_workbench_dataset import map_category
from tools.train.train_printed_digits import _render_label_bgr, build_training_data

ROOT = Path(__file__).resolve().parents[1]


def _reader(tmp_path):
    wb_map = json.loads((ROOT / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    mp = ROOT / "output" / "models" / "printed_digits.npz"
    if not mp.exists():
        mp = tmp_path / "printed_digits.npz"
        X, y = build_training_data(ROOT / "data" / "assets" / "bottle_source.jpg")
        np.savez_compressed(str(mp), X=X, y=y)
    return PrintedDigitReader(mp, valid_ids=wb_map["valid_ids"])


def test_vial_detector_rejects_ood_and_reads_once(tmp_path):
    reader = _reader(tmp_path)
    lbl = _render_label_bgr("26")
    scene = np.full((360, 480, 3), 120, np.uint8)
    # Place printed "26" inside a tall vial region on left, and an OOD object on right
    scene[120:230, 50:230] = lbl
    vial_box = [45, 70, 235, 290]
    ood_box = [310, 80, 420, 290]

    def stub_backend(_frame):
        return [
            {"kind": "vial", "box": vial_box, "score": 0.92},
            {"kind": "ood", "box": ood_box, "score": 0.95},
        ]

    det = TrackedVialDetector(stub_backend, reader, {"number_vote_min": 3, "number_vote_window": 7,
                                                    "number_audit_every": 10, "bottle_height_cm": 6.0}, f_px=554.0)
    # Run 5 frames: votes confirm on frame 3, frames 4 & 5 skip OCR (reads stays 3)
    for _ in range(5):
        bottles, markers, oods = det.observe(scene)
        assert markers == []
        assert len(oods) == 1 and oods[0]["box"] == ood_box
        assert len(bottles) == 1
    assert bottles[0]["stable_number"] == 26
    assert det.reads == 3

    vis = annotate(scene, {"bottles": bottles, "markers": markers, "ood": oods}, "TEST")
    assert vis.shape == scene.shape


def test_arm_synchronized_proportional_interpolation():
    class RecordingPCA(NullPCA9685):
        def __init__(self):
            super().__init__()
            self.history = []

        def set_angle(self, channel, angle):
            super().set_angle(channel, angle)
            self.history.append((channel, round(angle, 2)))

    cfg = load_config()
    cfg["arm"]["step_delay_s"] = 0.0
    cfg["arm"]["poses"]["home"] = [90, 110, 150, 60]          # fixed start pose for the step count below
    cfg["arm"]["limits"].update(shoulder=[10, 175], elbow=[10, 170])
    pca = RecordingPCA()
    arm = ArmController(cfg, pca)
    arm.start()
    pca.history.clear()

    # Base +40 deg, shoulder +60 deg, elbow -60 deg -> 30 steps; base reaches 130 only on the final tick
    assert arm.move_to({"base": 130, "shoulder": 170, "elbow": 90}) is True
    base_writes = [a for ch, a in pca.history if ch == 0]
    shoulder_writes = [a for ch, a in pca.history if ch == 1]
    assert len(base_writes) == len(shoulder_writes) == 30
    assert base_writes[14] < 130.0
    assert base_writes[-1] == 130.0
    assert shoulder_writes[-1] == 170.0


def test_controller_ik_pick_and_place_with_fallback():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        assert robot.ctrl.request({"type": "mode", "mode": "manual"}, "cli")["ok"]
        # Reachable point in robot frame -> uses IK
        # short arm, no wrist (D43): upright only where the forearm hangs straight down (13.4 cm on the desk,
        # 12.5 cm on the plate) - farther out the pick / place is refused (test_vial_safety)
        r_pick = robot.ctrl.request({"type": "pick", "number": 1, "target_xy": [0.0, 13.4]}, "manual")
        assert r_pick["ok"] and robot.ctrl.holding == 1

        r_place = robot.ctrl.request({"type": "drop", "platform": 1, "target_xy": [0.0, 12.5]}, "manual")
        assert r_place["ok"] and robot.ctrl.holding is None

        # Unreachable point -> falls back cleanly to calibrated poses
        r_fb = robot.ctrl.request({"type": "pick", "number": 2, "target_xy": [0.0, 95.0]}, "manual")
        assert r_fb["ok"] and robot.ctrl.holding == 2
    finally:
        robot.shutdown()


def test_mission_dual_camera_state_gating():
    class SpyCam:
        def __init__(self):
            self.calls = []
            self.active_name = "front"

        def set_active(self, name):
            self.active_name = name
            self.calls.append(name)
            return name

    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        spy = SpyCam()
        robot.mission.camera = spy
        robot.mission._set("SEARCH", "scan")
        robot.mission._set("ALIGN", "close")
        robot.mission._set("PICK", "grab")
        robot.mission._set("TRANSPORT", "carry")
        robot.mission._set("DROP", "place")
        robot.mission._set("VERIFY", "check")
        # every state keeps the front camera: they all drive, and every AUTO pulse waits for fresh front-camera
        # frames for the vial keep-out map; the grasp check grabs its own wrist frames (App._grab_wrist)
        assert spy.calls == ["front"] * 6
    finally:
        robot.shutdown()


def test_webapp_workbench_endpoints():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        app = create_app(robot)
        tok = robot.cfg["web"]["token"]
        cli = app.test_client()
        hdr = {"X-Token": tok}

        # Toggle overlay & set target bullseye
        r = cli.post("/api/workbench", json={"overlay": False, "target_id": 6}, headers=hdr).get_json()
        assert r["ok"] is True
        assert r["workbench"]["overlay"] is False
        assert r["workbench"]["target_id"] == 6

        # Auto-lock against real workbench.jpg fed into robot.feed.frame
        wb_img = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
        robot.feed.frame = wb_img
        r2 = cli.post("/api/workbench", json={"lock": True, "overlay": True}, headers=hdr).get_json()
        assert r2["ok"] is True
        assert r2["workbench"]["locked"] is True
        assert r2["workbench"]["inliers"] >= 30

        # Invalid camera choice rejected
        r_bad = cli.post("/api/workbench", json={"camera": "rear"}, headers=hdr)
        assert r_bad.status_code == 400
    finally:
        robot.shutdown()


def test_printed_digit_reader_onnx_cnn():
    onnx_path = ROOT / "output" / "models" / "printed_digits.onnx"
    if not onnx_path.exists():
        pytest.skip("output/models/printed_digits.onnx not built locally")
    wb_map = json.loads((ROOT / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    reader = PrintedDigitReader(onnx_path, valid_ids=wb_map["valid_ids"])
    assert reader.ready

    for expected in (6, 9, 26, 407):
        num, conf = reader.read_label(_render_label_bgr(str(expected)))
        assert num == expected, f"Expected {expected}, got {(num, conf)}"
        assert conf >= 0.55

    bottle_img = cv2.imread(str(ROOT / "data" / "assets" / "bottle_source.jpg"))
    assert bottle_img is not None
    assert reader.read_vial(bottle_img, valid_ids=False)[0] == 12
    assert reader.read_vial(bottle_img)[0] is None  # 12 is excluded by the 123-node whitelist


def _box_iou(a: list[int], b: list[int]) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    ua = max(1, (a[2] - a[0]) * (a[3] - a[1])) + max(1, (b[2] - b[0]) * (b[3] - b[1])) - inter
    return inter / float(ua)


def test_onnx_vial_detector_on_real_test_images():
    vial_onnx = ROOT / "output" / "models" / "vial_detector.onnx"
    coco_test = ROOT / "data" / "dataset" / "RobotArm.v1i.coco-segmentation" / "test"
    ann_file = coco_test / "_annotations.coco.json"
    if not vial_onnx.exists() or not ann_file.exists():
        pytest.skip("vial_detector.onnx or Roboflow COCO test set not present locally")

    coco = json.loads(ann_file.read_text(encoding="utf-8"))
    cats = {c["id"]: map_category(c["name"]) for c in coco.get("categories", [])}
    imgs = {im["id"]: im for im in coco.get("images", [])}
    gt_oods_by_img: dict[int, list[list[int]]] = {iid: [] for iid in imgs}
    for ann in coco.get("annotations", []):
        if cats.get(ann["category_id"]) == 1:
            x, y, bw, bh = ann["bbox"]
            gt_oods_by_img[ann["image_id"]].append([
                int(round(x)), int(round(y)), int(round(x + bw)), int(round(y + bh)),
            ])

    imgsz = int(load_config()["vision"].get("yolo_imgsz", 640))
    backend = OnnxBoxBackend(vial_onnx, imgsz=imgsz, conf=0.35)
    assert set(backend.names) == {"DOD", "Vial"}
    saw_ood = False
    for iid in sorted(imgs):
        img_path = coco_test / imgs[iid]["file_name"]
        im = cv2.imread(str(img_path))
        preds = backend.predict(im)
        vial_items = [d for d in preds if d["kind"] == "vial"]
        vial_preds = [d["box"] for d in vial_items]
        ood_preds = [d["box"] for d in preds if d["kind"] == "ood"]
        assert len(vial_preds) >= 1, f"No vials detected on {img_path.name}"

        gt_oods = gt_oods_by_img[iid]
        if gt_oods:
            saw_ood = True
            assert len(ood_preds) >= 1, f"OOD not detected on {img_path.name}"
            for go in gt_oods:
                for pv in vial_preds:
                    assert _box_iou(go, pv) <= 0.5, f"OOD misclassified as vial on {img_path.name}"
    assert saw_ood


def test_webapp_static_assets_and_csp():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        app = create_app(robot)
        cli = app.test_client()

        r_idx = cli.get("/")
        assert r_idx.status_code == 200
        assert "/assets/app.css" in r_idx.text
        assert "/assets/app.js" in r_idx.text
        assert "/assets/logo.svg" in r_idx.text
        assert 'href="/classic"' in r_idx.text
        csp_idx = r_idx.headers.get("Content-Security-Policy", "")
        assert "script-src 'self'" in csp_idx and "'unsafe-inline'" not in csp_idx.split("script-src")[1]

        r_cls = cli.get("/classic")
        assert r_cls.status_code == 200
        assert 'href="/"' in r_cls.text
        assert "/assets/logo.svg" in r_cls.text
        assert "script-src 'self' 'unsafe-inline'" in r_cls.headers.get("Content-Security-Policy", "")

        r_logo = cli.get("/assets/logo.svg")
        assert r_logo.status_code == 200
        assert "svg" in r_logo.content_type and b"<svg" in r_logo.data

        r_css = cli.get("/assets/app.css")
        assert r_css.status_code == 200 and len(r_css.data) > 1000
        assert "no-store" not in r_css.headers.get("Cache-Control", "")

        r_js = cli.get("/assets/app.js")
        assert r_js.status_code == 200 and len(r_js.data) > 1000
        for mod in ("state.js", "api.js", "camera.js", "map.js", "controls.js", "layout.js"):
            r_mod = cli.get(f"/assets/js/{mod}")
            assert r_mod.status_code == 200 and "javascript" in r_mod.content_type
    finally:
        robot.shutdown()


def test_webapp_sse_snapshot_and_workbench_map():
    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        app = create_app(robot)
        hdr = {"X-Token": robot.cfg["web"]["token"]}
        cli = app.test_client()

        assert cli.get("/api/workbench/map").status_code == 401
        r_map = cli.get("/api/workbench/map", headers=hdr).get_json()
        assert r_map["ok"] is True
        assert len(r_map["nodes"]) == 123
        assert r_map["cylinder"] and "radius_cm" in r_map["cylinder"]
        assert r_map["grid_pitch_cm"] == 10.0

        r_sse = cli.get("/api/events?once=1", headers=hdr)
        assert r_sse.status_code == 200
        assert "text/event-stream" in r_sse.content_type
        assert "event: state" in r_sse.text

        # Feed one workbench frame to verify /api/snapshot.jpg
        wb_img = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
        ok_enc, buf = cv2.imencode(".jpg", wb_img)
        assert ok_enc
        robot.feed._jpeg = buf.tobytes()
        r_snap = cli.get("/api/snapshot.jpg?download=1", headers=hdr)
        assert r_snap.status_code == 200
        assert r_snap.content_type == "image/jpeg"
        assert "attachment" in r_snap.headers.get("Content-Disposition", "")

        st = cli.get("/api/state", headers=hdr).get_json()
        assert "ood_count" in st["vision"]
    finally:
        robot.shutdown()


def test_settings_reads_robot_token_env(monkeypatch, tmp_path):
    from main.core.settings import _load_dotenv

    env_file = tmp_path / ".env"
    env_file.write_text('ROBOT_TOKEN="env_tok_123"\nROBOT_PORT=9191\n', encoding="utf-8")
    monkeypatch.delenv("ROBOT_TOKEN", raising=False)
    monkeypatch.delenv("ROBOT_PORT", raising=False)
    _load_dotenv(env_file)

    cfg = load_config()
    assert cfg["web"]["token"] == "env_tok_123"
    assert cfg["web"]["port"] == 9191


def test_arduino_link_protocol_trim_and_boot_resync():
    import queue
    import threading
    from main.hardware.serial_link import ArduinoLink

    class MockSerial:
        def __init__(self):
            self.rx = queue.Queue()
            self.tx = []
            self._open = True

        def write(self, data):
            line = data.decode("utf-8").strip()
            self.tx.append(line)
            if line == "PING":
                self.rx.put(b'{"ack":"PING","ok":true}\n')
            elif line == "STATUS?":
                self.rx.put(b'{"type":"status","fw":"robot 2.0","dist_cm":24.0,"batt_adc":620,"estop":false,"moving":false}\n')
            elif line.startswith("MAP "):
                self.rx.put(b'{"ack":"MAP","ok":true}\n')
            elif line.startswith("TRIM "):
                self.rx.put(b'{"ack":"TRIM","ok":true}\n')
            elif line.startswith("LIM "):
                self.rx.put(b'{"ack":"LIM","ok":true}\n')
            elif line.startswith("DRV "):
                self.rx.put(b'{"ack":"DRV","ok":true}\n')
                self.rx.put(b'{"event":"MOVE_DONE","reason":"time"}\n')
            elif line == "STOP":
                self.rx.put(b'{"ack":"STOP","ok":true}\n')

        def readline(self):
            if not self._open:
                return b""
            try:
                return self.rx.get(timeout=0.05)
            except queue.Empty:
                return b""

        def close(self):
            self._open = False

    ser = MockSerial()
    link = ArduinoLink("mock", ser=ser, poll_s=0.05)
    try:
        assert link.set_motor_map(["L-", "L-", "R-", "R-"]) is True
        assert link.set_motor_trim([0.85, 0.85, 1.0, 1.0]) is True
        link.set_limit(12.0)
        assert link.drive(140, 140, 200) == "time"

        # Wait briefly for a status packet and verify thread-safe status() + fw capture
        for _ in range(20):
            if link.fw == "robot 2.0":
                break
            threading.Event().wait(0.02)
        st = link.status()
        assert st.get("fw") == "robot 2.0"

        # Simulated Arduino reboot emits BOOT -> ArduinoLink re-syncs MAP, TRIM, LIM automatically
        tx_before = len(ser.tx)
        ser.rx.put(b'{"event":"BOOT","fw":"robot 2.0"}\n')
        for _ in range(40):
            if any(c.startswith("LIM ") for c in ser.tx[tx_before:]):
                break
            threading.Event().wait(0.02)
        replayed = ser.tx[tx_before:]
        assert any(c == "MAP L- L- R- R-" for c in replayed)
        assert any(c == "TRIM 0.85 0.85 1.00 1.00" for c in replayed)
        assert any(c == "LIM 12.0" for c in replayed)
    finally:
        link.close()


def test_config_motor_trim_and_battery_toggle():
    cfg = load_config(overrides={"motors": {"trim": [0.85, 0.85, 1.0, 1.0]}, "battery": {"enabled": False}})
    assert cfg["motors"]["trim"] == [0.85, 0.85, 1.0, 1.0]
    with pytest.raises(ValueError, match="motors.trim"):
        load_config(overrides={"motors": {"trim": [2.0, 1.0, 1.0, 1.0]}})

    robot = Robot(cfg, simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        assert robot.ctrl._battery(600) == (None, None)
    finally:
        robot.shutdown()


def test_wokwi_simulation_files_valid():
    wdir = ROOT / "arduino" / "robot"
    diag = json.loads((wdir / "diagram.json").read_text(encoding="utf-8"))
    parts = {p["id"]: p for p in diag["parts"]}
    assert parts["uno"]["type"] == "wokwi-arduino-uno"
    assert parts["sonar"]["type"] == "wokwi-hc-sr04"
    assert parts["batt_pot"]["type"] == "wokwi-potentiometer"
    assert parts["sr1"]["type"] == "wokwi-74hc595"

    pairs = set()
    for src, dst, *_ in diag["connections"]:
        s_id, d_id = src.split(":", 1)[0], dst.split(":", 1)[0]
        assert s_id in parts and d_id in parts, f"Unknown endpoint in {src} -> {dst}"
        pairs.add((src, dst))
        pairs.add((dst, src))

    # Critical robot.ino + AFMotor.h wiring invariants
    for expected in (
        ("sonar:TRIG", "uno:A0"),
        ("sonar:ECHO", "uno:A1"),
        ("batt_pot:SIG", "uno:A2"),
        ("uno:12", "sr1:STCP"),
        ("uno:4", "sr1:SHCP"),
        ("uno:7", "sr1:OE"),
        ("uno:8", "sr1:DS"),
        ("uno:11", "m1_pwm:A"),
        ("uno:3", "m2_pwm:A"),
        ("uno:5", "m3_pwm:A"),
        ("uno:6", "m4_pwm:A"),
    ):
        assert expected in pairs, f"Missing expected Wokwi connection {expected}"

    assert "Adafruit Motor Shield library" in (wdir / "libraries.txt").read_text(encoding="utf-8")
    toml_txt = (wdir / "wokwi.toml").read_text(encoding="utf-8")
    assert "rfc2217ServerPort = 4000" in toml_txt
    assert (wdir / "wokwi_test.yaml").exists()


def test_hardware_vial_detector_connects_vial_and_digit_reader():
    from main.autonomy.planner import rule_plan
    from main.vision import VisionSystem

    vial_onnx = ROOT / "output" / "models" / "vial_detector.onnx"
    printed_onnx = ROOT / "output" / "models" / "printed_digits.onnx"
    test_imgs = sorted((ROOT / "data" / "dataset" / "RobotArm.v1i.yolo26" / "test" / "images").glob("*"))
    if not vial_onnx.exists() or not printed_onnx.exists() or not test_imgs:
        pytest.skip("vial_detector.onnx, printed_digits.onnx, or Roboflow test images not present locally")

    cfg = load_config()
    assert cfg["vision"]["detector"] == "vial"
    assert cfg["vision"]["valid_bottles"] is None
    vis = VisionSystem(cfg)
    assert vis.vial is not None
    assert vis.vial.backend.version == "v7_yolo11n_640_vial_dod_refined"
    assert vis.vial.backend.imgsz == 640
    assert vis.vial.backend.names == ["DOD", "Vial"]
    assert vis.vial.embedder is not None and vis.vial.embedder.ready is True
    assert vis.vial.reader is not None and vis.vial.reader.ready is True
    assert vis.hand is None
    assert vis.yolo is None
    assert vis._reader is None
    assert vis._classical is None

    # Metadata auto-sync guards against stale imgsz values on older configs
    auto_backend = OnnxBoxBackend(vial_onnx, imgsz=416, conf=0.35)
    assert auto_backend.imgsz == 640
    assert auto_backend.predict(cv2.imread(str(test_imgs[0])))

    obs = vis.inspect(cv2.imread(str(test_imgs[0])))
    assert obs["detector"] == "vial"
    assert obs["markers"] == []
    assert len(obs["bottles"]) >= 1
    assert vis.vial.reads >= 1
    assert vis.vial.reader.read_label(_render_label_bgr("26"))[0] == 26
    assert vis.vial.reader.read_label(_render_label_bgr("407"))[0] == 407

    steps, _ = rule_plan("pick bottle 407")
    assert steps == [{"action": "pick_object", "args": {"number": 407}}]


def test_vial_embedder_accepts_vials_and_rejects_ood():
    from main.vision.vial_embedder import VialEmbedVerifier

    emb_onnx = ROOT / "output" / "models" / "vial_embedder.onnx"
    emb_bank = ROOT / "output" / "models" / "vial_embeddings.npz"
    ds_test = ROOT / "data" / "dataset_vial_dod" / "test"
    if not emb_onnx.exists() or not emb_bank.exists() or not ds_test.is_dir():
        pytest.skip("vial_embedder.onnx, vial_embeddings.npz, or dataset_vial_dod/test missing locally")

    verifier = VialEmbedVerifier(emb_onnx, emb_bank)
    assert verifier.ready is True

    vial_crops, dod_crops = [], []
    test_imgs = sorted((ds_test / "images").glob("*"))
    for img_p in test_imgs:
        im = cv2.imread(str(img_p))
        H, W = im.shape[:2]
        for line in (ds_test / "labels" / f"{img_p.stem}.txt").read_text(encoding="utf-8").splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            cid = int(parts[0])
            xs = [float(x) * W for x in parts[1::2]]
            ys = [float(y) * H for y in parts[2::2]]
            crop = im[max(0, int(min(ys))):min(H, int(max(ys))), max(0, int(min(xs))):min(W, int(max(xs)))]
            (dod_crops if cid == 0 else vial_crops).append((crop, [max(0, int(min(xs))), max(0, int(min(ys))), min(W, int(max(xs))), min(H, int(max(ys)))], im))

    assert len(vial_crops) >= 1 and len(dod_crops) >= 1
    assert all(verifier.verify(c)["is_vial"] for c, _, _ in vial_crops)
    assert all(not verifier.verify(c)["is_vial"] for c, _, _ in dod_crops)

    # TrackedVialDetector demotes a Stage 1 false-positive OOD box into oods via embedder
    _, dod_box, scene = dod_crops[0]
    det = TrackedVialDetector(
        lambda _f: [{"kind": "vial", "box": dod_box, "score": 0.91}],
        None,
        {"number_vote_min": 3, "number_vote_window": 7, "bottle_height_cm": 6.0},
        f_px=554.0,
        embedder=verifier,
    )
    bottles, markers, oods = det.observe(scene)
    assert markers == []
    assert bottles == []
    assert len(oods) == 1 and oods[0].get("ood_source") == "embedder"


def test_seq_ocr_crnn_and_ensemble_reader():
    from main.vision.seq_ocr import CompositeDigitReader, SeqLabelOCR

    crnn_onnx = ROOT / "output" / "models" / "label_crnn.onnx"
    cnn_onnx = ROOT / "output" / "models" / "printed_digits.onnx"
    if not crnn_onnx.exists() or not cnn_onnx.exists():
        pytest.skip("label_crnn.onnx or printed_digits.onnx not built locally")

    wb_map = json.loads((ROOT / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    vids = wb_map["valid_ids"]
    crnn = SeqLabelOCR(crnn_onnx, valid_ids=vids)
    cnn = PrintedDigitReader(cnn_onnx, valid_ids=vids)
    assert crnn.ready and cnn.ready

    for expected in (6, 9, 26, 105, 208, 407, 714):
        lbl = _render_label_bgr(str(expected))
        n_crnn, c_crnn = crnn.read_label(lbl)
        assert n_crnn == expected and c_crnn >= 0.50
        for mode in ("crnn", "cnn", "ensemble"):
            comp = CompositeDigitReader(crnn, cnn, mode=mode)
            n_comp, c_comp = comp.read_label(lbl)
            assert n_comp == expected and c_comp >= 0.50

    bottle_img = cv2.imread(str(ROOT / "data" / "assets" / "bottle_source.jpg"))
    assert bottle_img is not None
    assert crnn.read_vial(bottle_img, valid_ids=False)[0] == 12
    assert crnn.read_vial(bottle_img)[0] is None  # 12 excluded by 123-node whitelist


def test_registry_slots_only_in_simulation():
    from main.core.memory import Memory
    from main.core.registry import ObjectRegistry

    obs = {
        "bottles": [{"id": 1, "stable_number": 1, "range_cm_est": 20.0, "bearing_deg": 0.0, "score": 0.9}],
        "markers": [{"id": 2, "stable_number": 2, "range_cm_est": 40.0, "bearing_deg": 5.0, "score": 0.9}],
    }
    mem_hw = Memory(":memory:")
    reg_hw = ObjectRegistry(mem_hw, include_slots=False, snap_to_workbench=False)
    assert reg_hw.workbench_edges == {}
    reg_hw.observe(obs, (0.0, 0.0, 0.0))
    reg_hw.set_status("slot", 3, "seen")
    assert [o for o in reg_hw.table() if o["kind"] == "slot"] == []
    assert len([o for o in reg_hw.table() if o["kind"] == "bottle"]) == 1

    # Live bottle near (0, 75) cm must NOT be warped around simulated platform_y=80 radiator
    reg_hw.observe(
        {"bottles": [{"id": 9, "stable_number": 6, "range_cm_est": 75.0, "bearing_deg": 0.0, "score": 0.9}], "markers": []},
        (0.0, 0.0, 0.0),
    )
    b6 = reg_hw.get("bottle", 6)
    assert b6["world_x"] == 0.0 and b6["world_y"] == 75.0
    reg_hw.set_status("bottle", 6, "delivered")
    assert reg_hw.get("bottle", 6)["world_y"] == 75.0
    reg_hw.set_status("bottle", 99, "delivered")
    assert reg_hw.get("bottle", 99).get("world_x") is None

    # Simulation: slots & delivered bottles snap to workbench_edges
    mem_sim = Memory(":memory:")
    reg_sim = ObjectRegistry(mem_sim, include_slots=True, snap_to_workbench=True)
    reg_sim.observe(obs, (0.0, 0.0, 0.0))
    assert reg_sim.get("slot", 2) is not None
    reg_sim.set_status("bottle", 6, "delivered")
    assert reg_sim.get("bottle", 6)["world_y"] == reg_sim.workbench_edges[6][1]

    # Frontend UI gating keeps PLAT_Y=80 synthetic floor overlay hidden on hardware
    map_js = (ROOT / "main" / "static" / "assets" / "js" / "map.js").read_text(encoding="utf-8")
    app_js = (ROOT / "main" / "static" / "assets" / "app.js").read_text(encoding="utf-8")
    assert "if (state.S.simulated && state.floorWbOn && wbMapData && wbMapData.nodes)" in map_js
    assert "state.S.simulated &&\n      state.floorWbOn &&\n      wbNodeById" in map_js
    assert '$$(\'[data-map-layer="floor"]\').forEach((el) => el.classList.toggle("hidden", !s.simulated));' in app_js
    assert 'wbFloorBtn.classList.toggle("hidden", !s.simulated);' in app_js

    robot = Robot(load_config(), simulate=True, sim_bottles=1, sim_speed=50.0)
    try:
        assert robot.registry.include_slots is True
        assert robot.registry.snap_to_workbench is True
        assert robot.cfg["vision"]["detector"] != "vial"
    finally:
        robot.shutdown()


def test_backup_ssdlite_detector_and_failover():
    import copy
    from main.vision import VisionSystem
    from tools.train.train_ssdlite import _eval_onnx_backend, load_yolo_split

    ssd_onnx = ROOT / "output" / "models" / "vial_detector_ssd.onnx"
    test_dir = ROOT / "data" / "dataset_vial_dod"
    if not ssd_onnx.exists() or not (test_dir / "test" / "images").exists():
        pytest.skip("vial_detector_ssd.onnx or dataset_vial_dod test images not present locally")

    backend = OnnxBoxBackend(ssd_onnx, imgsz=640, conf=0.35)
    assert backend.version == "backup_ssdlite320_mobilenetv3_vial_dod"
    assert backend.imgsz == 320
    assert backend.names == ["DOD", "Vial"]

    test_samples = load_yolo_split(test_dir, "test")
    assert len(test_samples) >= 2
    metrics, _ = _eval_onnx_backend(backend, test_samples)
    assert metrics["vial_recall"] == 1.0
    assert metrics["ood_recall"] == 1.0
    assert metrics["dod_to_vial_fp"] == 0

    cfg_default = load_config()
    vis_primary = VisionSystem(cfg_default)
    assert vis_primary.vial is not None
    assert vis_primary.vial_backend_role == "primary"
    assert vis_primary.vial_backup_ready is True

    # Failover when primary weights are absent
    cfg_failover = copy.deepcopy(cfg_default)
    cfg_failover["vision"]["vial_model"] = "output/models/nonexistent_primary.onnx"
    vis_failover = VisionSystem(cfg_failover)
    assert vis_failover.vial is not None
    assert vis_failover.vial_backend_role == "backup"
    assert vis_failover.vial.backend.version == "backup_ssdlite320_mobilenetv3_vial_dod"
    assert vis_failover.vial.backend.imgsz == 320
    obs = vis_failover.inspect(test_samples[0]["orig_bgr"])
    assert obs["detector"] == "vial"
    assert len(obs["bottles"]) >= 1

    # Explicit override selects backup even when primary exists
    cfg_override = copy.deepcopy(cfg_default)
    cfg_override["vision"]["vial_use_backup"] = True
    vis_override = VisionSystem(cfg_override)
    assert vis_override.vial is not None
    assert vis_override.vial_backend_role == "backup"
    assert vis_override.vial.backend.version == "backup_ssdlite320_mobilenetv3_vial_dod"
