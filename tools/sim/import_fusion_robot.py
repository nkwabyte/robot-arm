#!/usr/bin/env python3
"""Bring a Fusion robot export (tools/sim/fusion_export_robot.py -> /tmp/robot_stl) into the repo.

- Moves every STL from its component frame into the model frame (x forward, y left, z up, mm; origin = chassis
  centre on the ground) with the exported matrix, and writes it to sim/webots/protos/meshes/.
- Rewrites data/sim/robot_meshes_index.json and the `bodies` list of data/sim/robot_geometry.json (bounding boxes
  from the moved meshes). The user parameters and the arm joints in robot_geometry.json are kept as they are.
- A body listed in KEEP_OLD_BOX (a Fusion position that is only a display position) keeps its earlier bounding box,
  so build_webots_robot.py still moves its mesh onto the arm. Empty since D38: the wrist camera cradle now sits
  under the long forearm in Fusion.

    .venv/bin/python tools/sim/import_fusion_robot.py [/tmp/robot_stl]
then  .venv/bin/python tools/sim/build_webots_robot.py
"""
import json
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/robot_stl")
MESHES = ROOT / "sim" / "webots" / "protos" / "meshes"
GEOM = ROOT / "data" / "sim" / "robot_geometry.json"
INDEX = ROOT / "data" / "sim" / "robot_meshes_index.json"
KEEP_OLD_BOX = ()                                # display-only Fusion positions (none since D38)


def transform_stl(src, dst, m):
    d = bytearray(src.read_bytes())
    n = struct.unpack_from("<I", d, 80)[0]
    lo, hi = [float("inf")] * 3, [float("-inf")] * 3
    R = [m[0:3], m[4:7], m[8:11]]
    t = (m[3], m[7], m[11])
    for i in range(n):
        o = 84 + i * 50
        nx = struct.unpack_from("<3f", d, o)
        struct.pack_into("<3f", d, o, *[sum(R[r][c] * nx[c] for c in range(3)) for r in range(3)])
        for k in range(3):
            p = struct.unpack_from("<3f", d, o + 12 + 12 * k)
            q = [sum(R[r][c] * p[c] for c in range(3)) + t[r] for r in range(3)]
            struct.pack_into("<3f", d, o + 12 + 12 * k, *q)
            for a in range(3):
                lo[a], hi[a] = min(lo[a], q[a]), max(hi[a], q[a])
    dst.write_bytes(bytes(d))
    return [round(v, 2) for v in lo], [round(v, 2) for v in hi]


def main():
    ix = json.loads((SRC / "index.json").read_text())
    geom = json.loads(GEOM.read_text())
    old = {(b["comp"].split(" (")[0], b["body"].split(" (")[0]): b for b in geom["bodies"]}
    for f in MESHES.glob("b*.stl"):
        f.unlink()
    bodies, index = [], []
    for e in ix:
        lo, hi = transform_stl(SRC / e["file"], MESHES / e["file"], e["matrix"])
        prev = old.get((e["comp"].split(" (")[0], e["body"].split(" (")[0]))
        if prev and any(e["comp"].startswith(k) for k in KEEP_OLD_BOX):
            lo, hi = prev["min"], prev["max"]
        bodies.append({"comp": e["comp"], "occ": e["occ"], "body": e["body"], "visible": True, "min": lo, "max": hi,
                       "appearance": e["appearance"], "volume_cm3": e["volume_cm3"]})
        index.append({"file": e["file"], "comp": e["comp"], "body": e["body"]})
    geom["bodies"] = bodies
    GEOM.write_text(json.dumps(geom, indent=1) + "\n")
    INDEX.write_text(json.dumps(index, indent=1) + "\n")
    print(f"imported {len(index)} bodies into {MESHES.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
