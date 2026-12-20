"""Fusion script: export every visible body of the "robot" design for the Webots generator.

Run it inside Fusion (Scripts and Add-Ins, or the Fusion MCP "script" tool) with the robot design active, then run
    .venv/bin/python tools/sim/import_fusion_robot.py
on this machine to bring the meshes and the body list into the repo.

Writes to /tmp/robot_stl/:
  bNN_<component>_<body>.stl   binary STL in the body's own component frame (that is what Fusion's STL export uses)
  index.json                   per file: component, occurrence, body, visibility, appearance, volume and `matrix`,
                               the 4x4 (row-major, mm) from the component frame to the model frame
                               (x forward, y left, z up, origin = chassis centre on the ground)

The design's root is Y-up while the parts are modelled Z-up, so the model frame is taken from a reference part
(the front bumper): model = inverse(bumper occurrence transform) * occurrence transform * component point.
"""
import json
import os
import re

import adsk.core
import adsk.fusion

OUTDIR = "/tmp/robot_stl"
REFERENCE = "Front bumper (printable)"


def _mm(m):
    a = list(m.asArray())
    for i in (3, 7, 11):
        a[i] *= 10.0                     # cm -> mm
    return a


def run(_context: str):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    assert app.activeDocument.name == "robot", app.activeDocument.name
    root = des.rootComponent
    em = des.exportManager
    os.makedirs(OUTDIR, exist_ok=True)
    for fn in os.listdir(OUTDIR):
        os.remove(os.path.join(OUTDIR, fn))

    ref = [o for o in root.occurrences if o.component.name == REFERENCE][0].transform2.copy()
    ref.invert()
    index, k = [], 0
    for o in root.occurrences:
        if not o.isLightBulbOn:
            continue
        m = o.transform2.copy()
        m.transformBy(ref)               # component -> root, then root -> model
        for b in o.bRepBodies:
            if not b.isVisible:
                continue
            k += 1
            name = re.sub(r"[^A-Za-z0-9]+", "_", o.component.name[:20] + "_" + b.name[:24]).strip("_")
            fn = "b%02d_%s.stl" % (k, name)
            opt = em.createSTLExportOptions(b, os.path.join(OUTDIR, fn))
            opt.isBinaryFormat = True
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
            em.execute(opt)
            index.append({
                "file": fn, "comp": o.component.name, "occ": o.name, "body": b.name, "visible": True,
                "appearance": b.appearance.name if b.appearance else None,
                "volume_cm3": round(b.volume, 3), "matrix": [round(v, 6) for v in _mm(m)],
            })
    with open(os.path.join(OUTDIR, "index.json"), "w") as fh:
        json.dump(index, fh, indent=1)
    print("exported", len(index), "bodies to", OUTDIR)
