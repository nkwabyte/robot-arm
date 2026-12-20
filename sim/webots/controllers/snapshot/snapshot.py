"""Supervisor: let the scene settle, save the 3D view to SNAPSHOT_OUT (default /tmp/webots_snapshot.png), quit.

SNAPSHOT_VIEW="ex,ey,ez,tx,ty,tz" (metres) moves the viewpoint to eye (ex,ey,ez) looking at (tx,ty,tz) first.
"""
import math
import os
from controller import Supervisor

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
view = os.environ.get("SNAPSHOT_VIEW")
if view:
    ex, ey, ez, tx, ty, tz = (float(v) for v in view.split(","))
    d = [tx - ex, ty - ey, tz - ez]
    yaw, pitch = math.atan2(d[1], d[0]), -math.atan2(d[2], math.hypot(d[0], d[1]))
    # rotation = Rz(yaw) * Ry(pitch) as axis-angle
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R = [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]]
    ang = math.acos(max(-1, min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
    s = 2 * math.sin(ang) or 1e-9
    axis = [(R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]
    vp = sup.getRoot().getField("children").getMFNode(2)
    i = 0
    while vp.getTypeName() != "Viewpoint":
        i += 1
        vp = sup.getRoot().getField("children").getMFNode(i)
    vp.getField("position").setSFVec3f([ex, ey, ez])
    vp.getField("orientation").setSFRotation(axis + [ang])
for _ in range(int(1000 / dt)):
    if sup.step(dt) == -1:
        break
out = os.environ.get("SNAPSHOT_OUT", "/tmp/webots_snapshot.png")
sup.exportImage(out, 95)
for _ in range(10):
    sup.step(dt)
sup.simulationQuit(0)
