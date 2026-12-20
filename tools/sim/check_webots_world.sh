#!/usr/bin/env bash
# Rebuild the Webots robot + workbench world and run headless checks.
#   tools/sim/check_webots_world.sh            -> vial settle + raised-plate drop test (/tmp/world_check.txt)
#                                                 robot self-test (/tmp/robot_check.txt)
#                                                 bridge test: run.py's drivers against the live simulation
#   tools/sim/check_webots_world.sh snapshot   -> also save docs/cad/webots_workbench.png and docs/cad/webots_robot.png
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WEBOTS="${WEBOTS:-/Applications/Webots.app/Contents/MacOS/webots}"
W="$ROOT/sim/webots/worlds"
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/build_webots_robot.py"
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/build_webots_world.py"
run_with() {  # $1 = controller name (extra supervisor Robot), $2 = mode
  sed '$a\
Robot { name "'"$1"'" supervisor TRUE controller "'"$1"'" }' "$W/workbench.wbt" > "$W/_workbench_$1.wbt"
  # hide the robot's camera overlays in the 3D view (Webots reads this per-world file at load)
  printf 'Webots Project File version R2027a\nrenderingDevicePerspectives: FEF robot:cam front;0;1;0;0\nrenderingDevicePerspectives: FEF robot:cam wrist;0;1;0;0\n' > "$W/._workbench_$1.wbproj"
  (cd "$W" && "$WEBOTS" --batch --mode="$2" --minimize --stdout --stderr "_workbench_$1.wbt" > "/tmp/webots_$1.log" 2>&1) || true
  rm -f "$W/_workbench_$1.wbt" "$W/._workbench_$1.wbproj"
}
run_as_robot() {  # $1 = controller name, run by the FEF robot itself (as a supervisor)
  python3 - "$W/workbench.wbt" "$W/_workbench_$1.wbt" "$1" <<'PY'
import sys
s = open(sys.argv[1]).read()
s = s.replace('  controller "fef_robot"', f'  controller "{sys.argv[3]}"', 1)
open(sys.argv[2], "w").write(s)
PY
  (cd "$W" && "$WEBOTS" --batch --mode=fast --minimize --stdout --stderr "_workbench_$1.wbt" > "/tmp/webots_$1.log" 2>&1) || true
  rm -f "$W/_workbench_$1.wbt" "$W/._workbench_$1.wbproj"
}
WORLD_CHECK_OUT=/tmp/world_check.txt run_with world_check fast
cat /tmp/world_check.txt
ROBOT_CHECK_OUT=/tmp/robot_check.txt run_as_robot robot_check
cat /tmp/robot_check.txt
# bridge test: the app's own drivers against the simulation running in real time (fef_robot controller)
"$ROOT/tools/sim/run_webots.sh" --headless > /tmp/webots_bridge.log 2>&1 &
WB_PID=$!
for _ in $(seq 60); do grep -q "fef_robot\] ready" /tmp/webots_bridge.log 2>/dev/null && break; sleep 1; done
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/webots_bridge_test.py" | grep -v "arm pose" || true
pkill -P "$WB_PID" 2>/dev/null || true; kill "$WB_PID" 2>/dev/null || true; wait "$WB_PID" 2>/dev/null || true
# arm test: pick a desk vial, carry it, place it on the plate (fresh simulation)
"$ROOT/tools/sim/run_webots.sh" --headless > /tmp/webots_arm.log 2>&1 &
WB_PID=$!
for _ in $(seq 60); do grep -q "fef_robot\] ready" /tmp/webots_arm.log 2>/dev/null && break; sleep 1; done
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/webots_arm_test.py" | grep -v "^   " || true
pkill -P "$WB_PID" 2>/dev/null || true; kill "$WB_PID" 2>/dev/null || true; wait "$WB_PID" 2>/dev/null || true
# vial safety guards: the whole app against a fresh simulation (keep-out and wrist-camera grasp check)
"$ROOT/tools/sim/run_webots.sh" --headless > /tmp/webots_guard.log 2>&1 &
WB_PID=$!
for _ in $(seq 60); do grep -q "fef_robot\] ready" /tmp/webots_guard.log 2>/dev/null && break; sleep 1; done
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/webots_guard_test.py" 2>&1 | grep -E "^(OK|FAIL)|webots_guard_test" | cut -c1-160 || true
pkill -P "$WB_PID" 2>/dev/null || true; kill "$WB_PID" 2>/dev/null || true; wait "$WB_PID" 2>/dev/null || true
if [[ "${1:-}" == "snapshot" ]]; then
  SNAPSHOT_OUT="$ROOT/docs/cad/webots_workbench.png" run_with snapshot realtime
  SNAPSHOT_OUT="$ROOT/docs/cad/webots_robot.png" SNAPSHOT_VIEW="0.5,0.02,1.17,0.0,0.5,0.86" run_with snapshot realtime
  echo "snapshots: docs/cad/webots_workbench.png, docs/cad/webots_robot.png"
fi
