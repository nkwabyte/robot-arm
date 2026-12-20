#!/usr/bin/env bash
# Headless Webots self-checks: rebuild the robot + world, then run the world, robot, bridge, arm and
# vial-safety tests (tools/sim/check_webots_world.sh). Takes a few minutes.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/dev/webots_check.sh [--snapshot]

Runs every Webots check headless and prints a PASS/FAIL summary:
  world_check        vials settle on the desk; drop test onto the raised plate
  robot_check        robot self-test (drive straight, turn in place)
  webots_bridge_test run.py's drivers against the live simulation (drive, turns, cameras, edge stop)
  webots_arm_test    pick a vial, carry it, place it on the plate
  webots_guard_test  vial keep-out and wrist-camera grasp checks

Options:
  --snapshot   Also refresh docs/cad/webots_workbench.png and docs/cad/webots_robot.png
  -h, --help   Show this help message

Full output: /tmp/fef_webots_check.log. Close any running Webots simulation first.
EOF
}

ARGS=()
case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --snapshot) ARGS=(snapshot) ;;
  "") ;;
  *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
esac

WEBOTS="${WEBOTS:-/Applications/Webots.app/Contents/MacOS/webots}"
if [[ ! -x "$WEBOTS" ]]; then
  echo "Error: Webots not found at $WEBOTS (install Webots R2027a or set WEBOTS=/path/to/webots)" >&2
  exit 1
fi

LOG=/tmp/fef_webots_check.log
echo "[webots_check] running the Webots checks (a few minutes), log: $LOG"
"$ROOT/tools/sim/check_webots_world.sh" "${ARGS[@]}" > "$LOG" 2>&1 || true

grep -E "^(OK|FAIL)  |ALL OK|FAIL|snapshots:" "$LOG" || true
expected=6   # world_check x2, robot_check, bridge, arm, guard
passed=$(grep -c "ALL OK" "$LOG" || true)
if grep -qE "FAIL" "$LOG" || [[ "$passed" -lt "$expected" ]]; then
  echo "[webots_check] FAILED ($passed of $expected checks reported ALL OK); see $LOG" >&2
  exit 1
fi
echo "[webots_check] PASS: all $expected checks OK"
