#!/usr/bin/env bash
# One-command Webots simulation: opens the workbench world in Webots, waits for the robot bridge,
# then starts the normal app (run.py --webots) with its web dashboard. Closing Webots or pressing
# Ctrl-C stops both.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/ops/webots_sim.sh [options] [-- extra run.py flags]

Starts Webots with the workbench + robot, then the app against it.
Dashboard: http://localhost:PORT/?t=TOKEN

Options:
  --headless          Run Webots without a window (cameras still render)
  --pose NAME         Arm pose at simulation start: a config pose name
                      (home, carry, pick_ready, ...) or "b,s,e,g" in degrees (default: home)
  --webots-only       Only start Webots; run the app yourself (python run.py --webots)
  --port PORT         Web dashboard port (default: ROBOT_PORT from .env, else 8080)
  --token TOKEN       Dashboard access token (default: ROBOT_TOKEN from .env, else dev)
  --autostart         Switch to AUTO and start the mission immediately
  --console           Also accept typed commands in this terminal ("turn left", "pick bottle 2")
  -h, --help          Show this help message

Environment:
  WEBOTS              Path to the webots binary (default: /Applications/Webots.app/Contents/MacOS/webots)
  FEF_ARDUINO_PORT    Bridge port for the virtual UNO (default: 5760)

Examples:
  scripts/ops/webots_sim.sh
  scripts/ops/webots_sim.sh --console --pose carry
  scripts/ops/webots_sim.sh --headless -- --duration 60
EOF
}

if [[ -f "$ROOT/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$ROOT/.env"
  set +a
fi

PORT="${ROBOT_PORT:-8080}"
TOKEN="${ROBOT_TOKEN:-dev}"
HEADLESS=0
WEBOTS_ONLY=0
CONSOLE=0
EXTRA=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --headless) HEADLESS=1; shift ;;
    --pose) export FEF_ARM_POSE="$2"; shift 2 ;;
    --webots-only) WEBOTS_ONLY=1; shift ;;
    --port) PORT="$2"; shift 2 ;;
    --token) TOKEN="$2"; shift 2 ;;
    --autostart) EXTRA+=(--autostart); shift ;;
    --console) CONSOLE=1; EXTRA+=(--console); shift ;;
    --) shift; EXTRA+=("$@"); break ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

WEBOTS="${WEBOTS:-/Applications/Webots.app/Contents/MacOS/webots}"
if [[ ! -x "$WEBOTS" ]]; then
  echo "Error: Webots not found at $WEBOTS (install Webots R2027a or set WEBOTS=/path/to/webots)" >&2
  exit 1
fi
if [[ -x "$ROOT/.venv/bin/python" ]]; then
  PY="$ROOT/.venv/bin/python"
else
  echo "Error: .venv is missing; run scripts/setup/install.sh first (the Webots controllers use .venv too)" >&2
  exit 1
fi

BRIDGE_PORT="${FEF_ARDUINO_PORT:-5760}"
port_open() {
  "$PY" -c "import socket,sys; s=socket.socket(); s.settimeout(0.5); sys.exit(0 if s.connect_ex(('127.0.0.1', int(sys.argv[1]))) == 0 else 1)" "$1"
}
if port_open "$BRIDGE_PORT"; then   # only before Webots starts: is another simulation already running?
  echo "Error: something is already listening on port $BRIDGE_PORT - another Webots simulation is probably running." >&2
  echo "       Close it first (only one fef_robot bridge can run at a time)." >&2
  exit 1
fi

WB_LOG="/tmp/fef_webots.log"
WB_PID=""
APP_PID=""
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$APP_PID" ]] && kill -0 "$APP_PID" 2>/dev/null; then
    kill -INT "$APP_PID" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$APP_PID" 2>/dev/null || break; sleep 0.5; done
    kill -TERM "$APP_PID" 2>/dev/null || true
  fi
  if [[ -n "$WB_PID" ]] && kill -0 "$WB_PID" 2>/dev/null; then
    echo "[webots_sim] stopping Webots"
    kill -TERM "$WB_PID" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$WB_PID" 2>/dev/null || break; sleep 0.5; done
    kill -KILL "$WB_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

MODE="window"; [[ "$HEADLESS" -eq 1 ]] && MODE="headless"
echo "[webots_sim] rebuilding the robot and world, starting Webots ($MODE)..."
echo "[webots_sim] Webots log: $WB_LOG"
if [[ "$HEADLESS" -eq 1 ]]; then
  "$ROOT/tools/sim/run_webots.sh" --headless > "$WB_LOG" 2>&1 &
else
  "$ROOT/tools/sim/run_webots.sh" > "$WB_LOG" 2>&1 &
fi
WB_PID=$!

# wait for the robot controller's "ready" line (connecting to the port to test it would look like a client to the bridge)
for i in $(seq 120); do
  grep -q "\[fef_robot\] ready" "$WB_LOG" 2>/dev/null && break
  if ! kill -0 "$WB_PID" 2>/dev/null; then
    echo "Error: Webots exited during start-up; last lines of $WB_LOG:" >&2
    tail -20 "$WB_LOG" >&2
    exit 1
  fi
  [[ "$i" -eq 120 ]] && { echo "Error: the robot bridge did not come up on port $BRIDGE_PORT within 120 s (see $WB_LOG)" >&2; exit 1; }
  sleep 1
done
echo "[webots_sim] robot bridge ready on port $BRIDGE_PORT"

if [[ "$WEBOTS_ONLY" -eq 1 ]]; then
  echo "[webots_sim] Webots is running. Start the app in another terminal:  .venv/bin/python run.py --webots"
  echo "[webots_sim] Close Webots or press Ctrl-C here to stop."
  while kill -0 "$WB_PID" 2>/dev/null; do sleep 1; done
  exit 0
fi

echo "[webots_sim] starting the app: dashboard at http://localhost:$PORT/?t=$TOKEN"
# The app runs in the background so this script can watch Webots; with --console it still reads this terminal.
if [[ "$CONSOLE" -eq 1 && -t 0 ]]; then
  "$PY" "$ROOT/run.py" --webots --port "$PORT" --token "$TOKEN" "${EXTRA[@]}" < /dev/tty &
else
  "$PY" "$ROOT/run.py" --webots --port "$PORT" --token "$TOKEN" "${EXTRA[@]}" &
fi
APP_PID=$!

status=0
while kill -0 "$APP_PID" 2>/dev/null; do
  if ! kill -0 "$WB_PID" 2>/dev/null; then
    echo "[webots_sim] Webots was closed; stopping the app"
    kill -INT "$APP_PID" 2>/dev/null || true
    break
  fi
  sleep 1
done
wait "$APP_PID" 2>/dev/null || status=$?
exit "$status"
