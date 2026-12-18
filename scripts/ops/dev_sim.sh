#!/usr/bin/env bash
# Local simulated robot + Tailwind web dashboard launcher for development.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/ops/dev_sim.sh [options] [-- extra run.py flags]

Options:
  --port PORT         Web dashboard port (default: 8080)
  --token TOKEN       Dashboard access token (default: dev)
  --bottles N         Simulated bottle count (default: 4)
  --speed FACTOR      Simulation speed multiplier (default: 25)
  --autostart         Immediately start autonomous mission
  --console           Enable interactive stdin command prompt
  --watch-css         Run Tailwind CSS --watch alongside the server
  -h, --help          Show this help message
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
BOTTLES="4"
SPEED="25"
WATCH_CSS=0
EXTRA=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --port) PORT="$2"; shift 2 ;;
    --token) TOKEN="$2"; shift 2 ;;
    --bottles) BOTTLES="$2"; shift 2 ;;
    --speed) SPEED="$2"; shift 2 ;;
    --autostart) EXTRA+=(--autostart); shift ;;
    --console) EXTRA+=(--console); shift ;;
    --watch-css) WATCH_CSS=1; shift ;;
    --) shift; EXTRA+=("$@"); break ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

if [[ ! -f "$ROOT/main/static/assets/app.css" ]]; then
  echo "Compiled CSS missing; running scripts/dev/build_ui.sh..."
  "$ROOT/scripts/dev/build_ui.sh"
fi

WATCH_PID=""
cleanup() {
  if [[ -n "$WATCH_PID" ]] && kill -0 "$WATCH_PID" 2>/dev/null; then
    kill "$WATCH_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ "$WATCH_CSS" -eq 1 ]]; then
  "$ROOT/scripts/dev/build_ui.sh" --watch &
  WATCH_PID=$!
fi

if [[ -x "$ROOT/.venv/bin/python" ]]; then
  PY="$ROOT/.venv/bin/python"
else
  PY="$(command -v python3)"
fi

"$PY" "$ROOT/run.py" \
  --simulate \
  --port "$PORT" \
  --token "$TOKEN" \
  --bottles "$BOTTLES" \
  --speed "$SPEED" \
  "${EXTRA[@]}"
