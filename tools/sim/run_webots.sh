#!/usr/bin/env bash
# Open the workbench world in Webots (real time) with the FEF robot bridge running, then start the app against it:
#   tools/sim/run_webots.sh            -> Webots window
#   tools/sim/run_webots.sh --headless -> no window (camera rendering still on), for tests
# then, in another terminal:  python run.py --webots
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WEBOTS="${WEBOTS:-/Applications/Webots.app/Contents/MacOS/webots}"
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/build_webots_robot.py"
"$ROOT/.venv/bin/python" "$ROOT/tools/sim/build_webots_world.py"
cd "$ROOT/sim/webots/worlds"
if [[ "${1:-}" == "--headless" ]]; then
  exec "$WEBOTS" --batch --mode=realtime --minimize --stdout --stderr workbench.wbt
fi
exec "$WEBOTS" --mode=realtime --stdout --stderr workbench.wbt   # controller output also in this terminal
