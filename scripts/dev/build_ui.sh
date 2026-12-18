#!/usr/bin/env bash
# Compile the offline Tailwind CSS v4 bundle for main/static/assets/app.css.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/dev/build_ui.sh [--watch]

Compiles main/static/src/input.css -> main/static/assets/app.css using Tailwind CSS v4.
Defaults to a minified production bundle (zero Node needed on Raspberry Pi 5).
  --watch   Rebuild automatically when templates or JS change
EOF
}

WATCH=0
for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --watch) WATCH=1 ;;
    *) echo "Unknown argument: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

IN="main/static/src/input.css"
OUT="main/static/assets/app.css"
ARGS=(-i "$IN" -o "$OUT")
if [[ "$WATCH" -eq 1 ]]; then
  ARGS+=(--watch)
else
  ARGS+=(--minify)
fi

if [[ -x "$ROOT/node_modules/.bin/tailwindcss" ]]; then
  "$ROOT/node_modules/.bin/tailwindcss" "${ARGS[@]}"
else
  npx -y @tailwindcss/cli "${ARGS[@]}"
fi

if [[ "$WATCH" -eq 0 ]]; then
  ls -lh "$OUT"
fi
