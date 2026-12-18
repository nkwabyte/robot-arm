#!/usr/bin/env bash
# Install Node.js Tailwind CSS v4 dev dependencies and build the offline CSS bundle.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_ui.sh [--no-build] [--skip-os] [--dry-run]

Installs Tailwind CSS v4 (`package-lock.json`) via `npm ci` and compiles
`main/static/src/input.css` -> `main/static/assets/app.css` for offline serving.

Options:
  --no-build    Install npm packages only; skip running scripts/dev/build_ui.sh
  --skip-os     Ignored (kept for installer flag compatibility)
  --dry-run     Print actions without modifying the system
  -h, --help    Show this help message
EOF
}

DO_BUILD=1
DRY_RUN=0

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --no-build) DO_BUILD=0 ;;
    --skip-os) ;;
    --dry-run) DRY_RUN=1 ;;
    *) echo "Unknown option: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

run() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] $*"
  else
    "$@"
  fi
}

if ! command -v npm >/dev/null 2>&1; then
  echo "[ui] WARN: Node.js / npm not found." >&2
  if [[ -s "$ROOT/main/static/assets/app.css" ]]; then
    echo "[ui] Prebuilt main/static/assets/app.css already exists; skipping UI rebuild."
    exit 0
  fi
  echo "[ui] Error: Install Node.js (>= 18) to compile Tailwind CSS v4." >&2
  exit 1
fi

echo "[ui] Installing Tailwind CSS v4 dependencies (npm ci)..."
if [[ -f "$ROOT/package-lock.json" ]]; then
  run npm ci
else
  run npm install
fi

if [[ "$DO_BUILD" -eq 1 ]]; then
  echo "[ui] Building offline Tailwind stylesheet..."
  run "$ROOT/scripts/dev/build_ui.sh"
fi

echo "[ui] Done."
