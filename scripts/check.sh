#!/usr/bin/env bash
# Fast repository health check: shell syntax, permissions, UI bundle, and pytest.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/check.sh

Runs repository verification checks:
  1. `bash -n scripts/*.sh` syntax validation
  2. Verifies executable bits on `scripts/*.sh`
  3. Verifies compiled Tailwind stylesheet `main/static/assets/app.css` is present
  4. Runs `.venv/bin/python -m pytest -q tests` (or `uv run --no-sync pytest -q tests`)
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

echo "[check] 1/4 Checking bash syntax in scripts/*.sh..."
for f in "$ROOT"/scripts/*.sh; do
  bash -n "$f"
done

echo "[check] 2/4 Checking executable permissions on scripts/*.sh..."
for f in "$ROOT"/scripts/*.sh; do
  if [[ ! -x "$f" ]]; then
    echo "Error: $f is not executable (run chmod +x $f)" >&2
    exit 1
  fi
done

echo "[check] 3/4 Checking offline Tailwind CSS bundle..."
if [[ ! -s "$ROOT/main/static/assets/app.css" ]]; then
  echo "Error: main/static/assets/app.css is missing or empty; run scripts/build_ui.sh" >&2
  exit 1
fi

echo "[check] 4/4 Running pytest suite..."
if [[ -x "$ROOT/.venv/bin/python" ]]; then
  "$ROOT/.venv/bin/python" -m pytest -q tests
else
  uv run --no-sync pytest -q tests
fi

echo "[check] All checks passed."
