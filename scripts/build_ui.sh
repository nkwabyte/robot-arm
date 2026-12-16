#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
npx -y @tailwindcss/cli \
  -i main/static/src/input.css \
  -o main/static/assets/app.css \
  --minify
ls -lh main/static/assets/app.css
