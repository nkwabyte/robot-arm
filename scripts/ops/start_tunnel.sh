#!/usr/bin/env bash
# Expose the local FEF-AI4SD dashboard over HTTPS via Cloudflare quick tunnel.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: scripts/ops/start_tunnel.sh [PORT]

Creates a public Cloudflare quick tunnel (https://<random>.trycloudflare.com) to
the local FEF-AI4SD web dashboard. Defaults to $ROBOT_PORT or 8080.
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

PORT="${1:-${ROBOT_PORT:-8080}}"
command -v cloudflared >/dev/null || {
  echo "Error: cloudflared is not installed."
  echo "Install: https://developers.cloudflare.com/cloudflare-one/connections/connect-networks/downloads/"
  exit 1
}

if command -v curl >/dev/null && ! curl -fsS "http://127.0.0.1:${PORT}/healthz" >/dev/null 2>&1; then
  echo "Warning: local robot dashboard on http://127.0.0.1:${PORT}/healthz is not responding yet." >&2
  echo "         Start the robot first with scripts/ops/start_robot.sh or scripts/ops/dev_sim.sh." >&2
fi

exec cloudflared tunnel --url "http://127.0.0.1:${PORT}"
