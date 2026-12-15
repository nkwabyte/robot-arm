#!/usr/bin/env bash
# Free public HTTPS link to the robot's control page (Cloudflare quick tunnel, no account needed).
# 1) install cloudflared once:  https://developers.cloudflare.com/cloudflare-one/connections/connect-networks/downloads/
# 2) start the robot:           python run.py
# 3) in another terminal:       scripts/start_tunnel.sh      -> prints https://<random>.trycloudflare.com
# Open  https://<random>.trycloudflare.com/?t=<ACCESS CODE printed by run.py>
# The access code is the only protection: do not share the link with it, and stop the tunnel when done.
PORT="${1:-8080}"
command -v cloudflared >/dev/null || { echo "cloudflared is not installed (see the link above)"; exit 1; }
exec cloudflared tunnel --url "http://localhost:${PORT}"
