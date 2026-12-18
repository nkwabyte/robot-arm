#!/usr/bin/env bash
# Install cloudflared binary for HTTPS remote dashboard access (scripts/ops/start_tunnel.sh).
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_tunnel.sh [--skip-os] [--dry-run]

Installs `cloudflared` on Raspberry Pi 5 (ARM64), Linux x86_64, or macOS so
`scripts/ops/start_tunnel.sh` can expose the FEF-AI 4SD dashboard over HTTPS.
EOF
}

DRY_RUN=0
for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --skip-os) ;;
    --dry-run) DRY_RUN=1 ;;
    *) echo "Unknown option: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

if command -v cloudflared >/dev/null 2>&1; then
  echo "[tunnel] Found $(cloudflared --version 2>/dev/null | head -n 1)"
  exit 0
fi

OS="$(uname -s)"
ARCH="$(uname -m)"

if [[ "$OS" == "Darwin" ]]; then
  echo "[tunnel] Installing cloudflared via Homebrew..."
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] brew install cloudflared"
  elif command -v brew >/dev/null 2>&1; then
    brew install cloudflared
  else
    echo "[tunnel] Error: Homebrew required on macOS (or download from Cloudflare releases)." >&2
    exit 1
  fi
elif [[ "$OS" == "Linux" ]]; then
  case "$ARCH" in
    aarch64|arm64) BIN_ASSET="cloudflared-linux-arm64" ;;
    x86_64|amd64)  BIN_ASSET="cloudflared-linux-amd64" ;;
    armv7l|armhf)  BIN_ASSET="cloudflared-linux-arm" ;;
    *) echo "[tunnel] Error: Unsupported architecture '$ARCH'." >&2; exit 1 ;;
  esac
  URL="https://github.com/cloudflare/cloudflared/releases/latest/download/${BIN_ASSET}"
  DEST="/usr/local/bin/cloudflared"
  echo "[tunnel] Downloading ${BIN_ASSET} -> ${DEST}..."
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] curl -fL $URL -o /tmp/cloudflared && sudo install -m 0755 /tmp/cloudflared $DEST"
  else
    TMP_BIN="$(mktemp)"
    curl -fL "$URL" -o "$TMP_BIN"
    chmod 0755 "$TMP_BIN"
    if [[ -w /usr/local/bin ]]; then
      mv "$TMP_BIN" "$DEST"
    else
      sudo install -m 0755 "$TMP_BIN" "$DEST"
      rm -f "$TMP_BIN"
    fi
  fi
else
  echo "[tunnel] Error: Unsupported OS '$OS'." >&2
  exit 1
fi

echo "[tunnel] Done. Run ./scripts/ops/start_tunnel.sh to start an HTTPS quick tunnel."
