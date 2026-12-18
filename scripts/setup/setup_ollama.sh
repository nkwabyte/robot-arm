#!/usr/bin/env bash
# Install Ollama and pull the configured local AI Planner model (default: qwen2.5:1.5b).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_ollama.sh [options]

Installs Ollama (if missing) and pulls the LLM configured in config.json -> llm.ollama_model
(default: qwen2.5:1.5b) for the advisory AI planner (`main/planner.py`, `main/local_llm.py`).

Options:
  --model NAME    Override model tag to pull (default: read from config.json)
  --skip-pull     Install Ollama only, without pulling a model
  --skip-os       Ignored (kept for installer flag compatibility)
  --dry-run       Print actions without modifying the system
  -h, --help      Show this help message
EOF
}

MODEL=""
SKIP_PULL=0
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --model)
      [[ $# -ge 2 ]] || { echo "Error: --model requires a value" >&2; exit 2; }
      MODEL="$2"; shift 2 ;;
    --skip-pull) SKIP_PULL=1; shift ;;
    --skip-os) shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -z "$MODEL" ]]; then
  MODEL="$(python3 -c "import json; c=json.load(open('$ROOT/config.json')); print(c.get('llm',{}).get('ollama_model','qwen2.5:1.5b'))" 2>/dev/null || echo qwen2.5:1.5b)"
fi

OS="$(uname -s)"

if ! command -v ollama >/dev/null 2>&1; then
  echo "[ollama] Installing Ollama..."
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] install ollama for $OS"
  elif [[ "$OS" == "Linux" ]]; then
    curl -fsSL https://ollama.com/install.sh | sh
  elif [[ "$OS" == "Darwin" ]]; then
    if command -v brew >/dev/null 2>&1; then
      brew install ollama
    else
      echo "[ollama] Error: Install Ollama on macOS from https://ollama.com/download or via Homebrew." >&2
      exit 1
    fi
  else
    echo "[ollama] Error: Unsupported OS '$OS'." >&2
    exit 1
  fi
else
  OLLAMA_VER="$(ollama --version 2>/dev/null | tail -n 1 || command -v ollama)"
  echo "[ollama] Found ${OLLAMA_VER}"
fi

if [[ "$SKIP_PULL" -eq 0 ]]; then
  echo "[ollama] Pulling model: $MODEL"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] ollama pull $MODEL"
  else
    # Ensure daemon is reachable before pulling
    if ! curl -fsS http://127.0.0.1:11434/api/tags >/dev/null 2>&1; then
      if command -v systemctl >/dev/null 2>&1 && systemctl list-unit-files ollama.service >/dev/null 2>&1; then
        sudo systemctl enable --now ollama || true
      else
        echo "[ollama] Starting temporary ollama serve in background..."
        ollama serve >/tmp/ollama-setup.log 2>&1 &
        OLLAMA_PID=$!
        trap 'kill "$OLLAMA_PID" 2>/dev/null || true' EXIT
      fi
      for _ in $(seq 1 15); do
        curl -fsS http://127.0.0.1:11434/api/tags >/dev/null 2>&1 && break
        sleep 1
      done
    fi
    ollama pull "$MODEL"
  fi
fi

echo "[ollama] Done. Enable in config.json ('llm.ollama_enabled': true) when desired."
