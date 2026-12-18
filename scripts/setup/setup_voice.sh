#!/usr/bin/env bash
# Install Voice STT (faster-whisper / optional Vosk) and TTS (Piper + espeak-ng) for FEF-AI 4SD.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_voice.sh [options]

Installs offline speech-to-text and text-to-speech dependencies referenced by main/speech.py:
  1. OS audio packages (`espeak-ng`, `alsa-utils`, `libportaudio2`) on Linux/macOS
  2. Python `--extra voice` (`sounddevice`, `faster-whisper`) via `uv sync`
  3. Piper TTS binary (~/.local/bin/piper) + `en_US-lessac-medium` voice model in `output/models/piper/`
  4. Optional flags:
       --with-vosk        Also install `vosk` Python package + small English model
       --prefetch-whisper Pre-download configured Whisper model (`tiny.en`) into local cache
       --skip-piper       Skip downloading Piper binary & ONNX voice model (use espeak-ng only)
       --skip-py          Skip `uv sync` step (when called from scripts/setup/install.sh)
       --skip-os          Skip apt/brew package installation
       --dry-run          Print actions without modifying the system
       -h, --help         Show this help message
EOF
}

WITH_VOSK=0
PREFETCH_WHISPER=0
SKIP_PIPER=0
SKIP_PY=0
SKIP_OS=0
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --with-vosk) WITH_VOSK=1; shift ;;
    --prefetch-whisper) PREFETCH_WHISPER=1; shift ;;
    --skip-piper) SKIP_PIPER=1; shift ;;
    --skip-py) SKIP_PY=1; shift ;;
    --skip-os) SKIP_OS=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

run() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] $*"
  else
    "$@"
  fi
}

OS="$(uname -s)"
ARCH="$(uname -m)"

# 1. OS audio packages
if [[ "$SKIP_OS" -eq 0 ]]; then
  if [[ "$OS" == "Linux" ]] && command -v apt-get >/dev/null 2>&1; then
    echo "[voice] Installing Linux audio packages (espeak-ng, alsa-utils, libportaudio2)..."
    run sudo apt-get update
    run sudo apt-get install -y espeak-ng alsa-utils libportaudio2 curl tar unzip
  elif [[ "$OS" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
    echo "[voice] Installing macOS audio packages (portaudio, espeak-ng)..."
    run brew install portaudio espeak-ng
  fi
fi

# 2. Python voice extras (--inexact preserves already-synced extras like --extra pi)
if [[ "$SKIP_PY" -eq 0 ]]; then
  SYNC_ARGS=(sync --inexact --extra voice)
  [[ "$WITH_VOSK" -eq 1 ]] && SYNC_ARGS+=(--extra vosk)
  echo "[voice] Syncing Python voice dependencies: uv ${SYNC_ARGS[*]}"
  run uv "${SYNC_ARGS[@]}"
fi

# 3. Piper TTS binary + en_US-lessac-medium voice
export PATH="$HOME/.local/bin:$PATH"
if [[ "$SKIP_PIPER" -eq 0 ]]; then
  PIPER_VER="2023.11.14-2"
  PIPER_DIR="$HOME/.local/share/piper"
  PIPER_BIN="$HOME/.local/bin/piper"
  PIPER_MODEL_DIR="$ROOT/output/models/piper"
  PIPER_MODEL="$PIPER_MODEL_DIR/en_US-lessac-medium.onnx"
  PIPER_JSON="$PIPER_MODEL_DIR/en_US-lessac-medium.onnx.json"

  if ! command -v piper >/dev/null 2>&1 && [[ ! -x "$PIPER_BIN" ]]; then
    PIPER_ASSET=""
    if [[ "$OS" == "Linux" && "$ARCH" == "aarch64" ]]; then
      PIPER_ASSET="piper_linux_aarch64.tar.gz"
    elif [[ "$OS" == "Linux" && "$ARCH" == "x86_64" ]]; then
      PIPER_ASSET="piper_linux_x86_64.tar.gz"
    elif [[ "$OS" == "Darwin" && "$ARCH" == "arm64" ]]; then
      PIPER_ASSET="piper_macos_aarch64.tar.gz"
    elif [[ "$OS" == "Darwin" && "$ARCH" == "x86_64" ]]; then
      PIPER_ASSET="piper_macos_x64.tar.gz"
    fi

    if [[ -n "$PIPER_ASSET" ]]; then
      PIPER_URL="https://github.com/rhasspy/piper/releases/download/${PIPER_VER}/${PIPER_ASSET}"
      echo "[voice] Installing Piper TTS binary (${PIPER_ASSET})..."
      if [[ "$DRY_RUN" -eq 1 ]]; then
        echo "[dry-run] download $PIPER_URL -> $PIPER_DIR and symlink $PIPER_BIN"
      else
        mkdir -p "$PIPER_DIR" "$HOME/.local/bin"
        TMP_TGZ="$(mktemp)"
        curl -fL "$PIPER_URL" -o "$TMP_TGZ"
        tar -xzf "$TMP_TGZ" -C "$PIPER_DIR" --strip-components=1
        rm -f "$TMP_TGZ"
        ln -sf "$PIPER_DIR/piper" "$PIPER_BIN"
      fi
    else
      echo "[voice] WARN: No prebuilt Piper release for ${OS}/${ARCH}; espeak-ng will be used as fallback." >&2
    fi
  else
    echo "[voice] Piper binary already installed."
  fi

  VOICE_BASE="https://huggingface.co/rhasspy/piper-voices/resolve/v1.0.0/en/en_US/lessac/medium"
  if [[ ! -f "$PIPER_MODEL" || ! -f "$PIPER_JSON" ]]; then
    echo "[voice] Downloading Piper voice model -> $PIPER_MODEL_DIR..."
    run mkdir -p "$PIPER_MODEL_DIR"
    run curl -fL "${VOICE_BASE}/en_US-lessac-medium.onnx" -o "$PIPER_MODEL"
    run curl -fL "${VOICE_BASE}/en_US-lessac-medium.onnx.json" -o "$PIPER_JSON"
  else
    echo "[voice] Piper voice model already present: $PIPER_MODEL"
  fi
fi

# 4. Optional Vosk offline STT model
if [[ "$WITH_VOSK" -eq 1 ]]; then
  VOSK_NAME="vosk-model-small-en-us-0.15"
  VOSK_DIR="$ROOT/output/models/${VOSK_NAME}"
  if [[ ! -d "$VOSK_DIR" ]]; then
    VOSK_URL="https://alphacephei.com/vosk/models/${VOSK_NAME}.zip"
    echo "[voice] Downloading Vosk offline model -> $VOSK_DIR..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] download and unzip $VOSK_URL into $ROOT/output/models/"
    else
      mkdir -p "$ROOT/output/models"
      TMP_ZIP="$(mktemp)"
      curl -fL "$VOSK_URL" -o "$TMP_ZIP"
      unzip -q -o "$TMP_ZIP" -d "$ROOT/output/models"
      rm -f "$TMP_ZIP"
    fi
  else
    echo "[voice] Vosk model already present: $VOSK_DIR"
  fi
fi

# 5. Optional Whisper model pre-cache
if [[ "$PREFETCH_WHISPER" -eq 1 ]]; then
  PY="$ROOT/.venv/bin/python"
  [[ -x "$PY" ]] || PY="$(command -v python3)"
  WHISPER_MODEL="$("$PY" -c "import json; c=json.load(open('$ROOT/config.json')); print(c.get('voice',{}).get('whisper_model','tiny.en'))" 2>/dev/null || echo tiny.en)"
  echo "[voice] Pre-fetching faster-whisper model '${WHISPER_MODEL}'..."
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] $PY -c \"from faster_whisper import WhisperModel; WhisperModel('${WHISPER_MODEL}', device='cpu', compute_type='int8')\""
  else
    "$PY" -c "from faster_whisper import WhisperModel; WhisperModel('${WHISPER_MODEL}', device='cpu', compute_type='int8')"
  fi
fi

echo "[voice] Done. Enable voice in config.json ('voice.enabled': true) when ready."
