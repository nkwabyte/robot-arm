#!/usr/bin/env bash
# Install Arduino UNO toolchain (arduino-cli, arduino:avr core, AFMotor library),
# optional wokwi-cli, and optionally compile or flash arduino/robot/robot.ino.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/setup/setup_arduino.sh [options]

Sets up the Arduino UNO firmware toolchain for arduino/robot/robot.ino:
  1. Installs `arduino-cli` (into ~/.local/bin or via Homebrew on macOS) if missing
  2. Installs `arduino:avr` board core
  3. Installs libraries listed in `arduino/robot/libraries.txt` ("Adafruit Motor Shield library")
  4. Optional extras:
       --with-wokwi      Install `wokwi-cli` for automated virtual UNO testing
       --compile         Compile firmware into `arduino/robot/build/`
       --flash [PORT]    Compile and upload to Arduino UNO (auto-detects serial port if omitted)
       --skip-os         Ignored (kept for installer flag compatibility)
       --dry-run         Print actions without modifying the system
       -h, --help        Show this help message
EOF
}

WITH_WOKWI=0
DO_COMPILE=0
DO_FLASH=0
FLASH_PORT=""
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --with-wokwi) WITH_WOKWI=1; shift ;;
    --compile) DO_COMPILE=1; shift ;;
    --flash)
      DO_FLASH=1
      DO_COMPILE=1
      if [[ $# -ge 2 && "$2" != -* ]]; then
        FLASH_PORT="$2"; shift 2
      else
        shift
      fi
      ;;
    --skip-os) shift ;;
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

export PATH="$HOME/.local/bin:$PATH"

# 1. Install arduino-cli if missing
if ! command -v arduino-cli >/dev/null 2>&1; then
  echo "[arduino] Installing arduino-cli..."
  if [[ "$(uname -s)" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
    run brew install arduino-cli
  else
    run mkdir -p "$HOME/.local/bin"
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=$HOME/.local/bin sh"
    else
      curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR="$HOME/.local/bin" sh
    fi
  fi
else
  ARD_VER="$(arduino-cli version 2>/dev/null || command -v arduino-cli)"
  echo "[arduino] Found ${ARD_VER}"
fi

# 2. Install arduino:avr core
echo "[arduino] Updating core index and ensuring arduino:avr core..."
run arduino-cli core update-index
run arduino-cli core install arduino:avr

# 3. Install libraries from arduino/robot/libraries.txt
LIB_FILE="$ROOT/arduino/robot/libraries.txt"
if [[ -f "$LIB_FILE" ]]; then
  while IFS= read -r lib || [[ -n "$lib" ]]; do
    lib="$(echo "$lib" | sed 's/^[[:space:]]*//;s/[[:space:]]*$//')"
    [[ -z "$lib" || "$lib" == \#* ]] && continue
    echo "[arduino] Installing library: $lib"
    run arduino-cli lib install "$lib"
  done < "$LIB_FILE"
else
  echo "[arduino] Installing Adafruit Motor Shield library..."
  run arduino-cli lib install "Adafruit Motor Shield library"
fi

# 4. Optional wokwi-cli
if [[ "$WITH_WOKWI" -eq 1 ]]; then
  if ! command -v wokwi-cli >/dev/null 2>&1; then
    echo "[arduino] Installing wokwi-cli..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] curl -L https://wokwi.com/ci/install.sh | sh"
    else
      curl -fsSL https://wokwi.com/ci/install.sh | sh
    fi
  else
    echo "[arduino] Found wokwi-cli ($(command -v wokwi-cli))"
  fi
fi

# 5. Optional compile
SKETCH_DIR="$ROOT/arduino/robot"
BUILD_DIR="$SKETCH_DIR/build"
if [[ "$DO_COMPILE" -eq 1 ]]; then
  echo "[arduino] Compiling $SKETCH_DIR -> $BUILD_DIR..."
  run arduino-cli compile --fqbn arduino:avr:uno --output-dir "$BUILD_DIR" "$SKETCH_DIR"
fi

# 6. Optional flash
if [[ "$DO_FLASH" -eq 1 ]]; then
  if [[ -z "$FLASH_PORT" ]]; then
    for candidate in /dev/ttyACM* /dev/ttyUSB* /dev/cu.usbmodem* /dev/cu.usbserial*; do
      if [[ -e "$candidate" ]]; then
        FLASH_PORT="$candidate"
        break
      fi
    done
  fi
  if [[ -z "$FLASH_PORT" ]]; then
    if [[ "$DRY_RUN" -eq 1 ]]; then
      FLASH_PORT="/dev/ttyACM0"
    else
      echo "[arduino] Error: No Arduino serial port found. Pass --flash /dev/ttyACM0 explicitly." >&2
      exit 1
    fi
  fi
  echo "[arduino] Uploading firmware to $FLASH_PORT..."
  run arduino-cli upload -p "$FLASH_PORT" --fqbn arduino:avr:uno --input-dir "$BUILD_DIR" "$SKETCH_DIR"
fi

echo "[arduino] Done."
