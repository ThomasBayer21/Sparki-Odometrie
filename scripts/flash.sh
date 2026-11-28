#!/usr/bin/env bash
# Sparki flashen — robust über das Bootloader-Fenster.
#
# Ablauf: 1200-Baud-Touch auf dem CDC-Port resettet den ATmega32U4.
#   Port weg (USB-Detach) -> Port wieder da = Caterina-Bootloader (~8 s Fenster)
#   -> in diesem Fenster direkt avrdude (avr109), kein erneuter Touch nötig.
#
#   bash scripts/flash.sh            # optional: Port als $1, default /dev/ttyACM0
set -uo pipefail

SKETCH="$(cd "$(dirname "$0")/../firmware/SparkiScan" && pwd)"
BUILD=/tmp/sparki-build
HEX="$BUILD/SparkiScan.ino.hex"
PORT="${1:-/dev/ttyACM0}"
AVRDUDE="$(ls "$HOME"/.arduino15/packages/arduino/tools/avrdude/*/bin/avrdude 2>/dev/null | sort | tail -1)"

[ -x "$AVRDUDE" ] || { echo "avrdude nicht gefunden" >&2; exit 1; }

# Hex bauen, falls nicht vorhanden
if [ ! -f "$HEX" ]; then
  export PATH="$HOME/.local/bin:$PATH"
  echo "Kompiliere Sketch ..."
  arduino-cli compile --fqbn arduino:avr:leonardo --build-path "$BUILD" "$SKETCH" || exit 1
fi

echo "Reset per 1200-Baud-Touch auf $PORT ..."
python3 -c "import serial; serial.Serial('$PORT', 1200, timeout=0.2).close()" 2>/dev/null \
  || { echo "Port $PORT nicht oeffenbar" >&2; exit 1; }

echo "Warte auf USB-Detach (kann mehrere Sekunden dauern) ..."
for _ in $(seq 1 400); do [ ! -e "$PORT" ] && break; sleep 0.05; done
echo "Warte auf Bootloader-Port ..."
for _ in $(seq 1 400); do [ -e "$PORT" ] && break; sleep 0.05; done
[ -e "$PORT" ] || { echo "kein Port erschienen" >&2; exit 1; }
sleep 0.5  # Enumerierung abschließen lassen

echo "Bootloader da — flashe $HEX ..."
if "$AVRDUDE" -p atmega32u4 -c avr109 -P "$PORT" -U "flash:w:$HEX:i"; then
  echo "FLASH OK"
else
  echo "FLASH FEHLGESCHLAGEN" >&2; exit 1
fi
