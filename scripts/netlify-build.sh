#!/usr/bin/env bash
# Compila el firmware y deja los binarios y el manifiesto de ESP Web Tools en site/firmware.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export PLATFORMIO_CORE_DIR="${PLATFORMIO_CORE_DIR:-$HOME/.platformio}"

python3 -m pip install --quiet --upgrade platformio pillow || python3 -m pip install --quiet --break-system-packages platformio pillow

cd "$ROOT/firmware"
python3 -m platformio run -e waveshare7

B="$ROOT/firmware/.pio/build/waveshare7"
OUT="$ROOT/site/firmware"
mkdir -p "$OUT"
cp "$B/bootloader.bin" "$B/partitions.bin" "$B/firmware.bin" "$OUT/"
BOOT_APP0="$(find "$PLATFORMIO_CORE_DIR/packages" -path '*framework-arduinoespressif32*' -name boot_app0.bin | head -n 1)"
cp "$BOOT_APP0" "$OUT/boot_app0.bin"

# Mapa de Osuna (teselas del IGN) para la partición «map»
python3 "$ROOT/scripts/build_map.py" "$OUT/map.bin" || echo "mapa: no se pudo generar, se instala sin mapa"

python3 "$ROOT/scripts/manifest.py" "$ROOT/firmware/src/ui.h" "$OUT/manifest.json"
ls -la "$OUT"
