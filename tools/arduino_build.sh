#!/usr/bin/env bash
# Compile every sketch with the REAL Arduino toolchain (arduino-cli + the
# arduino-pico core), exactly as the Arduino IDE does - including the
# IDE's .ino preprocessing (generated function prototypes), which the host
# tests (test/Makefile, plain g++ on the shared headers) do not reproduce.
#
#   tools/arduino_build.sh                     all sketches
#   tools/arduino_build.sh Zenith_Master       only sketches whose path contains the word
#   tools/arduino_build.sh Master Ground       several words: sketches matching any of them
#
# Needs arduino-cli with the core rp2040:rp2040 (board manager URL
# https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json)
# and the libraries LoRa, Adafruit NeoPixel, Adafruit SSD1306, Adafruit GFX
# Library (Library Manager) plus Voltino_TriSense_V2 - installed, or as a
# checkout named by TRISENSE_V2=... (private repo Tomasraketak/VoltinoTrisenseV2).
# Optional: ARDUINO_CLI=<path to arduino-cli>, ARDUINO_CONFIG=<cli.yaml>.
# tools/setup_arduino.sh installs all of it and sets these up by itself.
# The CI workflow .github/workflows/arduino-build.yml runs this on every push.
set -u
cd "$(dirname "$0")/.."

# tools/setup_arduino.sh leaves its paths here; explicit variables still win.
ENV_SH="${ARDUINO_HOME:-$HOME/.arduino-zenith}/env.sh"
[ -f "$ENV_SH" ] && . "$ENV_SH"

CLI=${ARDUINO_CLI:-arduino-cli}
[ -n "${ARDUINO_CONFIG:-}" ] && CLI="$CLI --config-file $ARDUINO_CONFIG"
LIBS=()
[ -n "${TRISENSE_V2:-}" ] && [ -d "${TRISENSE_V2}" ] && LIBS+=(--library "$TRISENSE_V2")

PICO2=rp2040:rp2040:rpipico2
PICO2W=rp2040:rp2040:rpipico2w
XIAO=rp2040:rp2040:seeed_xiao_rp2350

# sketch directory              board    extra compiler flags
SKETCHES="
firmware/Zenith_Master          $PICO2   -
firmware/Zenith_Position        $XIAO    -
firmware/Ground_Station         $PICO2W  -
"

wanted() {
    [ $# -le 1 ] && return 0
    local dir=$1; shift
    for w in "$@"; do [[ "$dir" == *"$w"* ]] && return 0; done
    return 1
}

fail=0; n=0
while read -r dir fqbn flags; do
    [ -z "$dir" ] && continue
    wanted "$dir" "$@" || continue
    n=$((n + 1))
    extra=()
    label="$dir"
    if [ "$flags" != "-" ]; then
        extra=(--build-property "compiler.cpp.extra_flags=$flags")
        label="$dir ($flags)"
    fi
    if out=$($CLI compile --fqbn "$fqbn" "${LIBS[@]}" "${extra[@]}" --warnings default "$dir" 2>&1); then
        echo "OK    $label  [$fqbn]  $(echo "$out" | grep -o 'Sketch uses [0-9]* bytes' | grep -o '[0-9]*') B flash"
    else
        echo "FAIL  $label  [$fqbn]"
        echo "$out" | grep -E "error|Error" | head -20 | sed 's/^/      /'
        fail=$((fail + 1))
    fi
done <<< "$SKETCHES"

echo "$((n - fail)) of $n sketches compiled"
[ $fail -eq 0 ]
