#!/usr/bin/env bash
# One-time (idempotent) setup of everything tools/arduino_build.sh needs, on
# Linux x86-64 (a cloud session, CI-like box, WSL):
#
#   tools/setup_arduino.sh            installs into ~/.arduino-zenith
#   ARDUINO_HOME=/some/dir tools/setup_arduino.sh
#
# What it installs:
#   - arduino-cli (release tarball from GitHub, no install script)
#   - the arduino-pico core rp2040:rp2040 (Pico 2 / Pico 2 W / XIAO RP2350)
#   - Library Manager libraries: LoRa, Adafruit NeoPixel, Adafruit SSD1306,
#     Adafruit GFX Library
#   - a checkout of VoltinoTrisenseV2 (Voltino_TriSense_V2, latest main; pulled
#     again on every run). It is a PRIVATE repository: in a Claude cloud
#     session attach it first (add_repo Tomasraketak/VoltinoTrisenseV2), on
#     your own machine git needs your GitHub login. Without it everything else
#     is still set up and only Zenith_Position cannot be built.
# and writes $ARDUINO_HOME/env.sh, which tools/arduino_build.sh sources by
# itself - after this, just run tools/arduino_build.sh.
#
# Needs network access to github.com, downloads.arduino.cc and the GitHub
# release assets of earlephilhower/arduino-pico (~900 MB once, mostly the
# RP2350 toolchain).
set -eu

ARDUINO_HOME=${ARDUINO_HOME:-$HOME/.arduino-zenith}
CLI_VERSION=${CLI_VERSION:-1.1.1}
mkdir -p "$ARDUINO_HOME/bin" "$ARDUINO_HOME/libs"
cd "$ARDUINO_HOME"

CLI="$ARDUINO_HOME/bin/arduino-cli"
if [ ! -x "$CLI" ]; then
    echo "== arduino-cli $CLI_VERSION"
    curl -fsSL -o cli.tgz \
        "https://github.com/arduino/arduino-cli/releases/download/v${CLI_VERSION}/arduino-cli_${CLI_VERSION}_Linux_64bit.tar.gz"
    tar -xzf cli.tgz -C bin arduino-cli
    rm -f cli.tgz
fi

CFG="$ARDUINO_HOME/cli.yaml"
cat > "$CFG" <<YAML
board_manager:
  additional_urls: [https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json]
directories:
  data: $ARDUINO_HOME/data
  downloads: $ARDUINO_HOME/dl
  user: $ARDUINO_HOME/user
YAML
A="$CLI --config-file $CFG"

echo "== arduino-pico core"
$A core update-index
$A core install rp2040:rp2040

echo "== Library Manager libraries"
$A lib update-index
$A lib install "LoRa" "Adafruit NeoPixel" "Adafruit SSD1306" "Adafruit GFX Library"

echo "== Voltino_TriSense_V2 (latest main)"
TRISENSE_V2="$ARDUINO_HOME/libs/VoltinoTrisenseV2"
if [ -d "$TRISENSE_V2/.git" ]; then
    git -C "$TRISENSE_V2" pull -q --ff-only || echo "warning: could not update VoltinoTrisenseV2"
elif ! GIT_TERMINAL_PROMPT=0 git clone -q --depth 1 https://github.com/Tomasraketak/VoltinoTrisenseV2 "$TRISENSE_V2"; then
    rm -rf "$TRISENSE_V2"
    echo "warning: VoltinoTrisenseV2 is private and could not be cloned - attach it to the"
    echo "         session (add_repo) or log git in to GitHub, then run this again."
    echo "         Until then Zenith_Position does not build."
fi

cat > "$ARDUINO_HOME/env.sh" <<ENV
# Written by tools/setup_arduino.sh - sourced by tools/arduino_build.sh.
: "\${ARDUINO_CLI:=$CLI}"
: "\${ARDUINO_CONFIG:=$CFG}"
: "\${TRISENSE_V2:=$TRISENSE_V2}"
export ARDUINO_CLI ARDUINO_CONFIG TRISENSE_V2
ENV

echo "== ready: $($CLI version)"
echo "   run tools/arduino_build.sh"
