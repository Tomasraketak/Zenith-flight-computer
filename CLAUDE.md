# Zenith — notes for Claude

Flight software for the Zenith flight computer (rocket Sapphire): Arduino sketches
for RP2350 boards (arduino-pico core) in `firmware/`, shared headers in
`firmware/common/`, host tests in `test/`, Python GUIs in `gui/`, the Windows launcher in
`tools/windows/`. The owner builds and flashes in the **Arduino IDE on Windows** — a
sketch that does not compile there is a broken deliverable, whatever the host tests say.

## Before handing over ANY change to a sketch or a header: compile for real

```bash
tools/setup_arduino.sh        # once per machine/session, ~1 min, idempotent
tools/arduino_build.sh        # all 3 sketches, must end "3 of 3 sketches compiled"
tools/arduino_build.sh Zenith_Master  # just the sketches whose path contains the word
make -C test                  # host tests: protocol, flight simulation, header-copy sync
QT_QPA_PLATFORM=offscreen python3 test/gui_smoke.py   # after a GUI change (pip install -r gui/requirements.txt)
```

`setup_arduino.sh` installs arduino-cli (release tarball, no install script), the
arduino-pico core `rp2040:rp2040`, the Library Manager libraries and a checkout of
VoltinoTrisenseV2 into `~/.arduino-zenith`; `arduino_build.sh` picks that up by itself.
**VoltinoTrisenseV2 is a private repository:** in a cloud session attach it first with
`add_repo` (Tomasraketak/VoltinoTrisenseV2, access "read"), then run the setup — without it
Zenith_Position does not build (the setup says so and carries on). The host tests are
plain g++ on the shared headers and miss the IDE-only failures below; do not report a
sketch change as done on them alone. CI (`.github/workflows/arduino-build.yml`) runs both
on every push — check it went green before merging. It compiles Zenith_Position only when
the repository secret `TRISENSE_V2_TOKEN` (read token for VoltinoTrisenseV2) is set;
otherwise it shows a warning and builds the other two.

## Arduino IDE pitfalls that have broken the build here

The IDE writes a prototype for every function defined in a `.ino` and puts all of them
above the FIRST function in the file.

- A function whose signature uses a struct defined further down fails
  (`'ParamImage' does not name a type`). Define it above the first function, as Zenith_Master
  does with `ParamImage`.
- **Templates** (and `auto f(...) -> decltype(...)`) in a `.ino` cannot be prototyped. Put
  them in a `.h` next to the sketch.
- Do not add a function definition near the top of a `.ino`: it becomes the "first
  function" and drags every prototype above the structs they need.
- Never name a constant like an arduino-pico macro: `PIN_LED`, `PIN_SPI0_*`,
  `PIN_SERIAL*`, `LED_BUILTIN`, `SS`, `MOSI`, … (they are `#define`d in `pins_arduino.h`).
  The sketches use `PIN_LINK_TX`, `PIN_LORA_CS`, … for that reason.

## Boards (FQBN)

| Sketch | Board |
|---|---|
| `firmware/Zenith_Master` (M) | Pico 2 `rp2040:rp2040:rpipico2` |
| `firmware/Zenith_Position` (POS) | Seeed XIAO RP2350 `rp2040:rp2040:seeed_xiao_rp2350` |
| `firmware/Ground_Station` | Pico 2 W `rp2040:rp2040:rpipico2w` |

## Libraries

- `Tomasraketak/VoltinoTrisenseV2` (private) — `Voltino_TriSense_V2`, the IMU/baro/mag
  driver Zenith_Position uses (`TriSense.h` + `TriSenseZenith.h`: LSM6DSV32X + LSM6DSV320X,
  MMC5983MA, BMP580). Host tests: `make -C tests/host test`. It is NOT the Daidalos
  library `Voltino_TriSense_Library`: both ship a `TriSense.h`, never put both on the
  include path.
- Library Manager: LoRa (Sandeep Mistry), Adafruit NeoPixel, Adafruit SSD1306 +
  Adafruit GFX Library (ground station only).

To change VoltinoTrisenseV2, attach it with `add_repo` (access "push"). A library change
that a sketch depends on goes in first, then the sketch.

## Other repositories that share code with this one

- `Tomasraketak/RampaCode` — one rampa firmware for Zenith and Daidalos; carries a copy of
  `zenith_link.h` (the umbilical protocol).
- `Tomasraketak/GroundStation` — the unified ground station (Zenith + Daidalos, chosen in
  its GUI); carries copies of `zenith_link.h`. `firmware/Ground_Station` here is the older
  Zenith-only station: an uplink/telemetry change goes into both.
- `Tomasraketak/Daidalos_Landing_Rocket_Code` — Zenith's navigation, diagnostic GUI and
  ground station board follow Daidalos; its fixes are often worth porting (and back).

All three are public: a plain `git clone` next to this repo (`../RampaCode`,
`../GroundStation`) is enough to read them and lets `tools/sync_common.py` check their
copies; to push, attach with `add_repo` (access "push").

## Other conventions

- `firmware/common/*.h` are copied into each sketch folder (the Arduino builder does not
  follow `../common`); `make -C test` (target `sync`) fails if a copy drifted — edit
  `common/`, then `python3 tools/sync_common.py --fix`, and add new copies to `SKETCHES`
  in `tools/sync_common.py`.
- A change to `zenith_link.h` (wire formats, `ZENITH_FW_VERSION`) has to reach the copies
  in RampaCode and GroundStation as well, or the boards stop understanding each other. Do
  not bump `ZENITH_FW_VERSION` for a single-board fix.
- Hardware facts (pins, dividers, what a net really connects to) come from
  `hardware/production/` (the manufactured board, 2026-12-24; connector names differ from the
  older text netlists: J7 is breakwire 2 now, not PYRO1) and `docs/PINOUT.md`, not from code
  comments. `SerialUART::availableForWrite()` returns 0/1, not a byte count. Example: R28 (10 kΩ from VBAT) holds the unarmed `PYRO_RAIL` at ~0.8 × VBAT,
  so "rail above half the battery" does not prove the rail switched on.
- Flight logic and navigation changes get a scenario in `test/sim_test.cpp`; the
  simulated atmosphere must stay the one the navigation assumes (pad temperature,
  6.5 K/km lapse rate).
- The owner writes in Czech; answer in Czech. README, docs and GUI texts are Czech, code
  comments English.
