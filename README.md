# prius-airmate-satellite

An ESP32-C6 BLE satellite that lets the
[Prius car computer](https://github.com/PiotrTopa/cyberpank-prius-gen2-computer) read and
control an Anycubic resin heater / air-purifier board running the
[openairmate](https://github.com/PiotrTopa/openairmate) firmware.

```
car computer ──BLE, Ed25519 mutual auth──► ESP32-C6 (this repo) ──UART 115200──► heater board (openairmate)
```

**Based on openairmate.** The board hardware, the replacement board firmware, its UART
protocol, its safety rules and how to flash it are all documented in
[openairmate](https://github.com/PiotrTopa/openairmate). This repo only covers the satellite.

**Status: compile-checked only, hardware-untested.** It builds with arduino-cli and the
Arduino-ESP32 3.3.12 core. It has not yet run against the heater board or the car. The BLE
link and auth code comes from the car repo's reference satellite, which has been verified on
the car (esp1, sat_id 300, on an ESP32-C6).

## What it does

- Connects to the car's BLE advertisement and runs the satellite auth handshake. The car is
  pinned by its fixed address, and the satellite has its own key and certificate from
  `prius-satkey`.
- Reports heater telemetry: temperature, set-point, thermostat on/off, heater duty, PTC fan,
  USB output, board mode, error bits and input voltage.
- Takes three commands from the car: set-point, thermostat on/off, and USB output on/off.
  The board's purifier output P5 feeds a 24→5 V buck that powers a USB socket.
- Sends a heartbeat (`?`) to the board every 5 s, so the board's 30 s ESP health check
  stays satisfied.
- Never takes manual control of the board. It only uses the supervisor commands
  `T`/`A`/`L`/`P`/`?`, never `H`/`F`/`D`/`B`, so the board's thermostat and safety limits
  always stay in charge.

## Hardware and wiring (ESP32-C6 SuperMini)

| SuperMini | Connection |
|---|---|
| GPIO4 (UART RX) | board P4 TX → 1 kΩ → GPIO4, with 2.2 kΩ from GPIO4 to GND (5 V → 3.4 V divider) |
| GPIO5 (UART TX) | GPIO5 → 1 kΩ → board P4 RX |
| GPIO1 (ADC) | input voltage: 100 kΩ from V_in, 5.1 kΩ to GND; factor 20.36 (calibrated at 24.31 V) |
| GND | board GND |
| 5V | from the regulator in [docs/power.md](docs/power.md). **Do not** take it from the board's P4 5 V pin: that rail is the board's own small 78L05 |

The board side (P4 pinout, where to find it) is described in openairmate. Pins, timings and
policies are all in [`prius_airmate_satellite/config.h`](prius_airmate_satellite/config.h).

## Build

```sh
arduino-cli core install esp32:esp32@3.3.12
arduino-cli lib install NimBLE-Arduino@2.5.2 Crypto@0.4.0 ArduinoJson@7.4.3   # Crypto = rweather
arduino-cli compile --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc prius_airmate_satellite
```

Without a `provision.h` the build uses `provision.example.h`, whose keys are all zero. The
firmware runs, but the car refuses it.

Build options are `-D` flags passed with
`--build-property "compiler.cpp.extra_flags=-DNAME=VALUE ..."`:

| Flag | Default | Meaning |
|---|---|---|
| `SAT_LINK_LOSS_ACTION` | `0` | with no car link for `SAT_LINK_LOSS_MS`: 0 = leave the board thermostat running at its last set-point; 1 = send `A0` (thermostat off); 2 = send `A0` + `P0` (also USB off) |
| `SAT_LINK_LOSS_MS` | 30 min | how long without an authenticated car link (also counted from boot) before the action fires; it fires once per loss |
| `SAT_MODE_BEACON` | `0` | 1 = beacon satellite: this board advertises and the car connects only while ACC is on. See the car repo's SATELLITES.md §4 |
| `SAT_HEARTBEAT_MS` | 5000 | the longest gap between commands to the board |
| `SAT_LED_PIN` / `SAT_LED_RGB` | -1 / 0 | `8` / `1` uses the SuperMini's WS2812 (bench only; costs current) |
| `SAT_LOG` | 1 | log to USB CDC at 115200 |
| `SAT_BLE_TX_DBM` | 0 | BLE transmit power |

The default link-loss action is to do nothing, on purpose. The board limits itself (60 °C
over-temperature latch, NTC fault latch, set-point range −5..40 °C), and if the ESP crashes
or loses power, the board's 30 s health check switches heater, thermostat and USB off.

## Provisioning and enrolment

Use the same tools and steps as the car repo's reference satellite. Keys never enter this
repo: `.gitignore` excludes `provision.h` and `blob*.json`.

1. On the car (as root, keychain `/etc/prius/satellites`), or on a laptop with a copy of the
   car key, generate the satellite key and certificate:
   ```sh
   prius-satkey new airmate --transport ble --caps airmate,temp,heater,usb,vin -o blob-airmate.json
   ```
   `prius-satkey` picks a free BLE id (300–399; esp1 already has 300) and adds the
   satellite to the keychain. The certificate lets the car accept the satellite even when
   it was signed on another machine.
2. Turn the blob into the header and delete the blob:
   ```sh
   tools/blob2header.py blob-airmate.json      # writes prius_airmate_satellite/provision.h (0600)
   shred -u blob-airmate.json
   ```
   `--car-addr AA:BB:…` overrides the car address for a bench setup where another BlueZ
   adapter plays the car.
3. Build and flash, for example
   `arduino-cli upload --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc -p /dev/ttyACM0 prius_airmate_satellite`.
4. Open the car's pairing window once (dashboard Satellites tab or `satellite_pair_open`),
   so the first LE Secure Connections bond can form. Later reconnects use the bond.

The boot log prints the name, sat_id, fingerprint, `cert yes`, `key ok` and the satellite's
own public BLE address, which the car uses to frame TX lines.

## Car protocol (NDJSON payloads, the `d` object)

Every payload travels inside the car's normal envelope `{"id":<sat_id>,"d":{...}}`.

**Satellite → car**: `status` is sent after auth, after every command, on any change (at
most every 2 s; a temperature change counts at 0.3 °C or more) and every 30 s:

```json
{"a":"status","ver":"airmate-sat-0.1","up":1234,"board":true,
 "t":21.4,"sp":21.5,"th":true,"h":100,"fan":true,"usb":true,"mode":"L","err":0,"age":0,
 "bfw":"airmate fw 1.0","vin":24.3,"llp":0}
```

| Key | Meaning | Board field |
|---|---|---|
| `board` | a valid status line arrived within 12 s (false = board missing or UART broken) | |
| `t` / `sp` | temperature / set-point, °C | `t` / `s` ÷ 10 |
| `th` | thermostat on | `a` |
| `h` | heater duty actually applied, % | `h` |
| `fan` | PTC fan on | `f` |
| `usb` | purifier / USB output on | `p` |
| `mode` | `L` board thermostat, `R` manual | `m` |
| `err` | error bits (decoded in openairmate's protocol docs; 0x40 = ESP lost) | `e` |
| `age` | seconds since that status line | |
| `bfw` | board firmware banner (once seen) | `I …` |
| `vin` | supply voltage at GPIO1, V | |
| `llp` | the compiled `SAT_LINK_LOSS_ACTION` | |

The telemetry keys are left out until the first valid status line has arrived.

**Car → satellite**:

| Payload | Board commands | Notes |
|---|---|---|
| `{"a":"set","sp":21.5}` | `T215` | °C, −5.0..40.0, rounded to 0.1 |
| `{"a":"set","th":true}` | `A1` / `A0` | thermostat on/off |
| `{"a":"set","usb":true}` | `P1` / `P0` | USB socket power |
| `{"a":"set","sp":21.5,"th":true,"usb":false}` | `T215`, `A1`, `P0` | sent in this order; nothing is sent if any field is invalid |
| `{"a":"local"}` | `L` | leave manual mode (only matters if something else put the board in `R`) |
| `{"a":"status"}` | `?` | fresh status now |
| `{"a":"ping"}` | | answered with `pong` |

Each command is answered, once the board has replied to every part of it, with a fresh
`status` followed by `{"a":"ack","cmd":"set","ok":true}`. On failure the ack is
`{"a":"ack","cmd":"set","ok":false,"err":"sp out of range"}`; the possible errors are
`board ERR`, `board timeout`, `busy`, validation messages and `unknown command`.

The car can already send these today with the REST command
`satellite_send {"device_id":<sat_id>,"payload":{"a":"set","th":true}}`. To show the
telemetry, the car side needs changes, listed in
[docs/car-integration.md](docs/car-integration.md).

## Power

The satellite does not use Wi-Fi, runs the CPU at 80 MHz, uses a 400–500 ms connection
interval and 0 dBm transmit power, and scans less often when the car is away. The stock
Arduino-ESP32 libraries are built without power management, so the chip does not light-sleep.
The current budget, estimates for a light-sleep build, and the LDO choice are in
[docs/power.md](docs/power.md). All figures are estimates until measured.

## Layout

```
prius_airmate_satellite/
  prius_airmate_satellite.ino   app: telemetry, commands, link-loss policy, power setup
  config.h                      pins, ids, timings, policies
  airmate.h                     board UART client (status parser, command queue, heartbeat)
  ble_link.h                    BLE link + Ed25519 auth (from the car repo's reference satellite)
  provision.example.h           placeholder keys (the real provision.h is git-ignored)
tools/blob2header.py            prius-satkey blob → provision.h (from the reference satellite)
docs/power.md                   current budget, LDO
docs/car-integration.md         car-side changes needed to show/control the heater
```

## Licence

MIT, see [LICENSE](LICENSE). `ble_link.h`, `provision.example.h` and `tools/blob2header.py`
are adapted from the MIT-licensed reference satellite in
[cyberpank-prius-gen2-computer](https://github.com/PiotrTopa/cyberpank-prius-gen2-computer)
(`satellites/esp32s3-ble/`).
