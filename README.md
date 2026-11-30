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
  USB output, board mode, error bits, button presses and input voltage.
- Makes every board function reachable from the car: thermostat (auto mode) with set-point,
  USB output (the board's purifier output P5 feeds a 24→5 V buck that powers a USB socket),
  manual heater duty and PTC fan, display text and brightness.
- Normally leaves the board's own thermostat in charge (`T`/`A`/`L`/`P`/`?`). Manual
  control (`H`/`F`/`D`) is used only on a car request and only while the car link holds; the
  board's safety limits apply in every mode.
- Stops heating when the car link is gone (default: 10 s grace, then heater off and the
  PTC fan on for 60 s), and heart-beats the board (`?` every 5 s, every 1.5 s in manual
  mode), see [Watchdogs](#watchdogs).

**Car software heartbeat.** The car backend pings every authenticated BLE satellite every 5 s. If the
satellite hears nothing from the car for `SAT_CAR_SILENCE_MS` (15 s) on a still-connected radio link
(backend or prius-bled crashed, BlueZ keeps the connection), it drops the link and the link-loss
policy runs as for a radio loss. Bench-verified: car software killed → heating off after ~21 s,
fan 60 s, then off.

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

Host test of the parser and command mapping:
`g++ -std=c++17 -I ~/Arduino/libraries/ArduinoJson/src tests/host_test.cpp -o /tmp/t && /tmp/t`.

Without a `provision.h` the build uses `provision.example.h`, whose keys are all zero. The
firmware runs, but the car refuses it.

Build options are `-D` flags passed with
`--build-property "compiler.cpp.extra_flags=-DNAME=VALUE ..."`:

| Flag | Default | Meaning |
|---|---|---|
| `SAT_LINK_LOSS_ACTION` | `3` | with no car link for `SAT_LINK_LOSS_MS`: 3 = cooldown (stop heating, PTC fan on for `SAT_COOLDOWN_MS`, then thermostat mode with the thermostat off); 0 = leave the board thermostat running at its last set-point; 1 = send `A0` (thermostat off); 2 = send `A0` + `P0` (also USB off) |
| `SAT_LINK_LOSS_MS` | 10 s | grace without an authenticated car link (also counted from boot) before the action fires; rides out reconnect blips; fires once per loss |
| `SAT_COOLDOWN_MS` | 60 s | fan run time of the cooldown |
| `SAT_MODE_BEACON` | `0` | 1 = beacon satellite: this board advertises and the car connects only while ACC is on. See the car repo's SATELLITES.md §4 |
| `SAT_HEARTBEAT_MS` | 5000 | the longest gap between commands to the board |
| `SAT_MANUAL_HEARTBEAT_MS` | 1500 | the same in manual mode (board heater watchdog: 3 s) |
| `SAT_WDT_MS` | 30000 | satellite task watchdog timeout |
| `SAT_LED_PIN` / `SAT_LED_RGB` | -1 / 0 | `8` / `1` uses the SuperMini's WS2812 (bench only; costs current) |
| `SAT_LOG` | 1 | log to USB CDC at 115200 |
| `SAT_BLE_TX_DBM` | 0 | BLE transmit power |
| `SAT_BURST_MS` | 5000 | fast connection interval for this long after car traffic, a queued command or a button press (0 = never) |
| `SAT_BURST_MIN` / `SAT_BURST_MAX` | 12 / 24 | burst interval in 1.25 ms units (15–30 ms, slave latency 0) |
| `SAT_CONN_MIN` / `SAT_CONN_MAX` | 320 / 400 | interval outside bursts (400–500 ms) |
| `SAT_WRITE_NO_RSP` | 1 | scanner mode: after auth, send to the car with Write Commands (no ATT response); 0 = Write Requests as the reference satellite |
| `SAT_CMD_QUEUE` | 4 | car commands that may wait behind the one being executed; one more gets `busy` |

The default link-loss action is the cooldown: 10 s after the car link drops (or 10 s after
boot without a car link) the satellite sends `A0` (thermostat off), then `H0` and `F1`
(manual mode: heater 0, PTC fan on), keeps the 1.5 s heartbeat, and after 60 s sends `F0`
and `L` (back to the board's thermostat mode, thermostat off). The USB output is left
alone. If the car comes back during the cooldown, the satellite sends `F0` and `L` before
handling the car's first command; the thermostat stays off until the car (or the power
button) switches it on. If the link drops while the car holds the board in manual mode,
the cooldown starts at once, without the grace.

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

**Satellite → car**: `status` is sent after auth, after every command, about 0.3 s after a
button press, on any change (at most every 2 s; a temperature change counts at 0.3 °C or
more) and every 30 s. The first status of a session:

```json
{"a":"status","up":1234,"board":true,"t":21.4,"sp":21.5,"th":true,"h":100,"fan":true,
 "usb":true,"mode":"L","op":"auto","age":0,"vin":24.3,"lls":"ok",
 "ver":"airmate-sat-0.4.1","ui":"airmate@1","rst":"power","llp":3}
```

(`bfw` follows in the next status, about 2 s later, when it does not fit.)

Every status fits one BLE write (≤ 240 bytes with the envelope and newline; 244 bytes fit
at MTU 247), checked by `tests/host_test.cpp` for the longest value of every key:
- `err`, `man` and `btn` are left out at their default (0, false, 0). An absent key means
  that value.
- `ver`, `ui`, `rst`, `llp` and `bfw` are session-once keys: they come in the first status
  after auth (`bfw` also when the board banner changes), and the car keeps them. Any that do
  not fit go in the next status, about 2 s later (tried in the order ver, ui, rst, llp, bfw).
- The other keys are in every status (the `t` … `age` board keys once a valid board status
  line has arrived).

| Key | Meaning | Board field |
|---|---|---|
| `board` | a valid status line arrived within 12 s (false = board missing or UART broken) | |
| `t` / `sp` | temperature / set-point, °C | `t` / `s` ÷ 10 |
| `th` | thermostat on | `a` |
| `h` | heater duty actually applied, % | `h` |
| `fan` | PTC fan on | `f` |
| `usb` | purifier / USB output on | `p` |
| `mode` | raw board mode: `L` board thermostat, `R` manual | `m` |
| `op` | `manual` (board mode `R`), else `auto` (thermostat on) or `off` | `m`, `a` |
| `err` | error bits (decoded in openairmate's protocol docs; 0x10 = manual heater watchdog, 0x40 = ESP lost) | `e` |
| `age` | seconds since that status line | |
| `man` | the satellite holds the board in manual mode for the car | |
| `btn` | buttons pressed since the previous status: 1 power, 2 purifier, 4 up, 8 down | `K…`, `k` |
| `bfw` | board firmware banner (session-once, once seen) | `I …` |
| `vin` | supply voltage at GPIO1, V | |
| `llp` | the compiled `SAT_LINK_LOSS_ACTION` (session-once) | |
| `ver` | satellite firmware version (session-once) | |
| `ui` | car-side UI manifest this firmware matches, `airmate@1` (session-once, since 0.4), see [UI manifest](#ui-manifest) | |
| `up` | satellite uptime, s | |
| `lls` | outcome of the latest car link gap: `ok` (no action), `cooldown` (cooldown started, cut short by the car's return), `off` (action completed, heating off) | |
| `rst` | reset reason of the satellite (`power`, `wdt`, `panic`, `brownout`, `sw`, `ext`, …); after a watchdog or panic reset with the BLE step the satellite was in, e.g. `wdt@secure` (steps: `loop`, `scan`, `connect`, `mtu`, `secure`, `discover`, `subscribe`, `hello`, `write`, `teardown`, `boot`; since 0.4.1); first status of each session only (may come one status later when it does not fit) | |

The board telemetry keys (`t` … `age`) are left out until the first valid status line has
arrived.

**Car → satellite**:

| Payload | Board commands | Notes |
|---|---|---|
| `{"a":"auto","sp":21.5}` | `L`, `T215`, `A1` | auto mode: leave manual mode, set-point (optional), thermostat on |
| `{"a":"set","sp":21.5,"th":true,"usb":false}` | `T215`, `A1`, `P0` | any subset; sp °C −5.0..40.0 rounded to 0.1; never changes the mode |
| `{"a":"local"}` | `L` | leave manual mode; thermostat on/off is kept |
| `{"a":"manual","heat":50,"fan":true}` | `H50`, `F1` | either key; heat 0..100 %. Entering manual mode resets the board's heater and fan requests to 0 |
| `{"a":"display","text":"HI","bright":3}` | `B3`, `DHI` | either key; text up to 4 glyphs (`.` adds a decimal point and does not count), `"auto"` → `DA`; brightness 1..8 |
| `{"a":"status"}` | `?` | fresh status now |
| `{"a":"ping"}` | | answered with `pong` |

Every command ends with `?`. Once the board has answered every part, the satellite sends a
fresh `status` and then `{"a":"ack","cmd":"set","ok":true}`. On failure the ack is
`{"a":"ack","cmd":"set","ok":false,"err":"sp out of range"}`; the possible errors are
`board ERR`, `board timeout`, `busy`, `request too long`, validation messages (nothing is
sent then) and `unknown command`.

Commands are validated on arrival (a validation error is acked at once) and then run one at
a time in arrival order: a command sent while another is still with the board waits, and its
board commands are planned when it starts, so it sees the manual state the earlier ones left.
Up to `SAT_CMD_QUEUE` (4) commands can wait; only a command beyond those gets `busy`.
Waiting commands are dropped without an ack when the car link is lost.

Latency: the link idles at a 400–500 ms connection interval. Car traffic, a queued command
or a board button press switches it to 15–30 ms for 5 s (each new trigger extends it), and
the first 5 s after auth run fast too. The controller applies a new interval only some
connection events after the request (typically 6+, about 3 s at 450 ms), so the burst speeds
up follow-up commands. The first command after a quiet period is helped by Write Commands
(`SAT_WRITE_NO_RSP`): its status and ack leave in one connection event instead of one write
per 1–2 intervals.

Manual mode (`manual`, or `display` with custom text):
- The board's thermostat stops regulating; the car owns heater and fan (`op` `manual`,
  `man` true). Custom display text is shown only in manual mode, so it also stops the
  thermostat. `auto` or `local` hands control back.
- The satellite keeps the board's 3 s heater watchdog satisfied by re-sending the heater
  request (or `?`) every 1.5 s.
- If the car link is lost, the satellite starts the link-loss cooldown at once (heater 0,
  fan on; with `SAT_LINK_LOSS_ACTION` 0..2 it sends `L`): manual heat never outlives the
  link. If the board leaves manual mode by itself (10 s without commands, health check),
  `man` turns false. A board found in manual mode that the car did not ask for (for example
  after a satellite reset) gets `L`.
- `display` with only `bright` and/or `"text":"auto"` outside manual mode is sent as
  `B…`/`DA` followed by `L`: the board keeps the brightness and its thermostat.

The car can send these today with the REST command
`satellite_send {"device_id":<sat_id>,"payload":{"a":"auto","sp":21.5}}`. To show the
telemetry, the car side needs changes, listed in
[docs/car-integration.md](docs/car-integration.md).

## UI manifest

[`manifest/airmate.v1.json`](manifest/airmate.v1.json) tells the car computer how to show,
chart and control the heater: every telemetry key with label, unit, kind and whether it goes
into the car's history, and every control mapped onto an `airmate_*` car command. The car
vendors it (`tools/sync_satellite_manifests.py --from <this repo>` in the car repo), validates
it against [`manifest/schema.json`](manifest/schema.json) (generic, for any satellite) and
renders the heater card from it. The firmware names the manifest in the session-once `ui`
key; the car falls back to the `airmate` cap for older firmware. Format and versioning rules:
[docs/manifest.md](docs/manifest.md).

## Watchdogs

| Layer | Trips after | Effect |
|---|---|---|
| Board manual heater watchdog | 3 s without `?`/`P`/manual command in manual mode | heater request 0, `err` 0x10; after 10 s back to the thermostat, thermostat **off** |
| Board ESP health check | 30 s without any valid command | thermostat, heater and USB off, fan after-run, `err` 0x40, display `ESP`; thermostat stays off when the ESP returns |
| BLE step guard | a blocking BLE step overruns its limit: scan 9 s, connect 19 s, MTU / pairing / discovery / subscribe / write with response 10 s (`SAT_BLE_STEP_MS`) | the step is aborted (connect cancelled, link dropped, scan stopped) and the normal retry runs; log `BLE step '…' stuck` |
| Satellite task watchdog | 30 s without progress of the main loop or the keeper task | ESP reset (safety net: the step guard should act first); the next session's first status carries `rst:"wdt@<step>"` |
| Satellite keeper task | main loop stalled (BLE scan / connect / Write Requests at the long interval) | sends `H0` if the car link was lost in manual mode; heart-beats the board only while the loop showed progress within 25 s, so a hung loop is not masked and the board's 30 s health check takes over |
| Car link loss | 10 s (`SAT_LINK_LOSS_MS`, also from boot); at once in manual mode | `SAT_LINK_LOSS_ACTION` 3 (default): `A0`, heater 0 + fan on for 60 s, then `F0`, `L`; `lls` reports it |

## Troubleshooting: BLE reconnect

**Every reconnect fails after a satellite reset: car btmon shows LTK Request + Reply, then
Encryption Change "MIC Failure (0x3d)"; the satellite logs `pairing/encryption failed (err
520)`.** The two sides hold different keys for the same bond (the car replies with its LTK,
the satellite encrypts with another; the car drops the link, which the satellite sees as a
supervision timeout, 520 = 0x208). Cause found in NimBLE-Arduino 2.5.2: its NVS bond store
mirrors changes to flash by comparing entry *counts*, so a pairing that re-keys a peer it
already has an entry for (same count) updates RAM only; the link works until the next
reset restores the old key. Since 0.4.1:

- after each secured connection the satellite checks that the key in use is in NVS and
  re-writes the entry if not (log `bond …: the key in use is not in NVS … re-persisting`);
- after `SAT_BOND_HEAL_FAILS` (2) encryption failures in a row with a stored bond it deletes
  that bond (log `bond with … looks stale: deleting it`) and the next attempt pairs afresh;
- at boot it keeps only the provisioned car's bond (`deleting bond … (more than one bond …)`),
  and after a successful pairing only the car's.

Re-pairing needs the car to accept a new bond: its pairing window, or prius-bled's automatic
re-pair grant (car repo docs/SATELLITES.md, "Bond self-heal"), which opens for an enrolled
satellite after the same failures. Manual fallback on the car: `bluetoothctl remove
<satellite address>` and open the pairing window.

**`rst` is `wdt@<step>`.** The satellite was blocked in that BLE step for 30 s although the
step guard should have aborted it after 10–19 s: the BLE controller or host stopped
answering. Report it with the serial log; the guard's `BLE step '…' stuck` line shows
whether it acted. `wdt@loop` means the main loop hung outside the BLE steps (or the keeper
task did).

## Power

The satellite does not use Wi-Fi, runs the CPU at 80 MHz, uses a 400–500 ms connection
interval (15–30 ms bursts of 5 s around car traffic) and 0 dBm transmit power, and scans
less often when the car is away. The stock
Arduino-ESP32 libraries are built without power management, so the chip does not light-sleep.
The current budget, estimates for a light-sleep build, and the LDO choice are in
[docs/power.md](docs/power.md). All figures are estimates until measured.

## Layout

```
prius_airmate_satellite/
  prius_airmate_satellite.ino   app: telemetry, commands, link-loss policy, power setup
  config.h                      pins, ids, timings, policies
  airmate.h                     board UART client (command queue, heartbeat, keeper task)
  protocol.h                    pure logic: status line parser, car command → board commands,
                                status payload builder, car command queue
  ble_link.h                    BLE link + Ed25519 auth (from the car repo's reference satellite)
  provision.example.h           placeholder keys (the real provision.h is git-ignored)
manifest/airmate.v1.json        car-side UI manifest (metrics, history, controls)
manifest/schema.json            JSON Schema for satellite UI manifests
tools/blob2header.py            prius-satkey blob → provision.h (from the reference satellite)
tests/host_test.cpp             host test of protocol.h: parser, command plans, status size, command queue
docs/power.md                   current budget, LDO
docs/car-integration.md         car-side changes needed to show/control the heater
docs/manifest.md                UI manifest format and versioning
```

## Licence

MIT, see [LICENSE](LICENSE). `ble_link.h`, `provision.example.h` and `tools/blob2header.py`
are adapted from the MIT-licensed reference satellite in
[cyberpank-prius-gen2-computer](https://github.com/PiotrTopa/cyberpank-prius-gen2-computer)
(`satellites/esp32s3-ble/`).
