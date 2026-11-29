# Power

**Every number on this page is an estimate.** They come from ESP32-C6 datasheet figures and
typical SuperMini parts. None has been measured on this hardware yet. Measure before you
size anything tightly: put a shunt or a USB power meter in the 5 V feed and record idle,
scanning and linked phases.

## What the firmware does about power

| Measure | Where |
|---|---|
| Wi-Fi never started (the sketch has no Wi-Fi code) | |
| CPU at 80 MHz, the lowest clock that BLE allows | `SAT_CPU_MHZ` |
| Main loop wakes every 10 ms; the FreeRTOS idle task executes WFI in between | `SAT_LOOP_MS` |
| BLE TX power 0 dBm (the car phone is a few metres away) | `SAT_BLE_TX_DBM` |
| Connection interval 400–500 ms after auth (30–50 ms during setup, the handshake and the first 5 s after auth) | `SAT_CONN_MIN/MAX` |
| 15–30 ms bursts only around car traffic: 5 s after a car message, a queued command or a board button press (see below) | `SAT_BURST_*` |
| Scanner: 5 s passive burst every 15 s; after 5 min without the car, one burst per 60 s | `SAT_SCAN_*` |
| LED off; logging only over USB CDC | `SAT_LED_PIN`, `SAT_LOG` |
| Board UART is polled with `?` every 5 s. In a light-sleep build the UART is awake only around commands, and the 250 ms status stream is ignored in between | `airmate.h` |
| Light sleep through `esp_pm_configure()` plus a no-light-sleep lock around UART exchanges | compiled only with `CONFIG_PM_ENABLE` |

### Light sleep: not available with the stock core libraries

The precompiled Arduino-ESP32 3.3.12 libraries for the ESP32-C6
(`~/.arduino15/packages/esp32/tools/esp32c6-libs/3.3.12/sdkconfig`) are built with:

```
# CONFIG_PM_ENABLE is not set
# CONFIG_BT_LE_SLEEP_ENABLE is not set
CONFIG_BT_LE_LP_CLK_SRC_MAIN_XTAL=y
```

That rules out automatic light sleep. Calling light sleep by hand while the BLE controller is
running would break the link, because the controller cannot sleep. So with the stock core the
chip spends its idle time in WFI at 80 MHz ("modem-sleep" class), and the BLE radio is powered
only during radio events.

The firmware is ready for light sleep. To use it, rebuild the core libraries with
[esp32-arduino-lib-builder](https://github.com/espressif/esp32-arduino-lib-builder) and set
`CONFIG_PM_ENABLE=y`, `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y` and `CONFIG_BT_LE_SLEEP_ENABLE=y`.
The `#if CONFIG_PM_ENABLE` code then enables light sleep and holds the CPU awake only for
UART exchanges. The SuperMini has no 32 kHz crystal, so the BLE sleep clock stays on the main
crystal. The USB CDC console stops while the chip sleeps. None of this has been tried.

## Current budget (3.3 V rail, estimates)

| State | Estimate | Notes |
|---|---|---|
| Boot, BLE init and RF calibration | up to ~100–150 mA for a few ms | the peak the supply must cover |
| Radio on (scan RX, or TX at 0 dBm) | ~60–100 mA total | datasheet-class figure for the whole chip |
| CPU idle in WFI at 80 MHz, radio off | ~15–22 mA | the floor with the stock libraries |
| SuperMini extras | ~1–3 mA | red power LED (remove it to save this), WS2812 quiescent current (~0.5–1 mA even when dark), ME6211 regulator Iq |
| Supply divider on GPIO1 | 0.23 mA from 24 V | |

Averages:

| Phase | Duty | Average (stock libs) |
|---|---|---|
| **Linked to the car** (the normal state, ignition on or off) | radio ~2–3 ms per 450 ms event (~0.6 %) | **~18–25 mA** |
| Car not found, first 5 min (5 s scan every 15 s) | 33 % RX | ~35–45 mA |
| Car not found, after that (5 s every 60 s) | 8 % RX | ~22–30 mA |
| With light sleep (custom libraries, linked) | | ~1–4 mA (rough guess; unverified) |

With the stock libraries the idle floor of the CPU dominates. The BLE settings matter only
while scanning.

### Cost of the fast-interval bursts

An empty connection event keeps the radio on for roughly 1 ms (wake-up and ramp, an empty
packet each way). At about 40–80 mA above the WFI floor that is roughly 0.04–0.08 mA·s per
event.

| Interval | Events per second | Extra current while it lasts |
|---|---|---|
| 400–500 ms (idle) | ~2.2 | ~0.1–0.2 mA (already in the linked figure above) |
| 15–30 ms (burst) | ~33–67 | **~+1.5–5 mA** |

The burst lasts `SAT_BURST_MS` (5 s) after the last trigger: a car message, a queued car
command or a board button press. Periodic and temperature-change statuses do not start a
burst, and the car sends no keep-alive pings over BLE. The average extra current therefore
follows how often someone uses the heater:

| Use | Burst duty | Average extra (stock libs) |
|---|---|---|
| a few commands per hour | < 1 % | < 0.05 mA |
| one command per minute | ~8 % | ~0.1–0.4 mA |
| a command at least every 5 s (worst case) | 100 % | ~1.5–5 mA (about +6–25 % on ~18–25 mA) |

Each reconnect adds 5 s at the 30–50 ms setup interval (~+1–2.5 mA for those 5 s).
With light sleep (custom libraries) the floor is far lower, so a burst would weigh more
there: about +2–6 mA while it runs. Set `-DSAT_BURST_MS=0` to keep the long interval at all
times; commands then take one or two long intervals per write again.

Write Commands (`SAT_WRITE_NO_RSP`) do not add radio time: a status and its ack leave in one
connection event instead of three to six (three Write Requests, each answered one or two
events later).

Energy when parked: about 25 mA continuous is about 0.6 Ah per day from the supply rail.
A linear regulator draws its output current plus its own quiescent current from the input.
The satellite stays linked whenever the car computer advertises, including with ACC off, so
this load is continuous unless the satellite is powered only together with the heater.

## Regulator recommendation

The SuperMini already carries a 3.3 V LDO (ME6211 class, 500 mA, max input about 6 V) fed
from its 5V pin. The simplest robust option is a standard 5 V linear regulator in front of
that pin.

**Recommended: a 7805 in TO-220 (for example an L7805CV), or an L78M05 in DPAK on a copper
pour, feeding the SuperMini's 5V pin.**

- It handles the 24 V heater supply with margin (35 V max input) and the current peaks
  (500 mA–1.5 A rated).
- Dissipation is (V_in − 5 V) × I:

  | V_in | Linked, ~25 mA | Scanning, ~45 mA |
  |---|---|---|
  | 24.3 V (heater supply) | ~0.5 W | ~0.9 W |
  | 14.4 V (car 12 V rail, charging) | ~0.24 W | ~0.42 W |

  A TO-220 without a heatsink (about 50–65 °C/W) rises roughly 30–55 °C at these levels.
  That is acceptable, but use a small clip-on heatsink if it sits inside a warm enclosure.
- Fit 0.33 µF on the input and 0.1 µF on the output at the regulator, plus ≥ 100 µF bulk
  near the SuperMini 5V pin for the radio and boot peaks.
- On the car's 12 V rail, add reverse-polarity protection (a series diode) and a TVS against
  load dump.

Avoid these:

- **The board's own 5 V (P4 5V pin)**: it comes from the board's 78L05 (100 mA, small package,
  dropping from 24 V), which already supplies the board MCU.
- **78L05 / TO-92 or SOT-23 LDOs from 24 V**: ~0.5–0.9 W in a ~200 °C/W package overheats.
- **Low-Iq automotive LDOs rated 50 mA** (LM2936, TPS7A41 class): they do not cover the
  boot and RF peaks.
- **A single LDO from 24 V straight to 3.3 V**: it works thermally with a TO-220 part (~0.5 W
  linked), but nothing then filters the input for the ME6211. If you do it, feed the 3V3 pin
  and make sure nothing feeds the 5V pin.

If parked consumption matters more than simplicity, a small buck module (24→5 V, under 1 mA
quiescent) cuts input power by about 4× compared with any linear regulator from 24 V. The
user asked for an LDO, so the buck is only an alternative.
