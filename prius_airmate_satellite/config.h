// prius-airmate-satellite: build-time configuration.
// Every value can be overridden with -D… (arduino-cli --build-property
// "compiler.cpp.extra_flags=-DNAME=VALUE").
#pragma once

// ─── BLE role ────────────────────────────────────────────────────────────────
// 0 = scanner satellite (default; the car advertises, this board connects, works
//     with the ignition off), 1 = beacon satellite (this board advertises; the
//     car connects only while ACC is on or a pairing window is open).
// See the car repo docs/SATELLITES.md §4 "BLE roles".
#ifndef SAT_MODE_BEACON
#define SAT_MODE_BEACON 0
#endif
#ifndef SAT_ACTIVE_SCAN        // 1 = active scan (needed only to match the PRIUS name)
#define SAT_ACTIVE_SCAN 0
#endif

// ─── pins (ESP32-C6 SuperMini) ──────────────────────────────────────────────
#ifndef SAT_PIN_UART_RX        // from board TX (P4), via 1 k, 2.2 k to GND
#define SAT_PIN_UART_RX 4
#endif
#ifndef SAT_PIN_UART_TX        // to board RX (P4), via 1 k
#define SAT_PIN_UART_TX 5
#endif
#ifndef SAT_PIN_VIN            // supply divider 100 k / 5.1 k
#define SAT_PIN_VIN 1
#endif
#ifndef SAT_VIN_FACTOR         // V_in = V_pin × factor (calibrated: 24.31 V)
#define SAT_VIN_FACTOR 20.36f
#endif
// Status LED. Off by default: it costs current. -DSAT_LED_PIN=8 -DSAT_LED_RGB=1
// uses the SuperMini's WS2812 for bench work.
#ifndef SAT_LED_PIN
#define SAT_LED_PIN -1
#endif
#ifndef SAT_LED_RGB
#define SAT_LED_RGB 0
#endif
#ifndef SAT_LOG                // 1 = log to USB CDC (harmless without a host)
#define SAT_LOG 1
#endif

// ─── board UART ─────────────────────────────────────────────────────────────
#define SAT_BOARD_BAUD 115200
#ifndef SAT_HEARTBEAT_MS       // `?` at least this often (board health check trips at 30 s)
#define SAT_HEARTBEAT_MS 5000
#endif
#ifndef SAT_MANUAL_HEARTBEAT_MS  // in manual mode (board heater watchdog trips at 3 s)
#define SAT_MANUAL_HEARTBEAT_MS 1500
#endif
#ifndef SAT_MANUAL_RECHECK_MS  // board in manual mode without a car request → `L`, at most this often
#define SAT_MANUAL_RECHECK_MS 2000
#endif
#ifndef SAT_BOARD_REPLY_MS     // OK/ERR expected within this time
#define SAT_BOARD_REPLY_MS 300
#endif
#ifndef SAT_BOARD_STALE_MS     // no valid S line for this long → board reported missing
#define SAT_BOARD_STALE_MS 12000
#endif
#ifndef SAT_UART_LISTEN_MS     // light-sleep builds only: stay awake this long after a reply
#define SAT_UART_LISTEN_MS 40
#endif
// Set-point range accepted from the car (°C). Matches the openairmate board
// firmware range (CFG_SP_MIN_T10 / CFG_SP_MAX_T10); the board re-checks it.
#ifndef SAT_SP_MIN_C
#define SAT_SP_MIN_C (-5.0f)
#endif
#ifndef SAT_SP_MAX_C
#define SAT_SP_MAX_C 40.0f
#endif

// ─── car link loss policy ───────────────────────────────────────────────────
// What to do when no authenticated car link has existed for SAT_LINK_LOSS_MS
// (counted from boot too). Fires once per loss; local button presses on the
// board afterwards are never overridden. The USB output is left alone except
// by action 2.
//   0 = nothing: the board thermostat keeps running at its last set-point
//   1 = send A0 (thermostat off)
//   2 = send A0 and P0 (thermostat off, USB output off)
//   3 = cooldown (default): A0, then manual mode with heater 0 and the PTC fan
//       on (H0, F1) for SAT_COOLDOWN_MS, then F0 and L (board thermostat mode,
//       thermostat off). A car link during the cooldown aborts it (F0, L).
//       A car link lost while the car held the board in manual mode starts the
//       cooldown at once.
// With 0..2, a car link lost in manual mode is answered with L at once.
#ifndef SAT_LINK_LOSS_ACTION
#define SAT_LINK_LOSS_ACTION 3
#endif
#ifndef SAT_CAR_SILENCE_MS     // car application heartbeat: no car message (the backend pings every 5 s)
#define SAT_CAR_SILENCE_MS 15000UL  // for this long on a connected link = car software gone -> treated as
#endif                              // link lost and the link is dropped (0 = radio link only)
#ifndef SAT_LINK_LOSS_MS       // grace that rides out reconnect blips
#define SAT_LINK_LOSS_MS 10000UL
#endif
#ifndef SAT_COOLDOWN_MS
#define SAT_COOLDOWN_MS 60000UL
#endif

// ─── satellite watchdog ─────────────────────────────────────────────────────
// Task watchdog (reset) on the main loop and keeper tasks; above the longest
// legitimate block (scan burst 5 s, connect sequence up to ~20 s, fed between
// its steps).
#ifndef SAT_WDT_MS
#define SAT_WDT_MS 30000
#endif
// BLE step guard (ble_link.h): a blocking BLE step (MTU exchange, pairing /
// encryption, discovery, subscribe, a write with response) that has not
// finished after SAT_BLE_STEP_MS is aborted by dropping the link; connect is
// cancelled after SAT_CONNECT_TIMEOUT_MS + 4 s, a scan stopped after
// SAT_SCAN_MS + 4 s. All well under SAT_WDT_MS, which stays as the safety net.
#ifndef SAT_BLE_STEP_MS
#define SAT_BLE_STEP_MS 10000
#endif
#ifndef SAT_CONNECT_TIMEOUT_MS   // > the car's 10.24 s advertising interval with ACC off
#define SAT_CONNECT_TIMEOUT_MS 15000
#endif
// Encryption failures with the stored bond in a row before the satellite
// deletes the bond and pairs afresh (a stale LTK shows up as the car dropping
// the link with a MIC failure, seen here as err 520).
#ifndef SAT_BOND_HEAL_FAILS
#define SAT_BOND_HEAL_FAILS 2
#endif
// The keeper heart-beats the board for a stalled loop only while the loop has
// shown progress within this time; after that the board's 30 s health check
// takes over.
#ifndef SAT_LOOP_ALIVE_MS
#define SAT_LOOP_ALIVE_MS 25000
#endif

// ─── telemetry to the car ───────────────────────────────────────────────────
#ifndef SAT_STATUS_MS          // periodic status
#define SAT_STATUS_MS 30000
#endif
#ifndef SAT_STATUS_MIN_MS      // on-change status, at most this often
#define SAT_STATUS_MIN_MS 2000
#endif
#ifndef SAT_STATUS_DT10        // temperature change (°C×10) that counts as a change
#define SAT_STATUS_DT10 3
#endif
// Upper bound for one status line including the envelope and "\n": it must fit
// one BLE write at MTU 247 (244 bytes). Session-once keys that do not fit are
// sent in the next status (protocol.h buildStatus).
#ifndef SAT_STATUS_MAX_BYTES
#define SAT_STATUS_MAX_BYTES 240
#endif
// Car commands that may wait while an earlier one is with the board; they run
// in arrival order. Only a command beyond these is refused with ack `busy`.
#ifndef SAT_CMD_QUEUE
#define SAT_CMD_QUEUE 4
#endif

// ─── power ──────────────────────────────────────────────────────────────────
#ifndef SAT_CPU_MHZ            // 80 = lowest clock the BLE controller runs with
#define SAT_CPU_MHZ 80
#endif
#ifndef SAT_LIGHT_SLEEP        // used only when the core libs have CONFIG_PM_ENABLE (see docs/power.md)
#define SAT_LIGHT_SLEEP 1
#endif
#ifndef SAT_BLE_TX_DBM         // car phone is a few metres away
#define SAT_BLE_TX_DBM 0
#endif
#ifndef SAT_LOOP_MS            // main loop period (FreeRTOS idle = WFI in between)
#define SAT_LOOP_MS 10
#endif

// Scanner mode: scan burst / period (car advertises every 10 s with ACC off,
// 1 s with ACC on). Same values as the verified reference satellite.
#ifndef SAT_SCAN_MS
#define SAT_SCAN_MS 5000
#endif
#ifndef SAT_SCAN_PERIOD_MS
#define SAT_SCAN_PERIOD_MS 15000
#endif
// After this many empty bursts in a row (20 × 15 s = 5 min) scan once per
// SAT_SCAN_PERIOD_SLOW_MS instead (car computer off or out of range).
#ifndef SAT_SCAN_SLOW_AFTER
#define SAT_SCAN_SLOW_AFTER 20
#endif
#ifndef SAT_SCAN_PERIOD_SLOW_MS
#define SAT_SCAN_PERIOD_SLOW_MS 60000
#endif
// Connection interval once authenticated (units of 1.25 ms). Setup and the
// auth handshake run at 30–50 ms; afterwards the link drops to 400–500 ms
// (outside bursts, see SAT_BURST_*).
// Supervision timeout in units of 10 ms (must exceed 2 × max interval).
#ifndef SAT_CONN_MIN
#define SAT_CONN_MIN 320
#endif
#ifndef SAT_CONN_MAX
#define SAT_CONN_MAX 400
#endif
#ifndef SAT_CONN_TIMEOUT
#define SAT_CONN_TIMEOUT 600
#endif
// Burst: after any car RX, a queued car command or a board button press the
// link runs at SAT_BURST_MIN..MAX (units of 1.25 ms, slave latency 0) for
// SAT_BURST_MS, extended by each new trigger, then drops back to
// SAT_CONN_MIN..MAX. A burst also covers the first SAT_BURST_MS after auth
// (commands the car queued during the link gap). 0 disables bursts.
// The new interval takes effect at the controller's update instant, typically
// 6+ events after the request (~3 s at 450 ms): it speeds up follow-up commands;
// the first one is helped by SAT_WRITE_NO_RSP.
#ifndef SAT_BURST_MS
#define SAT_BURST_MS 5000
#endif
#ifndef SAT_BURST_MIN
#define SAT_BURST_MIN 12            // 15 ms
#endif
#ifndef SAT_BURST_MAX
#define SAT_BURST_MAX 24            // 30 ms
#endif
// Scanner mode: after auth, send payloads to the car as ATT Write Commands
// (no response) instead of Write Requests, so a status and its ack leave in one
// connection event instead of one write per 1–2 intervals. The link is
// encrypted by then (the car's RX characteristic is encrypt-write and supports
// write-without-response); the link layer still acknowledges and retransmits
// every packet. A Write Command the stack cannot buffer falls back to a Write
// Request. Setup and the auth handshake always use Write Requests. 0 = always
// Write Requests (the reference satellite's behaviour).
#ifndef SAT_WRITE_NO_RSP
#define SAT_WRITE_NO_RSP 1
#endif
// Beacon mode: advertising interval (units of 0.625 ms), 1 s as the reference.
#ifndef SAT_ADV_MIN
#define SAT_ADV_MIN 1600
#endif
#ifndef SAT_ADV_MAX
#define SAT_ADV_MAX 1760
#endif

#define FW_VER "airmate-sat-0.4.1"
// Car-side UI manifest this firmware's telemetry and commands match
// (manifest/airmate.v1.json); sent once per session as `ui`.
#define SAT_UI_MANIFEST "airmate@1"
