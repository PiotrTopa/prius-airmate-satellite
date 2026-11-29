// UART client for the openairmate board firmware (protocol:
// https://github.com/PiotrTopa/openairmate). Supervisor commands T / A / L / P / ?
// leave the board's thermostat in charge; the manual commands H / F / D / B are
// sent only on a car request and while the car link holds (see the .ino).
//
// Commands go out one at a time; each waits for OK / ERR (SAT_BOARD_REPLY_MS).
// Commands from one car request share a group; the group completes once every
// member is answered and then calls appGroupDone().
#pragma once

#include <Arduino.h>
#include "protocol.h"
#if CONFIG_PM_ENABLE
#include <esp_pm.h>
#endif

static BoardStatus bs;
static char boardFw[24] = "";
static HardwareSerial& BoardUart = Serial1;

static void appGroupDone(int group, bool ok, const char* err);  // defined in the .ino
static void appHeartbeatCmd(char* out, size_t n);               // defined in the .ino
static bool carLinkLost();                                       // ble_link.h

// Manual hold: set by the app while it keeps the board in manual mode. The
// heartbeat then runs every SAT_MANUAL_HEARTBEAT_MS (board heater watchdog: 3 s).
static volatile bool manualHold = false;
// Cooldown hold: the satellite's own manual mode for the link-loss cooldown
// (heater 0, fan on); same fast heartbeat.
static volatile bool coolHold = false;
static inline bool fastHeartbeat() { return manualHold || coolHold; }

// Button events (K lines and the S line's k field), cleared by each car status.
static volatile uint8_t btnEvents = 0;
static uint32_t btnAt = 0;      // millis() of the first unsent event, 0 = none

// ─── command queue / groups ─────────────────────────────────────────────────
struct BoardCmd { char txt[12]; int8_t group; };
static const uint8_t QCAP = 12;
static BoardCmd q[QCAP];
static uint8_t qHead = 0, qLen = 0;
static bool inFlight = false;
static BoardCmd cur;
static uint32_t curSentAt = 0, lastReplyAt = 0;
static volatile uint32_t lastCmdAt = 0;   // also written by the keeper task
static volatile uint32_t lastPollAt = 0;
static SemaphoreHandle_t uartMtx;          // serialises UART writes (loop vs keeper)
static uint32_t boardErrs = 0;  // ERR/timeouts since boot

struct Group { bool used; uint8_t remaining; bool ok; const char* err; };
static const uint8_t NGROUP = 4;
static Group groups[NGROUP];

static int groupOpen() {
  for (int i = 0; i < NGROUP; i++)
    if (!groups[i].used) { groups[i] = {true, 0, true, nullptr}; return i; }
  return -1;
}
static uint8_t queueFree() { return QCAP - qLen; }

static bool boardEnqueue(const char* txt, int group = -1) {
  if (qLen >= QCAP) return false;
  BoardCmd& c = q[(qHead + qLen) % QCAP];
  strlcpy(c.txt, txt, sizeof c.txt);
  c.group = group;
  qLen++;
  if (group >= 0) groups[group].remaining++;
  return true;
}

// Urgent command ahead of everything queued (no group).
static bool boardEnqueueFront(const char* txt) {
  if (qLen >= QCAP) return false;
  qHead = (qHead + QCAP - 1) % QCAP;
  strlcpy(q[qHead].txt, txt, sizeof q[qHead].txt);
  q[qHead].group = -1;
  qLen++;
  return true;
}

static void groupMemberDone(int g, bool ok, const char* err) {
  if (g < 0 || g >= NGROUP || !groups[g].used) return;
  if (!ok && groups[g].ok) { groups[g].ok = false; groups[g].err = err; }
  if (groups[g].remaining) groups[g].remaining--;
  if (!groups[g].remaining) {
    Group done = groups[g];
    groups[g].used = false;
    appGroupDone(g, done.ok, done.err);
  }
}

// Drop every queued (not yet sent) command; their groups complete with an error.
static void boardFlush() {
  while (qLen) {
    BoardCmd c = q[qHead];
    qHead = (qHead + 1) % QCAP;
    qLen--;
    groupMemberDone(c.group, false, "link lost");
  }
}

// ─── light-sleep lock (only when the core libs have power management) ───────
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t uartLock = nullptr;
static bool uartLockHeld = false;
static void uartAwake(bool on) {
  if (!uartLock || on == uartLockHeld) return;
  if (on) esp_pm_lock_acquire(uartLock); else esp_pm_lock_release(uartLock);
  uartLockHeld = on;
}
#else
static inline void uartAwake(bool) {}
#endif

// ─── parsing ────────────────────────────────────────────────────────────────
static bool parseStatus(char* line) {
  BoardStatus n = bs;
  if (!parseStatusLine(line, n)) return false;   // a fragment (e.g. after light sleep): ignore
  n.at = millis();
  bs = n;
  if (n.k) { btnEvents |= n.k; if (!btnAt) btnAt = millis() | 1; }
  return true;
}

static void finishCurrent(bool ok, const char* err) {
  if (!inFlight) return;
  inFlight = false;
  lastReplyAt = millis();
  if (!ok) { boardErrs++; logf("board: '%s' -> %s", cur.txt, err); }
  groupMemberDone(cur.group, ok, err);
}

static void boardLine(char* line) {
  if (line[0] == 'S' && line[1] == ' ') { parseStatus(line); return; }
  if (!strcmp(line, "OK"))  { finishCurrent(true, nullptr); return; }
  if (!strcmp(line, "ERR")) { finishCurrent(false, "board ERR"); return; }
  if (line[0] == 'I' && line[1] == ' ') {          // "I airmate fw 1.0"
    strlcpy(boardFw, line + 2, sizeof boardFw);
    logf("board banner: %s", line);
    return;
  }
  int k = parseButtonLine(line);
  if (k) {                                         // "K4": a button press, reported at once
    btnEvents |= k;
    if (!btnAt) btnAt = millis() | 1;
    return;
  }
}

static void uartWriteLine(const char* txt) {
  uartAwake(true);
  xSemaphoreTake(uartMtx, portMAX_DELAY);
  BoardUart.print(txt);
  BoardUart.print('\n');
  xSemaphoreGive(uartMtx);
}

// Keeper: the BLE scan burst (5 s), the connect sequence (up to ~20 s) and BLE
// writes at the long connection interval (~0.5 s each) block the main loop.
// While the loop is stalled this task talks to the board itself:
//  - car manual hold and the car link is gone → `H0` once, then silence (manual
//    heat never outlives the link),
//  - manual / cooldown hold → `?` every SAT_MANUAL_HEARTBEAT_MS (heater watchdog 3 s),
//  - otherwise `?` every SAT_HEARTBEAT_MS (health check 30 s).
// The heartbeats are sent only while the loop has shown progress (satAlive())
// within SAT_LOOP_ALIVE_MS: a hung loop must not be masked, so the board's own
// health check switches it off and the task watchdog resets the ESP.
// Its OK reply arrives with nothing in flight and is ignored by the loop.
static void keeperTask(void*) {
  esp_task_wdt_add(nullptr);
  bool cut = false;               // H0 already sent for this stall
  for (;;) {
    bool fast = fastHeartbeat();
    vTaskDelay(pdMS_TO_TICKS(fast ? 250 : 1000));
    esp_task_wdt_reset();
    uint32_t now = millis();
    if (now - lastPollAt < (fast ? 500u : 4000u)) { cut = false; continue; }
    if (manualHold && carLinkLost()) {
      // Car manual mode and the link is gone: heater request 0 now, no more
      // heartbeats. The loop finishes the job (L or cooldown) when it resumes;
      // if it never does, the board drops to its thermostat (off) after 10 s.
      if (!cut) { uartWriteLine("H0"); lastCmdAt = now; cut = true; }
      continue;
    }
    if (now - loopAliveAt >= SAT_LOOP_ALIVE_MS) continue;   // loop hung: stay silent
    if (now - lastCmdAt < (fast ? SAT_MANUAL_HEARTBEAT_MS : SAT_HEARTBEAT_MS)) continue;
    uartWriteLine("?");
    lastCmdAt = now;
  }
}

// ─── public ─────────────────────────────────────────────────────────────────
static void boardBegin() {
  BoardUart.setRxBufferSize(512);
  BoardUart.begin(SAT_BOARD_BAUD, SERIAL_8N1, SAT_PIN_UART_RX, SAT_PIN_UART_TX);
  analogSetPinAttenuation(SAT_PIN_VIN, ADC_11db);
#if CONFIG_PM_ENABLE
  esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "board-uart", &uartLock);
#endif
  uartMtx = xSemaphoreCreateMutex();
  lastPollAt = millis();
  xTaskCreate(keeperTask, "airmate-keeper", 2048, nullptr, 1, nullptr);
}

static bool boardFresh() { return bs.valid && millis() - bs.at < SAT_BOARD_STALE_MS; }

static float readVin() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(SAT_PIN_VIN);
  return (mv / 8) * SAT_VIN_FACTOR / 1000.0f;
}

// Call often: reads the UART, handles reply timeouts, sends the next command
// and the heartbeat.
static void boardPoll() {
  static char buf[64];
  static size_t len = 0;
  static bool overflow = false;
  while (BoardUart.available()) {
    char c = (char)BoardUart.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = 0;
      if (!overflow && len) boardLine(buf);
      len = 0;
      overflow = false;
    } else if (len < sizeof buf - 1) {
      buf[len++] = c;
    } else {
      overflow = true;
    }
  }
  uint32_t now = millis();
  lastPollAt = now;
  if (inFlight && now - curSentAt >= SAT_BOARD_REPLY_MS) finishCurrent(false, "board timeout");
  if (!inFlight && !qLen && now - lastCmdAt >= (fastHeartbeat() ? SAT_MANUAL_HEARTBEAT_MS : SAT_HEARTBEAT_MS)) {
    char hb[12];
    appHeartbeatCmd(hb, sizeof hb);
    boardEnqueue(hb);
  }
  if (!inFlight && qLen) {
    cur = q[qHead];
    qHead = (qHead + 1) % QCAP;
    qLen--;
    uartWriteLine(cur.txt);
    inFlight = true;
    curSentAt = now;
    lastCmdAt = now;
  }
  // Light-sleep builds: stay awake while a command is out and briefly after
  // the reply (the `?` reply is the S line followed by OK).
  if (!inFlight && !qLen && now - lastReplyAt >= SAT_UART_LISTEN_MS) uartAwake(false);
}
