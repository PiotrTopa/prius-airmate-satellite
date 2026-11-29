// UART client for the openairmate board firmware (protocol:
// https://github.com/PiotrTopa/openairmate). The satellite only uses the
// supervisor commands T / A / L / P / ? : it never takes manual control (H, F,
// D, B), so the board's own thermostat and safety limits stay in charge.
//
// Commands go out one at a time; each waits for OK / ERR (SAT_BOARD_REPLY_MS).
// Commands from one car request share a group; the group completes once every
// member is answered and then calls appGroupDone().
#pragma once

#include <Arduino.h>
#if CONFIG_PM_ENABLE
#include <esp_pm.h>
#endif

struct BoardStatus {
  bool valid = false;     // at least one S line parsed
  uint32_t at = 0;        // millis() of the last valid S line
  int t10 = 0;            // temperature °C×10
  int h = 0;              // heater duty %
  int f = 0;              // PTC fan 0/1
  int p = 0;              // purifier / USB output 0/1
  int s10 = 0;            // set-point °C×10
  int a = 0;              // thermostat 0/1
  char m = '?';           // L = board thermostat, R = manual (remote)
  uint32_t e = 0;         // error bits (hex on the wire)
};

static BoardStatus bs;
static char boardFw[24] = "";
static HardwareSerial& BoardUart = Serial1;

static void appGroupDone(int group, bool ok, const char* err);  // defined in the .ino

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
// "S t=215 n=1234 i=0 h=0 f=0 p=1 k=0 s=50 a=1 m=L e=0"
static bool parseStatus(char* line) {
  BoardStatus n = bs;
  uint16_t seen = 0;
  for (char* tok = strtok(line + 1, " "); tok; tok = strtok(nullptr, " ")) {
    char* eq = strchr(tok, '=');
    if (!eq || eq == tok || !eq[1]) return false;
    *eq = 0;
    const char* v = eq + 1;
    char* end;
    if (!strcmp(tok, "m")) { if (v[0] != 'L' && v[0] != 'R') return false; n.m = v[0]; seen |= 1 << 7; continue; }
    long x = strtol(v, &end, strcmp(tok, "e") ? 10 : 16);
    if (*end) return false;
    if      (!strcmp(tok, "t")) { n.t10 = x; seen |= 1 << 0; }
    else if (!strcmp(tok, "h")) { n.h = x;   seen |= 1 << 1; }
    else if (!strcmp(tok, "f")) { n.f = x;   seen |= 1 << 2; }
    else if (!strcmp(tok, "p")) { n.p = x;   seen |= 1 << 3; }
    else if (!strcmp(tok, "s")) { n.s10 = x; seen |= 1 << 4; }
    else if (!strcmp(tok, "a")) { n.a = x;   seen |= 1 << 5; }
    else if (!strcmp(tok, "e")) { n.e = x;   seen |= 1 << 6; }
    // n, i, k: not used
  }
  if (seen != 0xFF) return false;   // a fragment (e.g. after light sleep): ignore
  n.valid = true;
  n.at = millis();
  bs = n;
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
  // K<bit> button events and anything else: the next S line carries the effect.
}

// Keeper: the BLE scan burst (5 s) and the connect sequence (up to ~20 s) block
// the main loop. While the loop is stalled this task sends the `?` heartbeat
// itself so the board's 30 s health check never trips. Its OK reply arrives with
// nothing in flight and is ignored by the loop.
static void keeperTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint32_t now = millis();
    if (now - lastPollAt < 4000 || now - lastCmdAt < SAT_HEARTBEAT_MS) continue;
    uartAwake(true);
    xSemaphoreTake(uartMtx, portMAX_DELAY);
    BoardUart.print("?\n");
    xSemaphoreGive(uartMtx);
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
  if (!inFlight && !qLen && now - lastCmdAt >= SAT_HEARTBEAT_MS) boardEnqueue("?");
  if (!inFlight && qLen) {
    cur = q[qHead];
    qHead = (qHead + 1) % QCAP;
    qLen--;
    uartAwake(true);
    xSemaphoreTake(uartMtx, portMAX_DELAY);
    BoardUart.print(cur.txt);
    BoardUart.print('\n');
    xSemaphoreGive(uartMtx);
    inFlight = true;
    curSentAt = now;
    lastCmdAt = now;
  }
  // Light-sleep builds: stay awake while a command is out and briefly after
  // the reply (the `?` reply is the S line followed by OK).
  if (!inFlight && !qLen && now - lastReplyAt >= SAT_UART_LISTEN_MS) uartAwake(false);
}
