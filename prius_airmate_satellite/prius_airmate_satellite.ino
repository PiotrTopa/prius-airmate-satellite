// prius-airmate-satellite: ESP32-C6 BLE satellite that lets the Prius car
// computer supervise an Anycubic heater / air-purifier board running the
// openairmate firmware (https://github.com/PiotrTopa/openairmate).
//
//   car computer ──BLE (docs/SATELLITES.md, Ed25519 mutual auth)── this ESP32-C6
//   this ESP32-C6 ──UART 115200 (board P4)── openairmate board
//
// Telemetry and commands: README.md "Car protocol". Power: docs/power.md.
// SPDX-License-Identifier: MIT

#include <Arduino.h>
#include "config.h"

#if __has_include("provision.h")
#include "provision.h"
#else
#warning "provision.h missing: building with provision.example.h placeholders (car will refuse auth)"
#include "provision.example.h"
#endif

#include "protocol.h"
#include "ble_link.h"
#include "airmate.h"
#include <esp_task_wdt.h>

#if CONFIG_PM_ENABLE
#include <esp_pm.h>
#endif

// ─── manual mode state ──────────────────────────────────────────────────────
// manualHold (airmate.h): the satellite keeps the board in manual mode for the
// car. It is set when a manual command is queued and cleared by `local`/`auto`,
// by a lost car link (→ cooldown or `L` at once) and when the board is seen to have left
// manual mode by itself (its 10 s comm watchdog or 30 s health check).
static int manHeat = 0;                  // current manual heater request, %
static bool manualAcked = false;         // the last manual-entering group has completed
static uint32_t manualAckAt = 0;
static uint32_t lastLocalAt = 0;         // last `L` queued by the satellite itself

// Car commands waiting for the board (protocol.h CarQueue); one car group is
// with the board at a time (carGroup).
static CarQueue carQ;
static int carGroup = -1;

static void carQueueFlush(const char* why) {
  if (carQ.empty()) return;
  logf("dropping %u queued car command(s): %s", (unsigned)carQ.len, why);
  carQ.clear();                   // no acks: the link is gone, the next status tells the truth
}

static void leaveManual(const char* why, bool flush = false) {
  if (flush) { carQueueFlush(why); boardFlush(); }   // car commands still queued must not run after this
  manualHold = false;
  manualAcked = false;
  lastLocalAt = millis();
  logf("leaving manual mode: %s", why);
  boardEnqueueFront("L");
}

// ─── link-loss cooldown (SAT_LINK_LOSS_ACTION 3) ─────────────────────────────
// lls (status): outcome of the latest car link gap: "ok" (no action), "cooldown"
// (cooldown started, interrupted by the car's return), "off" (action completed).
static const char* lls = "ok";
static bool llFired = false;
static uint32_t coolSince = 0;

static void startCooldown(const char* why) {
  llFired = true;
  manualHold = false;
  manualAcked = false;
  coolHold = true;
  coolSince = millis();
  lls = "cooldown";
  carQueueFlush(why);             // car commands still queued must not run after this
  boardFlush();
  logf("cooldown (%s): A0, H0, F1 for %lu s", why, (unsigned long)(SAT_COOLDOWN_MS / 1000));
  boardEnqueueFront("F1");        // front, in reverse: A0, H0, F1 go out next
  boardEnqueueFront("H0");
  boardEnqueueFront("A0");
}

static void endCooldown(const char* why) {
  if (!coolHold) return;
  coolHold = false;
  lastLocalAt = millis();
  logf("cooldown %s: F0, L", why);
  boardEnqueue("F0");
  boardEnqueue("L");
}

// Heartbeat command (airmate.h). In manual mode it re-sends the heater request
// (restores it if the board's 3 s watchdog ever zeroed it during a stall);
// otherwise a plain `?`.
static void appHeartbeatCmd(char* out, size_t n) {
  if (manualHold && !carLinkLost() && bs.m == 'R' && manHeat > 0) snprintf(out, n, "H%d", manHeat);
  else strlcpy(out, "?", n);
}

// ─── car requests waiting for the board ────────────────────────────────────
static const char* groupCmd[NGROUP];
static bool groupManual[NGROUP];

static void appGroupDone(int group, bool ok, const char* err) {
  const char* cmd = groupCmd[group] ? groupCmd[group] : "?";
  groupCmd[group] = nullptr;
  if (group == carGroup) carGroup = -1;   // the next queued car command may start (carQueuePump)
  if (groupManual[group]) { groupManual[group] = false; manualAcked = true; manualAckAt = millis(); }
  if (carLinkLost()) return;    // link went away meanwhile: the next status tells the truth
  sendStatus();                 // the group ends with `?`, so the status is fresh
  sendAck(cmd, ok, err);
}

// Queue `cmds` (the last one should be "?") as one group acked as `name`.
static bool queueGroup(const char* name, const char (*cmds)[12], uint8_t n, bool manual) {
  if (queueFree() < n) return false;
  int g = groupOpen();
  if (g < 0) return false;
  groupCmd[g] = name;
  groupManual[g] = manual;
  groups[g].remaining = 1;      // guard: no completion while enqueuing
  for (uint8_t i = 0; i < n; i++) boardEnqueue(cmds[i], g);
  carGroup = g;
  groupMemberDone(g, true, nullptr);
  return true;
}

// ─── reset reason ───────────────────────────────────────────────────────────
static const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power";
    case ESP_RST_EXT:      return "ext";
    case ESP_RST_SW:       return "sw";
    case ESP_RST_PANIC:    return "panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "wdt";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_DEEPSLEEP:return "sleep";
    default:               return "other";
  }
}

// Reset reason for the status, with the BLE step the previous run was in when
// it ended by watchdog or panic ("wdt@secure"; ble_link.h stepSet()).
static const char* resetInfo() {
  static char buf[24];
  const char* r = resetReason();
  const char* step = prevStepName();
  if (step && (!strcmp(r, "wdt") || !strcmp(r, "panic"))) snprintf(buf, sizeof buf, "%s@%s", r, step);
  else strlcpy(buf, r, sizeof buf);
  return buf;
}

// Session-once status keys still to send (protocol.h ONCE_*): all of them at
// each auth, `bfw` again when the board banner changes.
static uint8_t oncePending = 0;

// ─── hooks for ble_link.h ───────────────────────────────────────────────────
static void appFillStatus(JsonDocument& p) {
  static char bfwSent[sizeof boardFw] = "";
  if (strcmp(bfwSent, boardFw)) { strlcpy(bfwSent, boardFw, sizeof bfwSent); oncePending |= ONCE_BFW; }
  StatusIn in;
  in.fresh = boardFresh();
  in.bs = &bs;
  in.upS = millis() / 1000;
  in.ageS = (millis() - bs.at) / 1000;
  in.man = manualHold;
  in.btn = btnEvents;
  btnEvents = 0;
  btnAt = 0;
  in.vin = roundf(readVin() * 10) / 10.0f;
  in.lls = lls;
  StatusOnce once;
  once.ver = FW_VER;
  once.llp = SAT_LINK_LOSS_ACTION;
  once.bfw = boardFw;
  once.rst = resetInfo();
  once.ui = SAT_UI_MANIFEST;
  oncePending = buildStatus(p, satId, in, once, oncePending);
}

// Starts the oldest queued car command once the board holds no car group.
// It is planned now, against the manual state the earlier commands left.
static void carQueuePump() {
  if (carQ.empty()) return;
  if (carLinkLost()) { carQueueFlush("car link lost"); return; }
  if (carGroup >= 0) return;
  const CarReq& req = carQ.front();
  const char* name = req.name;
  JsonDocument doc;
  deserializeJson(doc, req.body);
  CmdPlan plan;
  const char* err;
  PlanResult r = planCommand(name, doc.as<JsonObjectConst>(), manualHold, plan, &err);
  if (r != PLAN_OK) {             // cannot happen (validated on arrival; validation is state-free)
    carQ.pop();
    sendAck(name, false, err ? err : "unknown command");
    return;
  }
  if (!queueGroup(name, plan.cmd, plan.n, plan.manual > 0)) return;   // board queue full: next pass
  carQ.pop();
  if (plan.manual > 0) {
    manualHold = true;
    manualAcked = false;
    if (plan.heat >= 0) manHeat = plan.heat;
  } else if (plan.manual < 0) {
    manualHold = false;
    manualAcked = false;
    lastLocalAt = millis();
  }
  char logline[64] = "";
  for (uint8_t i = 0; i + 1 < plan.n; i++) { strlcat(logline, " ", sizeof logline); strlcat(logline, plan.cmd[i], sizeof logline); }
  logf("car %s:%s%s", name, logline, carQ.empty() ? "" : " (more queued)");
}

// Validates a car command and queues it; it runs after the ones before it.
// `busy` only when SAT_CMD_QUEUE commands are already waiting.
static bool appHandleCommand(const char* a, JsonObject d) {
  CmdPlan plan;
  const char* err;
  PlanResult r = planCommand(a, d, manualHold, plan, &err);
  if (r == PLAN_UNKNOWN) return false;
  if (r == PLAN_ERR) { sendAck(a, false, err); return true; }
  const char* name = !strcmp(a, "status") ? "status" : !strcmp(a, "local") ? "local" : !strcmp(a, "auto") ? "auto" :
                     !strcmp(a, "set") ? "set" : !strcmp(a, "manual") ? "manual" : "display";
  if (!carQ.push(name, d, &err)) { sendAck(a, false, err); return true; }
  carQueuePump();                 // starts at once when nothing is ahead of it
  return true;
}

// Runs before any car command of the new session is handled, so the cooldown's
// F0 / L are queued ahead of the car's commands.
static void appOnAuthenticated() {
  oncePending = ONCE_ALL;
  endCooldown("aborted, car link back");
}

// ─── telemetry on change ────────────────────────────────────────────────────
static void statusOnChange() {
  static bool lastFresh = false, lastMan = false;
  static BoardStatus last;
  if (!authenticated) { lastFresh = false; last.valid = false; btnEvents = 0; btnAt = 0; return; }
  // Button press: report it once the board's next S line (250 ms) carries the effect.
  if (btnAt) linkBurst();         // someone is at the board: the car may answer
  if (btnAt && millis() - btnAt >= 300) { sendStatus(); lastFresh = boardFresh(); last = bs; lastMan = manualHold; return; }
  bool fresh = boardFresh();
  bool changed = fresh != lastFresh || manualHold != lastMan;
  if (bs.valid && fresh) {
    changed |= !last.valid || bs.h != last.h || bs.f != last.f || bs.p != last.p || bs.s10 != last.s10 ||
               bs.a != last.a || bs.m != last.m || bs.e != last.e || abs(bs.t10 - last.t10) >= SAT_STATUS_DT10;
  }
  // Session-once keys that did not fit the last status go out with the next one.
  changed |= oncePending != 0;
  if (!changed || millis() - lastStatus < SAT_STATUS_MIN_MS) return;
  sendStatus();
  lastFresh = fresh;
  lastMan = manualHold;
  last = bs;
}

// ─── manual mode supervision ────────────────────────────────────────────────
static void manualSupervise() {
  uint32_t now = millis();
  // Manual heat must never outlive the car link.
  if (manualHold && carLinkLost()) {
    if (SAT_LINK_LOSS_ACTION >= 3) startCooldown("car link lost in manual mode");
    else leaveManual("car link lost", true);
    return;
  }
  if (!boardFresh()) return;
  // The board left manual mode by itself (comm watchdog / health check).
  if (manualHold && manualAcked && bs.m == 'L' && (int32_t)(bs.at - manualAckAt) > 300) {
    manualHold = false;
    manualAcked = false;
    logf("board left manual mode by itself (e=%lx)", (unsigned long)bs.e);
  }
  // Board in manual mode without a car request (e.g. after a satellite reset).
  if (!manualHold && !coolHold && bs.m == 'R' && !inFlight && !qLen && now - lastLocalAt >= SAT_MANUAL_RECHECK_MS) leaveManual("board in manual mode, not requested");
}

// ─── car link loss policy ───────────────────────────────────────────────────
static void linkLossPolicy() {
  static uint32_t lastCarOk = 0;   // boot counts as "lost since"
  static bool wasAuth = false;
  uint32_t now = millis();
  if (carSilent() && !wantDrop) { logf("car silent for %lu s on a live link: dropping it", (unsigned long)(SAT_CAR_SILENCE_MS / 1000)); dropLink("car software silent"); }
  if (!carLinkLost()) { lastCarOk = now; llFired = false; wasAuth = true; return; }
  if (wasAuth) { wasAuth = false; lls = "ok"; }   // a new gap begins
  if (coolHold && now - coolSince >= SAT_COOLDOWN_MS) { endCooldown("done"); lls = "off"; }
  if (SAT_LINK_LOSS_ACTION == 0 || llFired || now - lastCarOk < SAT_LINK_LOSS_MS) return;
  logf("no car link for %lu s: link-loss action %d", (unsigned long)(SAT_LINK_LOSS_MS / 1000), SAT_LINK_LOSS_ACTION);
  if (SAT_LINK_LOSS_ACTION >= 3) { startCooldown("car link lost"); return; }
  llFired = true;
  lls = "off";
  boardEnqueue("A0");
  if (SAT_LINK_LOSS_ACTION == 2) boardEnqueue("P0");
}

// ─── task watchdog ──────────────────────────────────────────────────────────
static void watchdogSetup() {
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = SAT_WDT_MS;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;        // panic → reset
  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&cfg);
  esp_err_t add = esp_task_wdt_add(nullptr);   // the loop task (setup() runs in it)
  logf("task watchdog %lu s: %s / %s, last reset: %s", (unsigned long)(SAT_WDT_MS / 1000), esp_err_to_name(err),
       esp_err_to_name(add), resetInfo());
}

// ─── power ──────────────────────────────────────────────────────────────────
static void powerSetup() {
  setCpuFrequencyMhz(SAT_CPU_MHZ);
#if CONFIG_PM_ENABLE
  // Only with core libs built with CONFIG_PM_ENABLE (+ tickless idle and
  // CONFIG_BT_LE_SLEEP_ENABLE for BLE); the stock Arduino-ESP32 3.3.x libs have
  // it off, so this block compiles out there. See docs/power.md.
  esp_pm_config_t pm = {};
  pm.max_freq_mhz = SAT_CPU_MHZ;
  pm.min_freq_mhz = 40;
  pm.light_sleep_enable = SAT_LIGHT_SLEEP;
  esp_err_t err = esp_pm_configure(&pm);
  logf("power management: %s, light sleep %s", esp_err_to_name(err), SAT_LIGHT_SLEEP ? "on" : "off");
#else
  logf("power management: not in the core libs (CPU %u MHz, no light sleep)", (unsigned)getCpuFrequencyMhz());
#endif
}

void setup() {
  stepBootCapture();            // before anything overwrites the step the last run ended in
#if SAT_LOG
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);     // USB log must never block the loop: with a host attached but not reading,
                                // each log line would otherwise stall ~100 ms+ (seen on the bench: 10 s commands)
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
#endif
  logf("prius airmate satellite %s, mode %s", FW_VER, SAT_MODE_BEACON ? "B (beacon)" : "A (scanner)");
  watchdogSetup();
  satAlive();
  powerSetup();
  boardBegin();
  boardEnqueue("?");            // first contact arms the board's 30 s health check
  linkSetup();
  logf("link-loss action %d after %lu s", SAT_LINK_LOSS_ACTION, (unsigned long)(SAT_LINK_LOSS_MS / 1000));
}

void loop() {
  boardPoll();
  modeLoop();
  carQueuePump();
  boardPoll();
  linkLossPolicy();               // before manualSupervise: it marks the start of a gap
  manualSupervise();
  statusOnChange();
  satAlive();
  delay(SAT_LOOP_MS);
}
