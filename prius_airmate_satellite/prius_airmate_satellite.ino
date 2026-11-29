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

#include "ble_link.h"
#include "airmate.h"

#if CONFIG_PM_ENABLE
#include <esp_pm.h>
#endif

// ─── car requests waiting for the board ────────────────────────────────────
static const char* groupCmd[NGROUP];

static void appGroupDone(int group, bool ok, const char* err) {
  const char* cmd = groupCmd[group] ? groupCmd[group] : "?";
  groupCmd[group] = nullptr;
  if (!authenticated) return;   // link went away meanwhile: the next status tells the truth
  sendStatus();                 // the group ends with `?`, so the status is fresh
  sendAck(cmd, ok, err);
}

// Queue `cmds` (the last one should be "?") as one group acked as `name`.
static bool queueGroup(const char* name, const char* const* cmds, uint8_t n) {
  if (queueFree() < n) return false;
  int g = groupOpen();
  if (g < 0) return false;
  groupCmd[g] = name;
  groups[g].remaining = 1;      // guard: no completion while enqueuing
  for (uint8_t i = 0; i < n; i++) boardEnqueue(cmds[i], g);
  groupMemberDone(g, true, nullptr);
  return true;
}

// Bool field: JSON true/false or 0/1. Returns -1 when absent, -2 when invalid.
static int boolField(JsonObject d, const char* key) {
  JsonVariant v = d[key];
  if (v.isNull()) return -1;
  if (v.is<bool>()) return v.as<bool>() ? 1 : 0;
  if (v.is<int>() && (v.as<int>() == 0 || v.as<int>() == 1)) return v.as<int>();
  return -2;
}

// ─── hooks for ble_link.h ───────────────────────────────────────────────────
static void appFillStatus(JsonDocument& p) {
  bool fresh = boardFresh();
  p["board"] = fresh;
  if (bs.valid) {
    p["t"] = bs.t10 / 10.0f;
    p["sp"] = bs.s10 / 10.0f;
    p["th"] = bs.a != 0;
    p["h"] = bs.h;
    p["fan"] = bs.f != 0;
    p["usb"] = bs.p != 0;
    p["mode"] = String(bs.m);
    p["err"] = bs.e;
    p["age"] = (millis() - bs.at) / 1000;
  }
  if (boardFw[0]) p["bfw"] = boardFw;
  p["vin"] = roundf(readVin() * 10) / 10.0f;
  p["llp"] = SAT_LINK_LOSS_ACTION;
}

static bool appHandleCommand(const char* a, JsonObject d) {
  if (!strcmp(a, "status")) {
    static const char* const c[] = {"?"};
    if (!queueGroup("status", c, 1)) sendAck(a, false, "busy");
    return true;
  }
  if (!strcmp(a, "local")) {    // hand control back to the board thermostat (L)
    static const char* const c[] = {"L", "?"};
    if (!queueGroup("local", c, 2)) sendAck(a, false, "busy");
    return true;
  }
  if (!strcmp(a, "set")) {
    // Validate everything first; nothing is sent unless the whole request is valid.
    char tcmd[12] = "", acmd[12] = "", pcmd[12] = "";
    JsonVariant sp = d["sp"];
    if (!sp.isNull()) {
      if (!sp.is<float>()) { sendAck(a, false, "sp must be a number"); return true; }
      float c = sp.as<float>();
      if (!(c >= SAT_SP_MIN_C && c <= SAT_SP_MAX_C)) { sendAck(a, false, "sp out of range"); return true; }
      snprintf(tcmd, sizeof tcmd, "T%d", (int)lroundf(c * 10));
    }
    int th = boolField(d, "th"), usb = boolField(d, "usb");
    if (th == -2 || usb == -2) { sendAck(a, false, "th/usb must be bool"); return true; }
    if (th >= 0) snprintf(acmd, sizeof acmd, "A%d", th);
    if (usb >= 0) snprintf(pcmd, sizeof pcmd, "P%d", usb);
    const char* cmds[4];
    uint8_t n = 0;
    if (tcmd[0]) cmds[n++] = tcmd;   // set-point before switching the thermostat on
    if (acmd[0]) cmds[n++] = acmd;
    if (pcmd[0]) cmds[n++] = pcmd;
    if (!n) { sendAck(a, false, "nothing to set (sp, th, usb)"); return true; }
    cmds[n++] = "?";
    logf("car set:%s%s%s%s%s%s", tcmd[0] ? " " : "", tcmd, acmd[0] ? " " : "", acmd, pcmd[0] ? " " : "", pcmd);
    if (!queueGroup("set", cmds, n)) sendAck(a, false, "busy");
    return true;
  }
  return false;
}

static void appOnAuthenticated() {}

// ─── telemetry on change ────────────────────────────────────────────────────
static void statusOnChange() {
  static bool lastFresh = false;
  static BoardStatus last;
  if (!authenticated) { lastFresh = false; last.valid = false; return; }
  bool fresh = boardFresh();
  bool changed = fresh != lastFresh;
  if (bs.valid && fresh) {
    changed |= !last.valid || bs.h != last.h || bs.f != last.f || bs.p != last.p || bs.s10 != last.s10 ||
               bs.a != last.a || bs.m != last.m || bs.e != last.e || abs(bs.t10 - last.t10) >= SAT_STATUS_DT10;
  }
  if (!changed || millis() - lastStatus < SAT_STATUS_MIN_MS) return;
  sendStatus();
  lastFresh = fresh;
  last = bs;
}

// ─── car link loss policy ───────────────────────────────────────────────────
static void linkLossPolicy() {
  static uint32_t lastCarOk = 0;   // boot counts as "lost since"
  static bool fired = false;
  if (authenticated) { lastCarOk = millis(); fired = false; return; }
  if (SAT_LINK_LOSS_ACTION == 0 || fired || millis() - lastCarOk < SAT_LINK_LOSS_MS) return;
  fired = true;
  logf("no car link for %lu s: link-loss action %d", (unsigned long)(SAT_LINK_LOSS_MS / 1000), SAT_LINK_LOSS_ACTION);
  boardEnqueue("A0");
  if (SAT_LINK_LOSS_ACTION >= 2) boardEnqueue("P0");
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
#if SAT_LOG
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
#endif
  logf("prius airmate satellite %s, mode %s", FW_VER, SAT_MODE_BEACON ? "B (beacon)" : "A (scanner)");
  powerSetup();
  boardBegin();
  boardEnqueue("?");            // first contact arms the board's 30 s health check
  linkSetup();
  logf("link-loss action %d after %lu s", SAT_LINK_LOSS_ACTION, (unsigned long)(SAT_LINK_LOSS_MS / 1000));
}

void loop() {
  boardPoll();
  modeLoop();
  boardPoll();
  statusOnChange();
  linkLossPolicy();
  delay(SAT_LOOP_MS);
}
