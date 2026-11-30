// Pure protocol logic, no Arduino dependencies (host-tested by tests/host_test.cpp):
//  - parsing the board's `S …` status line,
//  - mapping a car command (JSON `d` object) to the board command lines.
// Board protocol: https://github.com/PiotrTopa/openairmate docs/protocol.md
#pragma once

#include <ArduinoJson.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef SAT_SP_MIN_C
#define SAT_SP_MIN_C (-5.0f)
#endif
#ifndef SAT_SP_MAX_C
#define SAT_SP_MAX_C 40.0f
#endif

// Error bits of the board's `e=` field.
#define BOARD_E_COMM_TIMEOUT 0x10   // manual mode: 3 s without a command, heater forced to 0

struct BoardStatus {
  bool valid = false;     // at least one S line parsed
  uint32_t at = 0;        // millis() of the last valid S line
  int t10 = 0;            // temperature °C×10
  int n = 0;              // NTC raw ADC
  int i = 0;              // heater output raw ADC
  int h = 0;              // heater duty %
  int f = 0;              // PTC fan 0/1
  int p = 0;              // purifier / USB output 0/1
  int k = 0;              // buttons pressed since the previous S line (bits)
  int s10 = 0;            // set-point °C×10
  int a = 0;              // thermostat 0/1
  char m = '?';           // L = board thermostat, R = manual (remote)
  uint32_t e = 0;         // error bits (hex on the wire)
};

// "S t=215 n=1234 i=0 h=0 f=0 p=1 k=0 s=50 a=1 m=L e=0" (modified in place).
// Fields in any order, unknown fields ignored. Returns false for a malformed
// line or a fragment (any of t h f p s a m e missing); `out` is then untouched.
static bool parseStatusLine(char* line, BoardStatus& out) {
  if (line[0] != 'S' || line[1] != ' ') return false;
  BoardStatus n = out;
  n.k = 0;
  uint16_t seen = 0;
  char* save = nullptr;
  for (char* tok = strtok_r(line + 2, " ", &save); tok; tok = strtok_r(nullptr, " ", &save)) {
    char* eq = strchr(tok, '=');
    if (!eq || eq == tok || !eq[1]) return false;
    *eq = 0;
    const char* v = eq + 1;
    if (!strcmp(tok, "m")) {
      if ((v[0] != 'L' && v[0] != 'R') || v[1]) return false;
      n.m = v[0];
      seen |= 1 << 7;
      continue;
    }
    char* end;
    long x = strtol(v, &end, strcmp(tok, "e") ? 10 : 16);
    if (*end) return false;
    if      (!strcmp(tok, "t")) { n.t10 = x; seen |= 1 << 0; }
    else if (!strcmp(tok, "h")) { n.h = x;   seen |= 1 << 1; }
    else if (!strcmp(tok, "f")) { n.f = x;   seen |= 1 << 2; }
    else if (!strcmp(tok, "p")) { n.p = x;   seen |= 1 << 3; }
    else if (!strcmp(tok, "s")) { n.s10 = x; seen |= 1 << 4; }
    else if (!strcmp(tok, "a")) { n.a = x;   seen |= 1 << 5; }
    else if (!strcmp(tok, "e")) { n.e = x;   seen |= 1 << 6; }
    else if (!strcmp(tok, "n")) n.n = x;
    else if (!strcmp(tok, "i")) n.i = x;
    else if (!strcmp(tok, "k")) n.k = x & 0x0F;
  }
  if (seen != 0xFF) return false;
  n.valid = true;
  out = n;
  return true;
}

// Operating mode for the car: board in manual → "manual"; thermostat on → "auto";
// else "off".
static const char* opMode(const BoardStatus& s) {
  if (s.m == 'R') return "manual";
  return s.a ? "auto" : "off";
}

// "K4" → 4; 0 if not a button line.
static int parseButtonLine(const char* line) {
  if (line[0] != 'K' || !line[1]) return 0;
  char* end;
  long v = strtol(line + 1, &end, 10);
  if (*end || v < 1 || v > 15) return 0;
  return (int)v;
}

// ─── car command → board commands ───────────────────────────────────────────
static const uint8_t PLAN_MAX = 5;
struct CmdPlan {
  char cmd[PLAN_MAX][12];
  uint8_t n = 0;
  // Effect on the satellite's manual hold once queued:
  //   -1 leave manual (L sent), 0 unchanged, 1 manual (entered or kept)
  int8_t manual = 0;
  int heat = -1;          // manual heater request after this command (-1 = unchanged)
  int fan = -1;           // manual fan request after this command (-1 = unchanged)
};

static void planAdd(CmdPlan& p, const char* fmt, int v = 0) {
  if (p.n < PLAN_MAX) snprintf(p.cmd[p.n++], sizeof p.cmd[0], fmt, v);
}

// Bool field: JSON true/false or 0/1. -1 absent, -2 invalid.
static int jsonBool(JsonObjectConst d, const char* key) {
  JsonVariantConst v = d[key];
  if (v.isNull()) return -1;
  if (v.is<bool>()) return v.as<bool>() ? 1 : 0;
  if (v.is<int>() && (v.as<int>() == 0 || v.as<int>() == 1)) return v.as<int>();
  return -2;
}

// Integer field in [lo, hi] (a JSON number, rounded). -1000 absent, -2000 invalid.
static int jsonInt(JsonObjectConst d, const char* key, int lo, int hi) {
  JsonVariantConst v = d[key];
  if (v.isNull()) return -1000;
  if (v.is<bool>() || !v.is<float>()) return -2000;
  float x = v.as<float>();
  if (!(x >= lo - 0.5f && x < hi + 0.5f)) return -2000;
  long r = lroundf(x);
  return r < lo ? lo : r > hi ? hi : (int)r;
}

// Display text: up to 4 glyphs; '.' adds the decimal point to the previous glyph
// and does not count. The board checks the glyph set itself (ERR otherwise).
static bool displayTextOk(const char* s) {
  size_t len = strlen(s);
  if (len > 8) return false;
  int glyphs = 0;
  for (const char* c = s; *c; c++) {
    if (*c < 0x20 || *c > 0x7E) return false;
    if (*c != '.') glyphs++;
  }
  return glyphs <= 4;
}

enum PlanResult { PLAN_OK, PLAN_ERR, PLAN_UNKNOWN };

// Maps car command `a` with fields `d` to board lines (the last one is "?", so
// the group's completion has a fresh status). `manual` = the satellite holds the
// board in manual mode now. On PLAN_ERR, *err says why and nothing must be sent.
static PlanResult planCommand(const char* a, JsonObjectConst d, bool manual, CmdPlan& p, const char** err) {
  p = CmdPlan();
  *err = nullptr;
  if (!strcmp(a, "status")) {
    planAdd(p, "?");
    return PLAN_OK;
  }
  if (!strcmp(a, "local")) {          // leave manual mode, back to the board thermostat
    planAdd(p, "L");
    planAdd(p, "?");
    p.manual = -1;
    return PLAN_OK;
  }
  if (!strcmp(a, "auto")) {           // board thermostat on, optionally with a new set-point
    JsonVariantConst sp = d["sp"];
    planAdd(p, "L");                  // no-op when the board is already in its thermostat mode
    if (!sp.isNull()) {
      if (sp.is<bool>() || !sp.is<float>()) { *err = "sp must be a number"; return PLAN_ERR; }
      float c = sp.as<float>();
      if (!(c >= SAT_SP_MIN_C && c <= SAT_SP_MAX_C)) { *err = "sp out of range"; return PLAN_ERR; }
      planAdd(p, "T%d", (int)lroundf(c * 10));
    }
    planAdd(p, "A1");
    planAdd(p, "?");
    p.manual = -1;
    return PLAN_OK;
  }
  if (!strcmp(a, "set")) {            // supervisor commands: never change the mode
    JsonVariantConst sp = d["sp"];
    int t10 = INT32_MIN;
    if (!sp.isNull()) {
      if (sp.is<bool>() || !sp.is<float>()) { *err = "sp must be a number"; return PLAN_ERR; }
      float c = sp.as<float>();
      if (!(c >= SAT_SP_MIN_C && c <= SAT_SP_MAX_C)) { *err = "sp out of range"; return PLAN_ERR; }
      t10 = (int)lroundf(c * 10);
    }
    int th = jsonBool(d, "th"), usb = jsonBool(d, "usb");
    if (th == -2 || usb == -2) { *err = "th/usb must be bool"; return PLAN_ERR; }
    if (t10 != INT32_MIN) planAdd(p, "T%d", t10);   // set-point before switching the thermostat on
    if (th >= 0) planAdd(p, "A%d", th);
    if (usb >= 0) planAdd(p, "P%d", usb);
    if (!p.n) { *err = "nothing to set (sp, th, usb)"; return PLAN_ERR; }
    planAdd(p, "?");
    return PLAN_OK;
  }
  if (!strcmp(a, "manual")) {         // H / F: board leaves its thermostat
    int heat = jsonInt(d, "heat", 0, 100);
    if (heat == -2000) { *err = "heat must be 0..100"; return PLAN_ERR; }
    int fan = jsonBool(d, "fan");
    if (fan == -2) { *err = "fan must be bool"; return PLAN_ERR; }
    if (heat == -1000 && fan < 0) { *err = "nothing to set (heat, fan)"; return PLAN_ERR; }
    if (heat != -1000) planAdd(p, "H%d", heat);
    if (fan >= 0) planAdd(p, "F%d", fan);
    planAdd(p, "?");
    p.manual = 1;
    // Entering manual mode resets the board's heater and fan requests to 0.
    p.heat = heat != -1000 ? heat : (manual ? -1 : 0);
    p.fan = fan >= 0 ? fan : (manual ? -1 : 0);
    return PLAN_OK;
  }
  if (!strcmp(a, "display")) {        // D / B
    JsonVariantConst tv = d["text"];
    const char* text = nullptr;
    if (!tv.isNull()) {
      if (!tv.is<const char*>()) { *err = "text must be a string"; return PLAN_ERR; }
      text = tv.as<const char*>();
      if (strcmp(text, "auto") && !displayTextOk(text)) { *err = "text: up to 4 printable glyphs"; return PLAN_ERR; }
    }
    int bright = jsonInt(d, "bright", 1, 8);
    if (bright == -2000) { *err = "bright must be 1..8"; return PLAN_ERR; }
    if (!text && bright == -1000) { *err = "nothing to set (text, bright)"; return PLAN_ERR; }
    if (bright != -1000) planAdd(p, "B%d", bright);
    bool custom = text && strcmp(text, "auto");
    if (text) {
      if (!custom) planAdd(p, "DA");
      else if (!strcmp(text, "A") || !strcmp(text, "a")) planAdd(p, "DA ");   // "DA" alone means auto
      else { snprintf(p.cmd[p.n], sizeof p.cmd[0], "D%s", text); p.n++; }
    }
    if (custom || manual) {
      // Custom text is shown only in manual mode: the board leaves its
      // thermostat (heater request 0 on entry).
      p.manual = 1;
      if (!manual) { p.heat = 0; p.fan = 0; }
    } else {
      // Brightness / auto display only: the board needs manual mode to take the
      // command but keeps the brightness afterwards, so hand control straight
      // back to its thermostat.
      planAdd(p, "L");
    }
    planAdd(p, "?");
    return PLAN_OK;
  }
  return PLAN_UNKNOWN;
}

// ─── status payload (satellite → car) ───────────────────────────────────────
// One status must fit one BLE write / notification: 244 bytes at MTU 247, and
// the envelope + "\n" are counted against SAT_STATUS_MAX_BYTES (240 = 3 bytes
// of headroom below 244 after the newline). To get there:
//  - keys at their default are left out: `err` 0, `man` false, `btn` 0
//    (an absent key means exactly that value),
//  - `ver`, `ui`, `rst`, `llp` and `bfw` are session-once keys: sent in the
//    first status of a session (and `bfw` again when the board banner
//    changes); the car latches them. If they do not all fit, the rest go in
//    the next status. `ui` names the car-side UI manifest (manifest/README).
#ifndef SAT_STATUS_MAX_BYTES
#define SAT_STATUS_MAX_BYTES 240
#endif

struct StatusIn {
  bool fresh = false;             // a valid S line within SAT_BOARD_STALE_MS
  const BoardStatus* bs = nullptr;
  uint32_t upS = 0;               // satellite uptime, s
  uint32_t ageS = 0;              // age of the last S line, s
  bool man = false;               // the satellite holds manual mode for the car
  int btn = 0;                    // button events since the previous status
  float vin = 0;                  // supply voltage, V (already rounded to 0.1)
  const char* lls = "ok";
};
struct StatusOnce {
  const char* ver = "";
  int llp = 0;
  const char* bfw = "";           // "" = not known yet (never sent)
  const char* rst = "";
  const char* ui = "";            // UI manifest id, e.g. "airmate@1" ("" = not sent)
};
enum : uint8_t { ONCE_VER = 1, ONCE_RST = 2, ONCE_LLP = 4, ONCE_BFW = 8, ONCE_UI = 16, ONCE_ALL = 31 };
// Order in which pending session-once keys are tried.
static const uint8_t ONCE_ORDER[] = {ONCE_VER, ONCE_UI, ONCE_RST, ONCE_LLP, ONCE_BFW};
static const char* onceKey(uint8_t bit) {
  switch (bit) {
    case ONCE_VER: return "ver";
    case ONCE_UI: return "ui";
    case ONCE_RST: return "rst";
    case ONCE_LLP: return "llp";
    default: return "bfw";
  }
}

// Bytes of `{"id":<id>,"d":<p>}` plus the trailing newline.
static size_t statusWireBytes(int32_t id, const JsonDocument& p) {
  JsonDocument env;
  env["id"] = id;
  env["d"] = p;
  return measureJson(env) + 1;
}

// Fills `p` (which already holds "a":"status") with the core keys, the
// non-default keys and as many pending session-once keys (in the order ver,
// ui, rst, llp, bfw) as fit in maxBytes. Returns the once-keys still pending.
static uint8_t buildStatus(JsonDocument& p, int32_t id, const StatusIn& in, const StatusOnce& once,
                           uint8_t pending, size_t maxBytes = SAT_STATUS_MAX_BYTES) {
  p["up"] = in.upS;
  p["board"] = in.fresh;
  if (in.bs && in.bs->valid) {
    const BoardStatus& b = *in.bs;
    p["t"] = b.t10 / 10.0f;
    p["sp"] = b.s10 / 10.0f;
    p["th"] = b.a != 0;
    p["h"] = b.h;
    p["fan"] = b.f != 0;
    p["usb"] = b.p != 0;
    char m[2] = {b.m, 0};
    p["mode"] = m;                // copied (char* → string copy)
    p["op"] = opMode(b);
    if (b.e) p["err"] = b.e;
    p["age"] = in.ageS;
  }
  if (in.man) p["man"] = true;
  if (in.btn) p["btn"] = in.btn;
  p["vin"] = in.vin;
  p["lls"] = in.lls;
  if (!once.bfw || !once.bfw[0]) pending &= ~ONCE_BFW;   // nothing to send (yet)
  if (!once.ui || !once.ui[0]) pending &= ~ONCE_UI;
  for (uint8_t bit : ONCE_ORDER) {
    if (!(pending & bit)) continue;
    const char* key = onceKey(bit);
    if (bit == ONCE_LLP) p[key] = once.llp;
    else p[key] = bit == ONCE_VER ? once.ver : bit == ONCE_UI ? once.ui : bit == ONCE_RST ? once.rst : once.bfw;
    if (statusWireBytes(id, p) > maxBytes) { p.remove(key); continue; }
    pending &= ~bit;
  }
  return pending;
}

// ─── car command queue ──────────────────────────────────────────────────────
// Car commands wait here (validated, in arrival order) while an earlier one is
// still with the board; the app starts the next one when the board queue holds
// no car group. The request is kept as JSON and planned only when it starts,
// so the plan sees the manual state the earlier commands left behind.
#ifndef SAT_CMD_QUEUE              // car commands that may wait; one more beyond them → `busy`
#define SAT_CMD_QUEUE 4
#endif
static const size_t CARQ_BODY = 160;
struct CarReq { const char* name; char body[CARQ_BODY]; };
struct CarQueue {
  CarReq q[SAT_CMD_QUEUE];
  uint8_t head = 0, len = 0;
  bool full() const { return len >= SAT_CMD_QUEUE; }
  bool empty() const { return !len; }
  // false + *err ("busy" / "request too long") when it cannot be queued.
  bool push(const char* name, JsonObjectConst d, const char** err) {
    if (full()) { *err = "busy"; return false; }
    CarReq& r = q[(head + len) % SAT_CMD_QUEUE];
    if (measureJson(d) >= sizeof r.body) { *err = "request too long"; return false; }
    serializeJson(d, r.body, sizeof r.body);
    r.name = name;
    len++;
    return true;
  }
  const CarReq& front() const { return q[head]; }
  void pop() { if (len) { head = (head + 1) % SAT_CMD_QUEUE; len--; } }
  void clear() { head = 0; len = 0; }
};
