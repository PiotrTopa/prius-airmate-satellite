// Host test for prius_airmate_satellite/protocol.h (status parser, car command mapping,
// status payload size, car command queue).
//   g++ -std=c++17 -I ~/Arduino/libraries/ArduinoJson/src tests/host_test.cpp -o /tmp/host_test && /tmp/host_test
#include "../prius_airmate_satellite/protocol.h"
#include <string>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static std::string plan(const char* json, bool manual, CmdPlan* out = nullptr, const char** errOut = nullptr) {
  JsonDocument doc;
  deserializeJson(doc, json);
  JsonObjectConst d = doc.as<JsonObjectConst>();
  CmdPlan p;
  const char* err;
  PlanResult r = planCommand(d["a"] | "", d, manual, p, &err);
  if (out) *out = p;
  if (errOut) *errOut = err;
  if (r == PLAN_UNKNOWN) return "UNKNOWN";
  if (r == PLAN_ERR) return std::string("ERR:") + err;
  std::string s;
  for (int i = 0; i < p.n; i++) { if (i) s += ","; s += p.cmd[i]; }
  return s;
}

int main() {
  // status line
  BoardStatus bs;
  char l1[] = "S t=302 n=1816 i=408 h=0 f=0 p=0 k=4 s=50 a=0 m=L e=0";
  CHECK(parseStatusLine(l1, bs));
  CHECK(bs.t10 == 302 && bs.n == 1816 && bs.i == 408 && bs.k == 4 && bs.s10 == 50 && bs.m == 'L' && bs.valid);
  char l2[] = "S e=4a m=R a=1 s=-50 k=0 p=1 f=1 h=100 t=-12 x=9";   // any order, unknown field, no n/i
  CHECK(parseStatusLine(l2, bs));
  CHECK(bs.e == 0x4a && bs.m == 'R' && bs.s10 == -50 && bs.h == 100 && bs.t10 == -12 && bs.k == 0);
  CHECK(!strcmp(opMode(bs), "manual"));
  bs.m = 'L'; CHECK(!strcmp(opMode(bs), "auto"));
  bs.a = 0;   CHECK(!strcmp(opMode(bs), "off"));
  char l3[] = "S t=302 h=0 f=0";             // fragment
  BoardStatus before = bs;
  CHECK(!parseStatusLine(l3, bs) && bs.t10 == before.t10);
  char l4[] = "S t=3x2 n=1 i=0 h=0 f=0 p=0 k=0 s=50 a=0 m=L e=0";
  CHECK(!parseStatusLine(l4, bs));
  char l5[] = "S t=1 h=0 f=0 p=0 s=50 a=0 m=LR e=0";
  CHECK(!parseStatusLine(l5, bs));
  CHECK(parseButtonLine("K1") == 1 && parseButtonLine("K8") == 8 && parseButtonLine("K") == 0 &&
        parseButtonLine("OK") == 0 && parseButtonLine("K1x") == 0);

  // car commands
  CHECK(plan("{\"a\":\"status\"}", false) == "?");
  CHECK(plan("{\"a\":\"ping\"}", false) == "UNKNOWN");
  CHECK(plan("{\"a\":\"bogus\"}", false) == "UNKNOWN");
  CmdPlan p;
  CHECK(plan("{\"a\":\"local\"}", true, &p) == "L,?" && p.manual == -1);
  CHECK(plan("{\"a\":\"set\",\"sp\":21.5,\"th\":true,\"usb\":false}", false, &p) == "T215,A1,P0,?" && p.manual == 0);
  CHECK(plan("{\"a\":\"set\",\"sp\":-5}", false) == "T-50,?");
  CHECK(plan("{\"a\":\"set\",\"sp\":40.01}", false) == "ERR:sp out of range");
  CHECK(plan("{\"a\":\"set\",\"sp\":\"20\"}", false) == "ERR:sp must be a number");
  CHECK(plan("{\"a\":\"set\",\"th\":2}", false) == "ERR:th/usb must be bool");
  CHECK(plan("{\"a\":\"set\",\"usb\":1}", false) == "P1,?");
  CHECK(plan("{\"a\":\"set\"}", false) == "ERR:nothing to set (sp, th, usb)");
  CHECK(plan("{\"a\":\"auto\"}", true, &p) == "L,A1,?" && p.manual == -1);
  CHECK(plan("{\"a\":\"auto\",\"sp\":22}", false) == "L,T220,A1,?");
  CHECK(plan("{\"a\":\"auto\",\"sp\":41}", false) == "ERR:sp out of range");
  // manual
  CHECK(plan("{\"a\":\"manual\",\"heat\":50,\"fan\":true}", false, &p) == "H50,F1,?" && p.manual == 1 && p.heat == 50 && p.fan == 1);
  CHECK(plan("{\"a\":\"manual\",\"fan\":true}", false, &p) == "F1,?" && p.heat == 0 && p.fan == 1);   // entry resets heat
  CHECK(plan("{\"a\":\"manual\",\"fan\":false}", true, &p) == "F0,?" && p.heat == -1 && p.fan == 0);  // kept
  CHECK(plan("{\"a\":\"manual\",\"heat\":0}", true, &p) == "H0,?" && p.heat == 0 && p.fan == -1);
  CHECK(plan("{\"a\":\"manual\",\"heat\":101}", false) == "ERR:heat must be 0..100");
  CHECK(plan("{\"a\":\"manual\",\"heat\":true}", false) == "ERR:heat must be 0..100");
  CHECK(plan("{\"a\":\"manual\",\"fan\":\"on\"}", false) == "ERR:fan must be bool");
  CHECK(plan("{\"a\":\"manual\"}", false) == "ERR:nothing to set (heat, fan)");
  // display
  CHECK(plan("{\"a\":\"display\",\"text\":\"HI\"}", false, &p) == "DHI,?" && p.manual == 1 && p.heat == 0);
  CHECK(plan("{\"a\":\"display\",\"text\":\"21.5\",\"bright\":8}", true, &p) == "B8,D21.5,?" && p.manual == 1 && p.heat == -1);
  CHECK(plan("{\"a\":\"display\",\"text\":\"A\"}", false) == "DA ,?");
  CHECK(plan("{\"a\":\"display\",\"text\":\"\"}", false) == "D,?");
  CHECK(plan("{\"a\":\"display\",\"text\":\"auto\"}", true, &p) == "DA,?" && p.manual == 1);
  CHECK(plan("{\"a\":\"display\",\"text\":\"auto\"}", false, &p) == "DA,L,?" && p.manual == 0);
  CHECK(plan("{\"a\":\"display\",\"bright\":3}", false, &p) == "B3,L,?" && p.manual == 0);
  CHECK(plan("{\"a\":\"display\",\"bright\":3}", true, &p) == "B3,?" && p.manual == 1);
  CHECK(plan("{\"a\":\"display\",\"bright\":0}", false) == "ERR:bright must be 1..8");
  CHECK(plan("{\"a\":\"display\",\"text\":\"HELLO\"}", false) == "ERR:text: up to 4 printable glyphs");
  CHECK(plan("{\"a\":\"display\",\"text\":\"1.2.3.4.\"}", false) == "D1.2.3.4.,?");
  CHECK(plan("{\"a\":\"display\",\"text\":\"a\\nb\"}", false) == "ERR:text: up to 4 printable glyphs");
  CHECK(plan("{\"a\":\"display\",\"text\":5}", false) == "ERR:text must be a string");
  CHECK(plan("{\"a\":\"display\"}", false) == "ERR:nothing to set (text, bright)");

  // ── status size: one BLE write at MTU 247 carries 244 bytes ──
  auto wire = [](int32_t id, const JsonDocument& p) { std::string l; JsonDocument e; e["id"] = id; e["d"] = p; serializeJson(e, l); return l; };
  BoardStatus w;                                   // worst case: longest value of every key
  w.valid = true; w.t10 = -999; w.s10 = -50; w.a = 1; w.h = 100; w.f = 1; w.p = 1; w.m = 'R'; w.e = 0xFFFFFFFFu;
  StatusIn win;
  win.fresh = true; win.bs = &w; win.upS = 4294967; win.ageS = 4294967; win.man = true; win.btn = 15;
  win.vin = 67.2f; win.lls = "cooldown";
  StatusOnce once;
  once.ver = "airmate-sat-0.4.1"; once.llp = 3; once.bfw = "airmate fw 1.0.0-rc12"; once.rst = "panic@subscribe"; once.ui = "airmate@1";
  size_t worstCore = 0, worstAny = 0;
  for (int32_t id : {300, 499, 99999}) {
    for (uint8_t pend : {(uint8_t)0, (uint8_t)ONCE_ALL}) {
      JsonDocument d;
      d["a"] = "status";
      uint8_t left = buildStatus(d, id, win, once, pend);
      std::string l = wire(id, d);
      CHECK(l.size() + 1 == statusWireBytes(id, d));
      CHECK(l.size() + 1 <= SAT_STATUS_MAX_BYTES);  // every status fits one write
      if (!pend) { CHECK(left == 0); if (id == 499) worstCore = l.size() + 1; }
      if (id == 499 && pend) { worstAny = l.size() + 1; printf("worst-case status (id 499, all once-keys pending, %s left over): %zu bytes incl. newline\n%s\n", left ? "some" : "none", worstAny, l.c_str()); }
      // every core key is always there
      for (const char* k : {"a", "up", "board", "t", "sp", "th", "h", "fan", "usb", "mode", "op", "age", "vin", "lls"}) CHECK(!d[k].isNull());
    }
  }
  printf("worst-case status without once-keys (id 499): %zu bytes incl. newline (limit %d)\n", worstCore, SAT_STATUS_MAX_BYTES);
  CHECK(worstCore <= SAT_STATUS_MAX_BYTES);
  {
    // a typical first status: ver, ui, rst and llp fit at once (bfw may follow
    // in the second status); defaults left out
    BoardStatus t; t.valid = true; t.t10 = 214; t.s10 = 215; t.a = 1; t.h = 0; t.m = 'L';
    StatusIn tin; tin.fresh = true; tin.bs = &t; tin.upS = 86400; tin.ageS = 0; tin.vin = 24.3f;
    StatusOnce o; o.ver = "airmate-sat-0.4.1"; o.llp = 3; o.bfw = "airmate fw 1.0"; o.rst = "power"; o.ui = "airmate@1";
    JsonDocument d; d["a"] = "status";
    uint8_t left = buildStatus(d, 300, tin, o, ONCE_ALL);
    printf("typical first status: %zu bytes incl. newline (%s)\n", statusWireBytes(300, d), left ? "bfw deferred" : "all once-keys");
    CHECK(statusWireBytes(300, d) <= SAT_STATUS_MAX_BYTES);
    CHECK((left & ~ONCE_BFW) == 0 && d["ver"] == "airmate-sat-0.4.1" && d["rst"] == "power" && d["llp"] == 3);
    CHECK(d["ui"] == "airmate@1");
    CHECK(((left & ONCE_BFW) != 0) == d["bfw"].isNull());
    if (left) {                                    // the second status carries bfw
      JsonDocument dn; dn["a"] = "status";
      CHECK(buildStatus(dn, 300, tin, o, left) == 0 && dn["bfw"] == "airmate fw 1.0" && dn["ver"].isNull());
    }
    CHECK(d["err"].isNull() && d["man"].isNull() && d["btn"].isNull());
    CHECK(d["th"] == true && d["fan"] == false && d["usb"] == false && d["mode"] == "L" && d["op"] == "auto");
    // later status: no once-keys
    JsonDocument d2; d2["a"] = "status";
    CHECK(buildStatus(d2, 300, tin, o, 0) == 0 && d2["ver"].isNull() && d2["rst"].isNull() && d2["llp"].isNull() && d2["bfw"].isNull() && d2["ui"].isNull());
    // bfw unknown: not sent and not left pending
    StatusOnce o2 = o; o2.bfw = "";
    JsonDocument d3; d3["a"] = "status";
    CHECK(buildStatus(d3, 300, tin, o2, ONCE_ALL) == 0 && d3["bfw"].isNull() && d3["ver"] == "airmate-sat-0.4.1");
    // no manifest id: `ui` not sent and not left pending
    StatusOnce o3 = o; o3.ui = "";
    JsonDocument d5; d5["a"] = "status";
    CHECK(buildStatus(d5, 300, tin, o3, ONCE_ALL) == 0 && d5["ui"].isNull() && d5["ver"] == "airmate-sat-0.4.1");
    // no valid board line yet: board keys left out
    BoardStatus none;
    tin.bs = &none; tin.fresh = false;
    JsonDocument d4; d4["a"] = "status";
    buildStatus(d4, 300, tin, o, 0);
    CHECK(d4["board"] == false && d4["t"].isNull() && d4["op"].isNull() && !d4["vin"].isNull());
  }
  {
    // once-keys that do not fit stay pending, in order ver, ui, rst, llp, bfw
    JsonDocument d; d["a"] = "status";
    uint8_t left = buildStatus(d, 499, win, once, ONCE_ALL);
    CHECK(statusWireBytes(499, d) <= SAT_STATUS_MAX_BYTES);
    CHECK(left != 0);                              // the worst case cannot carry them all
    for (uint8_t bit : ONCE_ORDER) CHECK(((left & bit) != 0) == d[onceKey(bit)].isNull());
    // the next (smaller) statuses carry the rest, at most two more
    StatusIn small = win; small.btn = 0; small.man = false; small.ageS = 0; small.upS = 3600; w.e = 0;
    int extra = 0;
    while (left && extra < 3) {
      JsonDocument d2; d2["a"] = "status";
      left = buildStatus(d2, 499, small, once, left);
      CHECK(statusWireBytes(499, d2) <= SAT_STATUS_MAX_BYTES);
      extra++;
    }
    CHECK(left == 0 && extra <= 2);
  }

  // ── car command queue ──
  {
    CarQueue cq;
    const char* err = nullptr;
    JsonDocument j;
    deserializeJson(j, "{\"a\":\"set\",\"sp\":21.5}");
    CHECK(cq.empty());
    for (int i = 0; i < SAT_CMD_QUEUE; i++) CHECK(cq.push(i == 0 ? "set" : "display", j.as<JsonObjectConst>(), &err));
    CHECK(cq.full() && cq.len == SAT_CMD_QUEUE);
    CHECK(!cq.push("auto", j.as<JsonObjectConst>(), &err) && !strcmp(err, "busy"));   // only beyond the queue
    CHECK(!strcmp(cq.front().name, "set"));
    JsonDocument back;                             // stored request round-trips
    deserializeJson(back, cq.front().body);
    CHECK(back["a"] == "set" && back["sp"] == 21.5);
    cq.pop();
    CHECK(!cq.full() && !strcmp(cq.front().name, "display"));
    CHECK(cq.push("auto", j.as<JsonObjectConst>(), &err));                          // wraps around
    for (int i = 0; i < SAT_CMD_QUEUE - 1; i++) { CHECK(!strcmp(cq.front().name, "display")); cq.pop(); }
    CHECK(!strcmp(cq.front().name, "auto"));
    cq.pop();
    CHECK(cq.empty());
    cq.pop();                                      // pop on empty is harmless
    CHECK(cq.empty() && cq.len == 0);
    std::string big = "{\"a\":\"display\",\"text\":\"";
    big += std::string(200, 'x') + "\"}";
    JsonDocument jb; deserializeJson(jb, big);
    CHECK(!cq.push("display", jb.as<JsonObjectConst>(), &err) && !strcmp(err, "request too long"));
    CHECK(cq.push("set", j.as<JsonObjectConst>(), &err));
    cq.clear();
    CHECK(cq.empty());

    // the bench sequence: airmate_set mode off (local + set) then airmate_display,
    // all arriving while the first is still with the board: queued, run in order,
    // each planned with the manual state the previous one left.
    const char* seq[] = {"{\"a\":\"manual\",\"heat\":30}", "{\"a\":\"local\"}", "{\"a\":\"set\",\"th\":false}",
                         "{\"a\":\"display\",\"bright\":3}", "{\"a\":\"display\",\"text\":\"HI\"}"};
    JsonDocument in[5];
    for (int i = 0; i < 5; i++) {
      deserializeJson(in[i], seq[i]);
      if (i == 0) continue;                        // the first starts at once (not queued)
      CHECK(cq.push(in[i]["a"], in[i].as<JsonObjectConst>(), &err));
    }
    bool manual = true;                            // after `manual` heat 30
    std::string ran;
    while (!cq.empty()) {
      JsonDocument dd; deserializeJson(dd, cq.front().body);
      CmdPlan pl; const char* e2;
      CHECK(planCommand(cq.front().name, dd.as<JsonObjectConst>(), manual, pl, &e2) == PLAN_OK);
      for (int i = 0; i < pl.n; i++) { ran += pl.cmd[i]; ran += ' '; }
      if (pl.manual > 0) manual = true; else if (pl.manual < 0) manual = false;
      cq.pop();
    }
    CHECK(ran == "L ? A0 ? B3 L ? DHI ? ");      // display bright after local: B3 then back to L
  }

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails != 0;
}
