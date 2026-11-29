// Host test for prius_airmate_satellite/protocol.h (status parser, car command mapping).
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

  // worst-case status message size (without the once-per-session "rst") (one BLE notification at MTU 247 carries 244 bytes)
  JsonDocument env, d;
  d["a"] = "status"; d["ver"] = "airmate-sat-0.2"; d["up"] = 4294967; d["board"] = true;
  d["t"] = -12.3f; d["sp"] = 21.5f; d["th"] = true; d["h"] = 100; d["fan"] = true; d["usb"] = true;
  d["mode"] = "R"; d["op"] = "manual"; d["err"] = 127; d["age"] = 12; d["man"] = true; d["btn"] = 15; d["bfw"] = "airmate fw 1.0"; d["vin"] = 24.3f; d["llp"] = 3; d["lls"] = "cooldown";
  env["id"] = 399; env["d"] = d;
  std::string line;
  serializeJson(env, line);
  printf("worst-case status: %zu bytes + newline\n%s\n", line.size(), line.c_str());

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails != 0;
}
