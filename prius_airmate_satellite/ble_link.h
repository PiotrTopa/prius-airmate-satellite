// BLE link + mutual Ed25519 authentication with the Prius car computer.
//
// Adapted from the reference BLE satellite firmware
//   satellites/esp32s3-ble/esp32s3_ble/esp32s3_ble.ino
// in https://github.com/PiotrTopa/cyberpank-prius-gen2-computer (MIT, (c) 2026 PiotrTopa),
// verified against the car as esp1 / sat_id 300 on an ESP32-C6. Contract:
// that repo's docs/SATELLITES.md §3 (auth handshake) and §4 (BLE).
//
// Changes from the reference: the application payload is delegated to the
// app* hooks below (heater telemetry and commands), acks can be deferred until
// the heater board has answered, the link drops to a long connection interval
// after auth with short fast bursts around car traffic (SAT_BURST_*), payloads
// after auth go out as Write Commands (SAT_WRITE_NO_RSP), TX power and scan/adv
// timings come from config.h, and the LED is off by default.
//
// Mode A (default) "scanner satellite": GAP central. Duty-cycled passive scan for
// the car's service UUID, connect, MTU 247, LE Secure Connections bonding (Just
// Works), subscribe to TX (…0001), write a bare "\n" to RX (…0002) so prius-bled
// registers the link, then the auth handshake (SatelliteAuthClient).
// Mode B (SAT_MODE_BEACON=1) "beacon satellite": GAP peripheral + GATT server with
// the same UUIDs mirrored (TX notify = sat→car, RX write = car→sat), no address
// prefix; the car connects and runs the same handshake.
#pragma once

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <ArduinoJson.h>
#include <Ed25519.h>
#include <Preferences.h>
#include <mbedtls/base64.h>
#include <esp_random.h>
#include <freertos/stream_buffer.h>
#include <esp_task_wdt.h>
#include <esp_attr.h>
#include <nvs.h>
#include "nimble/nimble/host/include/host/ble_store.h"

// ─── application hooks (defined in the .ino) ────────────────────────────────
static void appFillStatus(JsonDocument& p);                 // "status" payload body
static bool appHandleCommand(const char* a, JsonObject d);  // true = app sends its own ack
static void appOnAuthenticated();

static const char* SERVICE_UUID = "580e04f7-d4c0-458b-b2e0-4ebb01a960c8";
static const char* TX_UUID      = "580e04f7-d4c0-458b-b2e0-4ebb01a90001";  // car→sat (mode A)
static const char* RX_UUID      = "580e04f7-d4c0-458b-b2e0-4ebb01a90002";  // sat→car (mode A)

static const uint32_t AUTH_WAIT_MS   = 90000;  // no auth_ok by then → drop the link
static const uint32_t BACKOFF_MIN_MS = 2000;
static const uint32_t BACKOFF_MAX_MS = 60000;
static const size_t   SAT_LINE_MAX   = 4096;
static const uint16_t WANT_MTU       = 247;
// A status (envelope + "\n" included) must fit one write / notification.
static_assert(SAT_STATUS_MAX_BYTES <= WANT_MTU - 3, "SAT_STATUS_MAX_BYTES exceeds one BLE write at MTU 247");

// ─── liveness (task watchdog) ───────────────────────────────────────────────
// satAlive() is called by the main loop task only, at genuine progress points:
// each loop() pass and each step of the scan / connect sequence. It feeds the
// task watchdog for that task and the timestamp the keeper task checks before
// it heart-beats the board on the loop's behalf.
static volatile uint32_t loopAliveAt = 0;
static void satAlive() {
  loopAliveAt = millis();
  esp_task_wdt_reset();
}

// ─── blocking BLE steps (guard + reset diagnostics) ─────────────────────────
// NimBLE-Arduino's blocking calls wait without a timeout of their own
// (connect: connect timeout x (1 + connect-fail retries); MTU / pairing /
// discovery / writes with response: until the stack's 30 s ATT/SMP timeout),
// i.e. as long as or longer than the 30 s task watchdog. Each blocking step is
// marked here; bleGuardTask aborts a step that overruns its own limit by
// cancelling the connect / dropping the link (the stack then completes the
// wait with an error), so a stalled car never trips the watchdog. The step is
// also kept in RTC memory that survives a reset: if the watchdog fires anyway
// (safety net), the next session reports e.g. rst "wdt@secure".
enum BleStep : uint8_t {
  STEP_LOOP = 0, STEP_SCAN, STEP_CONNECT, STEP_MTU, STEP_SECURE, STEP_DISCOVER, STEP_SUBSCRIBE,
  STEP_HELLO, STEP_WRITE, STEP_TEARDOWN, STEP_BOOT, STEP_COUNT
};
static const char* const STEP_NAMES[STEP_COUNT] = {
  "loop", "scan", "connect", "mtu", "secure", "discover", "subscribe", "hello", "write", "teardown", "boot"
};
struct StepRec { uint32_t magic; uint32_t step; uint32_t check; };
static const uint32_t STEP_MAGIC = 0x53415453;   // "SATS"
RTC_NOINIT_ATTR static StepRec rtcStep;
static volatile uint8_t bleStep = STEP_BOOT;
static volatile uint32_t bleStepAt = 0;
static int8_t prevBootStep = -1;                // step recorded when the previous boot ended

static void stepStore(uint8_t s) {
  rtcStep.magic = STEP_MAGIC;
  rtcStep.step = s;
  rtcStep.check = ~(STEP_MAGIC ^ s);
}
// First thing in setup(): pick up the step the previous run was in.
static void stepBootCapture() {
  if (rtcStep.magic == STEP_MAGIC && rtcStep.check == ~(STEP_MAGIC ^ rtcStep.step) && rtcStep.step < STEP_COUNT)
    prevBootStep = (int8_t)rtcStep.step;
  stepStore(STEP_BOOT);
}
static const char* prevStepName() { return prevBootStep >= 0 ? STEP_NAMES[prevBootStep] : nullptr; }

// Marks the start of a step (feeds the watchdog); returns the step it replaces.
static uint8_t stepSet(uint8_t s) {
  uint8_t prev = bleStep;
  bleStep = s;
  bleStepAt = millis();
  stepStore(s);
  satAlive();
  return prev;
}

// Limit per step before the guard aborts it (well under SAT_WDT_MS).
static uint32_t stepLimitMs(uint8_t s) {
  switch (s) {
    case STEP_SCAN:     return SAT_SCAN_MS + 4000;
    case STEP_CONNECT:  return SAT_CONNECT_TIMEOUT_MS + 4000;
    case STEP_MTU: case STEP_SECURE: case STEP_DISCOVER: case STEP_SUBSCRIBE:
    case STEP_HELLO: case STEP_WRITE:
      return SAT_BLE_STEP_MS;
    default:            return 0;  // loop / teardown (bounded) / boot: not guarded
  }
}
static void bleGuardAbort(uint8_t s);   // mode-specific

// ─── logging ────────────────────────────────────────────────────────────────
static void logf(const char* fmt, ...) {
#if SAT_LOG
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  uint32_t ms = millis();
  Serial.printf("[%6lu.%03lu] %s\n", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000), buf);
#else
  (void)fmt;
#endif
}

// ─── LED (optional) ─────────────────────────────────────────────────────────
static uint8_t ledState = 0;  // 0 idle, 1 linked (auth pending), 2 authenticated
static void ledShow() {
  if (SAT_LED_PIN < 0) return;
#if SAT_LED_RGB
  if (ledState == 2)       rgbLedWrite(SAT_LED_PIN, 0, 0, 12);    // dim blue: authenticated
  else if (ledState == 1)  rgbLedWrite(SAT_LED_PIN, 12, 8, 0);    // dim amber: link, no auth yet
  else                     rgbLedWrite(SAT_LED_PIN, 0, 0, 0);
#else
  pinMode(SAT_LED_PIN, OUTPUT);
  digitalWrite(SAT_LED_PIN, ledState == 2 ? HIGH : LOW);
#endif
}

// ─── crypto helpers ─────────────────────────────────────────────────────────
static String b64e(const uint8_t* data, size_t len) {
  size_t olen = 0;
  unsigned char out[200];
  if (mbedtls_base64_encode(out, sizeof out - 1, &olen, data, len) != 0) return String();
  out[olen] = 0;
  return String((const char*)out);
}
static int b64d(const char* text, uint8_t* out, size_t cap) {
  size_t olen = 0;
  if (!text) return -1;
  if (mbedtls_base64_decode(out, cap, &olen, (const unsigned char*)text, strlen(text)) != 0) return -1;
  return (int)olen;
}

// ─── provisioning / persisted state ─────────────────────────────────────────
static Preferences prefs;
static String certJson;           // compact JSON of our cert ("" = none)
static int32_t satId = PROV_SAT_ID;
static String ownAddr;            // upper-case, colon-separated (as BlueZ reports it)

static void loadState() {
  prefs.begin("prius-sat", false);
  String nvsFp = prefs.getString("fp", "");
  certJson = PROV_CERT_JSON;
  if (nvsFp == PROV_FP) {         // only trust NVS data written for this key
    String c = prefs.getString("cert", "");
    if (c.length()) certJson = c;
    satId = prefs.getInt("sat_id", PROV_SAT_ID);
  }
}
static void storeState(int32_t id, const String& cert) {
  prefs.putString("fp", PROV_FP);
  prefs.putInt("sat_id", id);
  if (cert.length()) prefs.putString("cert", cert);
}

// ─── auth (SatelliteAuthClient) ─────────────────────────────────────────────
static const char SAT_CONTEXT[] = "prius-sat-auth-v1";
static const char CAR_CONTEXT[] = "prius-car-auth-v1";
static uint8_t carNonce[32], satNonce[32];
static bool haveNonces = false;
static bool authenticated = false;
static volatile uint32_t lastCarRxMs = 0;   // last authenticated car message (car app heartbeat)

// MSG = "prius-sat-auth-v1" + car_nonce + sat_nonce + car_fp + sat_fp + transport
static size_t satMessage(uint8_t* m) {
  size_t n = 0;
  memcpy(m + n, SAT_CONTEXT, 17); n += 17;
  memcpy(m + n, carNonce, 32); n += 32;
  memcpy(m + n, satNonce, 32); n += 32;
  memcpy(m + n, PROV_CAR_FP, 26); n += 26;
  memcpy(m + n, PROV_FP, 26); n += 26;
  memcpy(m + n, PROV_TRANSPORT, 3); n += 3;
  return n;
}
// MSG2 = "prius-car-auth-v1" + sat_nonce + car_nonce + sat_fp + car_fp
static size_t carMessage(uint8_t* m) {
  size_t n = 0;
  memcpy(m + n, CAR_CONTEXT, 17); n += 17;
  memcpy(m + n, satNonce, 32); n += 32;
  memcpy(m + n, carNonce, 32); n += 32;
  memcpy(m + n, PROV_FP, 26); n += 26;
  memcpy(m + n, PROV_CAR_FP, 26); n += 26;
  return n;
}

// ─── link plumbing (shared by both modes) ───────────────────────────────────
static StreamBufferHandle_t rxStream;   // bytes from the car (BLE task → loop)
static String lineBuf;
static bool linkUp = false;
static uint32_t linkSince = 0, lastStatus = 0;
static bool wantDrop = false;           // loop asks the mode code to disconnect
static uint32_t dropBackoff = 0;        // extra backoff requested with the drop

static void dropLink(const char* why, uint32_t backoff = 0) {
  logf("dropping link: %s", why);
  wantDrop = true;
  dropBackoff = backoff;
}

static bool sendRaw(const uint8_t* data, size_t len);  // mode-specific
static void modeOnAuthenticated();                     // burst after auth (defined below)
static bool modeSetConn(bool fast);                    // mode-specific: request burst / long interval

// ─── connection interval bursts (SAT_BURST_*) ──────────────────────────────
static bool burstOn = false;            // burst parameters requested (and not yet dropped)
static uint32_t burstUntil = 0;
static uint32_t burstTryAt = 0;         // last parameter request (retry throttle)

static void burstReconcile() {
  if (!authenticated) return;
  uint32_t now = millis();
  bool want = SAT_BURST_MS > 0 && (int32_t)(burstUntil - now) > 0;
  if (want == burstOn || now - burstTryAt < 1000) return;
  burstTryAt = now;
  if (modeSetConn(want)) burstOn = want;
}

// Car traffic or a pending command / button event: fast interval for SAT_BURST_MS.
static void linkBurst() {
  if (!authenticated || SAT_BURST_MS == 0) return;
  burstUntil = millis() + SAT_BURST_MS;
  if (!burstOn) burstTryAt = 0;         // first request without the retry throttle
  burstReconcile();
}

static void sendPayload(JsonDocument& payload) {
  JsonDocument env;
  if (authenticated) env["id"] = satId;
  env["d"] = payload;
  String line;
  serializeJson(env, line);
  logf("TX> %s", line.c_str());
  line += '\n';
  if (!sendRaw((const uint8_t*)line.c_str(), line.length())) logf("send failed");
}

static void sendStatus() {
  if (!authenticated) return;
  JsonDocument p;
  p["a"] = "status";
  appFillStatus(p);             // everything else, sized to one write (protocol.h buildStatus)
  size_t n = statusWireBytes(satId, p);
  if (n > SAT_STATUS_MAX_BYTES) logf("status %u bytes > %u: two writes", (unsigned)n, (unsigned)SAT_STATUS_MAX_BYTES);
  sendPayload(p);
  lastStatus = millis();
}

static void sendAck(const char* cmd, bool ok, const char* err) {
  JsonDocument p;
  p["a"] = "ack";
  p["cmd"] = cmd;
  p["ok"] = ok;
  if (!ok && err) p["err"] = err;
  sendPayload(p);
}

static void onAuthChallenge(JsonObject d) {
  if ((d["v"] | 0) != 1) { dropLink("challenge version"); return; }
  const char* car = d["car"] | "";
  if (strcmp(car, PROV_CAR_FP) != 0) {
    logf("challenge from a foreign car %s (ours %s)", car, PROV_CAR_FP);
    dropLink("foreign car", BACKOFF_MAX_MS);
    return;
  }
  if (b64d(d["nonce"] | "", carNonce, sizeof carNonce) != 32) { dropLink("bad car nonce"); return; }
  esp_fill_random(satNonce, sizeof satNonce);
  haveNonces = true;
  uint8_t msg[160], sig[64];
  size_t n = satMessage(msg);
  uint32_t t0 = micros();
  Ed25519::sign(sig, PROV_PRIVKEY, PROV_PUBKEY, msg, n);
  logf("challenge from car %s, signed in %lu ms", car, (unsigned long)((micros() - t0) / 1000));
  JsonDocument p;
  p["a"] = "auth";
  p["v"] = 1;
  p["fp"] = PROV_FP;
  p["pubkey"] = PROV_PUBKEY_B64;
  if (certJson.length()) p["cert"] = serialized(certJson);
  else p["cert"] = nullptr;
  p["nonce"] = b64e(satNonce, 32);
  p["sig"] = b64e(sig, 64);
  sendPayload(p);
}

static void onAuthResult(JsonObject d) {
  const char* a = d["a"];
  if (strcmp(a, "auth_fail") == 0) {
    logf("AUTH FAILED: car refused: %s", (const char*)(d["why"] | "?"));
    dropLink("auth_fail", BACKOFF_MAX_MS);
    return;
  }
  if (!haveNonces) { logf("auth_ok before challenge, ignored"); return; }
  uint8_t sig[64], msg[160];
  if (b64d(d["sig"] | "", sig, sizeof sig) != 64) { dropLink("auth_ok: bad sig encoding"); return; }
  size_t n = carMessage(msg);
  if (!Ed25519::verify(sig, PROV_CAR_PUB, msg, n)) {
    logf("AUTH FAILED: car signature invalid (not our car)");
    dropLink("car signature invalid", BACKOFF_MAX_MS);
    return;
  }
  satId = d["sat_id"] | satId;
  String newCert;
  if (!d["cert"].isNull()) { serializeJson(d["cert"], newCert); certJson = newCert; }
  storeState(satId, newCert);
  authenticated = true;
  lastCarRxMs = millis();
  ledState = 2; ledShow();
  logf("AUTHENTICATED as sat_id %ld (car signature verified)%s", (long)satId,
       newCert.length() ? ", new cert stored" : "");
  modeOnAuthenticated();
  appOnAuthenticated();
  sendStatus();
}

static void handleLine(String line) {
#if !SAT_MODE_BEACON
  // TX address prefix "<17-char ADDR> <line>" (docs §4). Lines without a valid
  // prefix are taken as addressed to us (compat).
  if (line.length() >= 18 && line[17] == ' ' && line[2] == ':' && line[5] == ':' && line[14] == ':') {
    String dst = line.substring(0, 17);
    dst.toUpperCase();
    if (dst != ownAddr) { logf("RX (for %s, dropped)", dst.c_str()); return; }
    line = line.substring(18);
  }
#endif
  logf("RX< %s", line.c_str());
  JsonDocument doc;
  if (deserializeJson(doc, line)) { logf("non-JSON line ignored"); return; }
  JsonObject d = doc["d"].is<JsonObject>() ? doc["d"].as<JsonObject>() : doc.as<JsonObject>();
  const char* a = d["a"] | "";
  if (!authenticated) {
    if (strcmp(a, "auth") == 0) onAuthChallenge(d);
    else if (strcmp(a, "auth_ok") == 0 || strcmp(a, "auth_fail") == 0) onAuthResult(d);
    else logf("ignoring pre-auth '%s'", a);
    return;
  }
  lastCarRxMs = millis();               // any car message proves the car software is alive
  linkBurst();                          // car traffic: more is likely to follow
  if (strcmp(a, "ping") == 0) { JsonDocument p; p["a"] = "pong"; sendPayload(p); return; }
  if (strcmp(a, "pong") == 0 || strcmp(a, "ack") == 0) return;
  if (strcmp(a, "auth") == 0) { logf("re-auth requested"); authenticated = false; onAuthChallenge(d); return; }
  if (appHandleCommand(a, d)) return;   // app acks later (after the heater board answered)
  sendAck(a, false, "unknown command");
}

static void pumpRx() {
  uint8_t buf[256];
  size_t n;
  while ((n = xStreamBufferReceive(rxStream, buf, sizeof buf, 0)) > 0) {
    for (size_t i = 0; i < n; i++) {
      char c = (char)buf[i];
      if (c == '\n') {
        String line = lineBuf;
        lineBuf = "";
        line.trim();
        if (line.length()) handleLine(line);
      } else if (lineBuf.length() < SAT_LINE_MAX) {
        lineBuf += c;
      } else {
        lineBuf = "";
        dropLink("line too long");
      }
    }
  }
}

static void resetSession() {
  authenticated = false;
  burstOn = false;
  burstUntil = 0;
  haveNonces = false;
  lineBuf = "";
  xStreamBufferReset(rxStream);
  ledState = 0;
  ledShow();
}

static void sessionTick() {
  pumpRx();
  if (!linkUp) return;
  uint32_t now = millis();
  if (authenticated && now - lastStatus >= SAT_STATUS_MS) sendStatus();
  burstReconcile();             // drops back to the long interval when the burst is over
  if (!authenticated && now - linkSince >= AUTH_WAIT_MS) dropLink("no auth_ok within 90 s");
}

#if !SAT_MODE_BEACON
// ═══ Mode A: scanner satellite (GAP central, car = GATT server) ═════════════
static NimBLEClient* client = nullptr;
static NimBLERemoteCharacteristic* rxChr = nullptr;
static NimBLEAddress target;
static bool haveTarget = false;
static volatile bool disconnected = false;
static volatile int discReason = 0;
static uint32_t nextScanAt = 0;
static uint32_t backoff = BACKOFF_MIN_MS;

class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev->isAdvertisingService(NimBLEUUID(SERVICE_UUID))) return;
    String addr = dev->getAddress().toString().c_str();
    addr.toUpperCase();
    std::string name = dev->getName();
    bool exact = strlen(PROV_CAR_ADDR) && addr == PROV_CAR_ADDR;
    bool any = !strlen(PROV_CAR_ADDR);
    logf("seen car candidate %s name='%s' rssi %d%s", addr.c_str(), name.c_str(), dev->getRSSI(),
         exact ? " (provisioned car_addr)" : (any || name == "PRIUS") ? "" : " (not our car_addr, skipped)");
    if (exact || ((any || name == "PRIUS") && !haveTarget)) {
      target = dev->getAddress();
      haveTarget = true;
      if (exact || name == "PRIUS") NimBLEDevice::getScan()->stop();
    }
  }
  void onScanEnd(const NimBLEScanResults&, int reason) override {}
};

class ClientCb : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* c) override { logf("connected to %s", c->getPeerAddress().toString().c_str()); }
  void onConnectFail(NimBLEClient* c, int reason) override { logf("connect failed, reason %d", reason); }
  void onDisconnect(NimBLEClient* c, int reason) override {
    discReason = reason;
    disconnected = true;
  }
  void onAuthenticationComplete(NimBLEConnInfo& ci) override {
    logf("link security: encrypted=%d bonded=%d authenticated=%d keysize=%d", ci.isEncrypted(),
         ci.isBonded(), ci.isAuthenticated(), ci.getSecKeySize());
  }
  void onMTUChange(NimBLEClient* c, uint16_t mtu) override { logf("ATT MTU %u", mtu); }
  void onConfirmPasskey(NimBLEConnInfo& ci, uint32_t pin) override { NimBLEDevice::injectConfirmPasskey(ci, true); }
};

static void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  xStreamBufferSend(rxStream, data, len, 0);
}

static bool sendChunks(const uint8_t* data, size_t len);

static bool sendRaw(const uint8_t* data, size_t len) {
  if (!client || !client->isConnected() || !rxChr) return false;
  uint8_t prevStep = bleStep == STEP_LOOP ? stepSet(STEP_WRITE) : 0xFF;   // the hello keeps its own step
  bool ok = sendChunks(data, len);
  if (prevStep != 0xFF) stepSet(prevStep);
  return ok;
}

static bool sendChunks(const uint8_t* data, size_t len) {
  size_t chunk = client->getMTU() > 3 ? client->getMTU() - 3 : 20;
  // Before auth: Write Request (with response): reliable, and NimBLE re-secures
  // on insufficient-encryption; an unencrypted Write Command would be dropped
  // silently. After auth the link is encrypted, so Write Commands (no ATT
  // response, several per connection event) are safe; the link layer still
  // acknowledges every packet. A command the host cannot buffer is retried
  // briefly, then sent as a Write Request (order is kept: the stack sends in
  // queue order).
  bool noRsp = SAT_WRITE_NO_RSP && authenticated;
  for (size_t off = 0; off < len; off += chunk) {
    size_t n = min(chunk, len - off);
    bool ok = false;
    for (int t = 0; noRsp && !ok && t < 10; t++) {
      ok = rxChr->writeValue(data + off, n, false);
      if (!ok) delay(10);
    }
    if (!ok && !rxChr->writeValue(data + off, n, true)) return false;
  }
  return true;
}

// The satellite is the central, so it sets the parameters itself (no
// peripheral request involved).
static bool modeSetConn(bool fast) {
  if (!client || !client->isConnected()) return false;
  uint16_t lo = fast ? SAT_BURST_MIN : SAT_CONN_MIN, hi = fast ? SAT_BURST_MAX : SAT_CONN_MAX;
  bool ok = client->updateConnParams(lo, hi, 0, SAT_CONN_TIMEOUT);
  logf("connection interval -> %u..%u ms%s", (unsigned)(lo * 5 / 4), (unsigned)(hi * 5 / 4), ok ? "" : " (refused, will retry)");
  return ok;
}


static void scheduleRetry(uint32_t extra) {
  uint32_t wait = max(backoff, extra);
  nextScanAt = millis() + wait;
  logf("retry in %lu s", (unsigned long)(wait / 1000));
  backoff = min(backoff * 2, BACKOFF_MAX_MS);
}

static void teardown(const char* why) {
  stepSet(STEP_TEARDOWN);
  // disconnect() only starts the termination (isConnected() is false at once);
  // wait for the stack to release the handle so the next connect() is not
  // refused as "not disconnected". Bounded: the peer acks or the supervision
  // timeout (≤ 6 s) ends it; after 3 s we go on regardless.
  if (client && client->getConnHandle() != BLE_HS_CONN_HANDLE_NONE) client->disconnect();
  uint32_t t0 = millis();
  while (client && client->getConnHandle() != BLE_HS_CONN_HANDLE_NONE && millis() - t0 < 3000) delay(10);
  stepSet(STEP_LOOP);
  if (linkUp) logf("link down (%s)", why);
  linkUp = false;
  rxChr = nullptr;
  resetSession();
}

// ─── bond hygiene ───────────────────────────────────────────────────────────
// The satellite keeps one bond: the car's. NimBLE-Arduino 2.5.2's NVS store
// (ble_store_nvs.c ble_store_config_persist_*_secs) mirrors bond changes to NVS
// by comparing entry *counts* only: a pairing that replaces the keys of a peer
// it already has an entry for (same count) updates RAM but never NVS. The new
// link works until the next reset, which restores the old LTK — the car then
// sees "MIC failure" on every reconnect. bondNvsSync() catches that after each
// secured connection and re-writes the entry so NVS holds the key in use.
static uint8_t encFails = 0;     // consecutive encryption failures with a stored bond

static String addrStr(const ble_addr_t& a) {
  char b[18];
  snprintf(b, sizeof b, "%02X:%02X:%02X:%02X:%02X:%02X", a.val[5], a.val[4], a.val[3], a.val[2], a.val[1], a.val[0]);
  return String(b);
}

// Is this LTK stored in NVS for `a` under `prefix` (peer_sec / our_sec)?
static bool nvsHasKey(const char* prefix, const ble_addr_t& a, const uint8_t* ltk) {
  nvs_handle_t h;
  if (nvs_open("nimble_bond", NVS_READONLY, &h) != ESP_OK) return false;
  bool found = false;
  for (int i = 1; i <= 8 && !found; i++) {
    char key[16];
    snprintf(key, sizeof key, "%s_%d", prefix, i);
    ble_store_value_sec v;
    size_t n = sizeof v;
    if (nvs_get_blob(h, key, &v, &n) == ESP_OK && n == sizeof v && v.peer_addr.type == a.type &&
        !memcmp(v.peer_addr.val, a.val, 6) && v.ltk_present && !memcmp(v.ltk, ltk, 16))
      found = true;
  }
  nvs_close(h);
  return found;
}

static void bondNvsSync(const ble_addr_t& a) {
  ble_store_key_sec k = {};
  k.peer_addr = a;
  ble_store_value_sec peer, our;
  bool hp = ble_store_read_peer_sec(&k, &peer) == 0 && peer.ltk_present;
  bool ho = ble_store_read_our_sec(&k, &our) == 0 && our.ltk_present;
  if (!hp && !ho) return;
  bool okp = !hp || nvsHasKey("peer_sec", a, peer.ltk);
  bool oko = !ho || nvsHasKey("our_sec", a, our.ltk);
  if (okp && oko) return;
  logf("bond %s: the key in use is not in NVS (NimBLE missed an in-place re-key): re-persisting",
       addrStr(a).c_str());
  ble_store_util_delete_peer(&a);
  int ro = ho ? ble_store_write_our_sec(&our) : 0;
  int rp = hp ? ble_store_write_peer_sec(&peer) : 0;
  bool ok = (!hp || nvsHasKey("peer_sec", a, peer.ltk)) && (!ho || nvsHasKey("our_sec", a, our.ltk));
  logf("bond %s re-persisted: %s (rc %d/%d)", addrStr(a).c_str(), ok ? "ok" : "FAILED", ro, rp);
}

static bool deleteBondOf(const NimBLEAddress& a) {
  if (NimBLEDevice::deleteBond(a)) return true;
  return ble_store_util_delete_peer(a.getBase()) == 0;   // host not enabled yet: store only
}

// Delete every bond except `keep` (nullptr = all).
static void bondsKeepOnly(const NimBLEAddress* keep, const char* why) {
  for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
    NimBLEAddress b = NimBLEDevice::getBondedAddress(i);
    if (keep && b == *keep) continue;
    logf("deleting bond %s (%s)", b.toString().c_str(), why);
    deleteBondOf(b);
  }
}

// Boot: more than one bond = leftovers (old bench peers, a laptop that played
// the car with its address). Keep the provisioned car's, drop the rest.
static void bondBootCheck() {
  int n = NimBLEDevice::getNumBonds();
  if (n <= 1) return;
  if (strlen(PROV_CAR_ADDR)) {
    NimBLEAddress car(std::string(PROV_CAR_ADDR), BLE_ADDR_PUBLIC);
    bondsKeepOnly(&car, "more than one bond: keeping only the car's");
  } else {
    bondsKeepOnly(nullptr, "more than one bond and no provisioned car_addr");
  }
  logf("%d bond(s) left", NimBLEDevice::getNumBonds());
}

// Encryption with the stored bond failed. The car answers a stale LTK with a
// MIC failure and drops the link, which the satellite sees as a supervision
// timeout (err 520 = 0x208) rather than an error code; an LTK the car does
// not have is "key missing" (0x206, NimBLE drops its bond itself). After
// SAT_BOND_HEAL_FAILS such failures in a row the bond is deleted so the next
// attempt pairs afresh (the car accepts that while its pairing window is open,
// or during prius-bled's re-pair grant after it saw the same failures).
static void bondEncFailed(const NimBLEAddress& a, int err) {
  if (!NimBLEDevice::isBonded(a)) { encFails = 0; return; }
  encFails++;
  logf("encryption with the stored bond failed (err %d, %u/%u in a row)", err, (unsigned)encFails,
       (unsigned)SAT_BOND_HEAL_FAILS);
  if (encFails < SAT_BOND_HEAL_FAILS) return;
  encFails = 0;
  logf("bond with %s looks stale: deleting it; the next attempt pairs afresh (car pairing window or its "
       "automatic re-pair grant)", a.toString().c_str());
  deleteBondOf(a);
}

static bool connectCar() {
  bool bonded = NimBLEDevice::isBonded(target);
  logf("connecting to %s (bonded: %s)", target.toString().c_str(), bonded ? "yes" : "no");
  disconnected = false;
  // Fast parameters for setup and the handshake; slowed down after auth.
  client->setConnectionParams(24, 40, 0, 400);  // 30–50 ms, 4 s supervision
  stepSet(STEP_CONNECT);
  if (!client->connect(target, true, false, true)) {
    logf("connect failed (err %d)", client->getLastError());
    return false;
  }
  stepSet(STEP_MTU);
  if (client->getMTU() < WANT_MTU) client->exchangeMTU();
  logf("ATT MTU %u", client->getMTU());
  // The car's characteristics are encrypt-only: secure the link up front. The
  // car accepts a *new* bond only while its pairing window is open.
  stepSet(STEP_SECURE);
  if (!client->secureConnection()) {
    int err = client->getLastError();
    logf("pairing/encryption failed (err %d): car pairing window closed, or bond lost on one side", err);
    if (bonded) bondEncFailed(target, err);
    return false;
  }
  encFails = 0;
  {
    NimBLEConnInfo ci = client->getConnInfo();
    NimBLEAddress id = ci.getIdAddress();
    bondNvsSync(*id.getBase());
    if (NimBLEDevice::getNumBonds() > 1) bondsKeepOnly(&id, "keeping only the car's bond");
  }
  stepSet(STEP_DISCOVER);
  NimBLERemoteService* svc = client->getService(SERVICE_UUID);
  if (!svc) { logf("car service not found"); return false; }
  NimBLERemoteCharacteristic* tx = svc->getCharacteristic(TX_UUID);
  rxChr = svc->getCharacteristic(RX_UUID);
  if (!tx || !rxChr) { logf("TX/RX characteristic missing"); return false; }
  stepSet(STEP_SUBSCRIBE);
  if (!tx->subscribe(true, onNotify, true)) { logf("subscribe to TX failed"); return false; }
  logf("subscribed to TX");
  resetSession();
  linkUp = true;
  linkSince = millis();
  ledState = 1; ledShow();
  // prius-bled counts a central as a satellite link at its first RX write.
  stepSet(STEP_HELLO);
  if (!sendRaw((const uint8_t*)"\n", 1)) { logf("hello write failed"); return false; }
  stepSet(STEP_LOOP);
  logf("link up (hello written), waiting for the car's auth challenge");
  return true;
}

// Guard task: runs while the loop task is blocked in a step (see stepSet()).
// The actions make the stack finish the loop's wait with an error through its
// normal event path: cancel a pending connect, terminate a connection, end a
// scan.
static void bleGuardAbort(uint8_t s) {
  if (s == STEP_SCAN) { NimBLEDevice::getScan()->stop(); return; }
  if (s == STEP_CONNECT && !client->isConnected()) { client->cancelConnect(); return; }
  if (client->getConnHandle() != BLE_HS_CONN_HANDLE_NONE) client->disconnect();
}

static void modeSetup() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(new ScanCb(), false);
  scan->setActiveScan(SAT_ACTIVE_SCAN);
  scan->setInterval(100);
  scan->setWindow(100);   // 100 % duty inside the burst; the burst itself is duty-cycled
  scan->setDuplicateFilter(1);
  client = NimBLEDevice::createClient();
  client->setClientCallbacks(new ClientCb(), true);
  // The car advertises every 10–10.24 s with ACC off: an initiator only gets a
  // chance at the next ADV_IND, so the connect timeout must exceed that interval.
  client->setConnectTimeout(SAT_CONNECT_TIMEOUT_MS);
  // No stack-internal retries after a 0x3e (connection failed to be
  // established): connect() would block up to 3 x 15 s, past the watchdog.
  // modeLoop's own retry (scan + backoff) takes over.
  client->setConnectRetries(0);
}

// Non-blocking except for the scan burst and the connect sequence.
static void modeLoop() {
  if (linkUp || client->isConnected()) {
    if (disconnected) {
      logf("disconnected, reason 0x%x", discReason);
      teardown("peer");
      scheduleRetry(0);
      return;
    }
    if (wantDrop) {
      wantDrop = false;
      teardown("dropped");
      scheduleRetry(dropBackoff);
      return;
    }
    sessionTick();
    if (authenticated) backoff = BACKOFF_MIN_MS;
    return;
  }
  if ((int32_t)(millis() - nextScanAt) < 0) return;
  haveTarget = false;
  logf("scanning %lu ms (%s) for %s%s%s", (unsigned long)SAT_SCAN_MS, SAT_ACTIVE_SCAN ? "active" : "passive",
       SERVICE_UUID, strlen(PROV_CAR_ADDR) ? " car_addr " : "", PROV_CAR_ADDR);
  NimBLEDevice::getScan()->clearResults();
  stepSet(STEP_SCAN);
  NimBLEDevice::getScan()->getResults(SAT_SCAN_MS, false);
  stepSet(STEP_LOOP);
  NimBLEDevice::getScan()->clearResults();
  static uint16_t misses = 0;
  if (!haveTarget) {
    // Car computer off or away: after a while scan less often (power).
    if (misses < 0xFFFF) misses++;
    uint32_t period = misses > SAT_SCAN_SLOW_AFTER ? SAT_SCAN_PERIOD_SLOW_MS : SAT_SCAN_PERIOD_MS;
    nextScanAt = millis() + (period - SAT_SCAN_MS);
    return;
  }
  misses = 0;
  if (!connectCar()) {
    teardown("setup failed");
    scheduleRetry(0);
  }
}

#else
// ═══ Mode B: beacon satellite (GAP peripheral, satellite = GATT server) ═════
// Mirrored roles: TX (…0001, notify) = sat→car, RX (…0002, write) = car→sat.
static NimBLEServer* server = nullptr;
static NimBLECharacteristic* txChr = nullptr;
static volatile bool connEvent = false, discEvent = false;
static volatile uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t peerMtu = 23;

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo& ci) override {
    connHandle = ci.getConnHandle();
    connEvent = true;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo& ci, int reason) override { discEvent = true; }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo&) override { peerMtu = mtu; }
  void onAuthenticationComplete(NimBLEConnInfo& ci) override {
    logf("link security: encrypted=%d bonded=%d", ci.isEncrypted(), ci.isBonded());
  }
  void onConfirmPassKey(NimBLEConnInfo& ci, uint32_t) override { NimBLEDevice::injectConfirmPasskey(ci, true); }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    xStreamBufferSend(rxStream, v.data(), v.length(), 0);
  }
};

static bool sendRaw(const uint8_t* data, size_t len) {
  if (!linkUp || !txChr) return false;
  size_t chunk = peerMtu > 3 ? peerMtu - 3 : 20;
  for (size_t off = 0; off < len; off += chunk) {
    size_t n = min(chunk, len - off);
    txChr->setValue(data + off, n);
    if (!txChr->notify(connHandle)) return false;
    delay(5);
  }
  return true;
}

// The car (central) owns the connection parameters; ask for burst / long ones.
static bool modeSetConn(bool fast) {
  if (!server || connHandle == BLE_HS_CONN_HANDLE_NONE) return false;
  uint16_t lo = fast ? SAT_BURST_MIN : SAT_CONN_MIN, hi = fast ? SAT_BURST_MAX : SAT_CONN_MAX;
  server->updateConnParams(connHandle, lo, hi, 0, SAT_CONN_TIMEOUT);
  logf("connection interval request %u..%u ms", (unsigned)(lo * 5 / 4), (unsigned)(hi * 5 / 4));
  return true;
}


static void startAdvertising() {
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->reset();
  adv->addServiceUUID(SERVICE_UUID);
  NimBLEAdvertisementData sr;
  sr.setName(PROV_NAME);
  adv->setScanResponseData(sr);
  adv->enableScanResponse(true);
  adv->setMinInterval(SAT_ADV_MIN);
  adv->setMaxInterval(SAT_ADV_MAX);
  adv->start();
  logf("advertising %s as '%s'", SERVICE_UUID, PROV_NAME);
}

static void modeSetup() {
  server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  server->advertiseOnDisconnect(false);
  NimBLEService* svc = server->createService(SERVICE_UUID);
  txChr = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ |
                                                 NIMBLE_PROPERTY::READ_ENC);
  NimBLECharacteristic* rx = svc->createCharacteristic(
      RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE_ENC);
  rx->setCallbacks(new RxCb());
  svc->start();
  startAdvertising();
}

static void bleGuardAbort(uint8_t) {}   // beacon mode has no blocking steps

static void modeLoop() {
  if (connEvent) {
    connEvent = false;
    resetSession();
    linkUp = true;
    linkSince = millis();
    peerMtu = server->getPeerMTU(connHandle);
    ledState = 1; ledShow();
    logf("car connected (handle %u, MTU %u), waiting for the auth challenge", connHandle, peerMtu);
  }
  if (discEvent) {
    discEvent = false;
    logf("link down");
    linkUp = false;
    connHandle = BLE_HS_CONN_HANDLE_NONE;
    resetSession();
    startAdvertising();
  }
  if (wantDrop) {
    wantDrop = false;
    server->disconnect(connHandle);
  }
  sessionTick();
}
#endif

// After the handshake the link still runs at the setup parameters (30–50 ms):
// that counts as the first burst (the car may have commands queued from the
// link gap). sessionTick → burstReconcile drops to the long interval after
// SAT_BURST_MS and retries until the stack takes the request.
static void modeOnAuthenticated() {
  burstOn = true;
  burstUntil = millis() + SAT_BURST_MS;
  burstTryAt = 0;
}

// Car link gone (or never authenticated). Read from the keeper task too.
static bool carSilent() {
  return SAT_CAR_SILENCE_MS && authenticated && millis() - lastCarRxMs > SAT_CAR_SILENCE_MS;
}
static bool carLinkLost() {
#if SAT_MODE_BEACON
  return !authenticated || discEvent || carSilent();
#else
  return !authenticated || disconnected || carSilent();
#endif
}

static void bleGuardTask(void*) {
  uint32_t abortedAt = 0;         // bleStepAt of the step instance already acted on
  bool aborted = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    uint32_t at = bleStepAt;
    uint8_t s = bleStep;
    uint32_t limit = stepLimitMs(s);
    if (!limit || millis() - at < limit || (aborted && abortedAt == at)) continue;
    aborted = true;
    abortedAt = at;
    logf("BLE step '%s' stuck for %lu s: aborting it (watchdog %lu s)", STEP_NAMES[s],
         (unsigned long)((millis() - at) / 1000), (unsigned long)(SAT_WDT_MS / 1000));
    bleGuardAbort(s);
  }
}

// ─── BLE bring-up ───────────────────────────────────────────────────────────
static void linkSetup() {
  rxStream = xStreamBufferCreate(8192, 1);
  ledShow();
  loadState();
  uint8_t derived[32];
  Ed25519::derivePublicKey(derived, PROV_PRIVKEY);
  bool keyOk = memcmp(derived, PROV_PUBKEY, 32) == 0;
  logf("name %s sat_id %ld fp %s car %s cert %s key %s", PROV_NAME, (long)satId, PROV_FP, PROV_CAR_FP,
       certJson.length() ? "yes" : "NO", keyOk ? "ok" : "MISMATCH (bad provision.h)");

  NimBLEDevice::init(SAT_MODE_BEACON ? PROV_NAME : "");
  NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);
  NimBLEDevice::setPower(SAT_BLE_TX_DBM);
  NimBLEDevice::setMTU(WANT_MTU);
  NimBLEDevice::setSecurityAuth(true, false, true);           // bond, no MITM, LE Secure Connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);  // Just Works
  NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  ownAddr = NimBLEDevice::getAddress().toString().c_str();
  ownAddr.toUpperCase();
  logf("own BLE address %s (public), %d bond(s) in NVS, TX %d dBm", ownAddr.c_str(),
       NimBLEDevice::getNumBonds(), (int)SAT_BLE_TX_DBM);
#if !SAT_MODE_BEACON
  bondBootCheck();
#endif
  modeSetup();
  stepSet(STEP_LOOP);
  xTaskCreate(bleGuardTask, "ble-guard", 3072, nullptr, 2, nullptr);
}
