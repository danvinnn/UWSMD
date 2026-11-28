#include "hmi_server.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include <WebSocketsServer.h>
#include <esp_random.h>
#include <mbedtls/md.h>

#include "axis.h"
#include "config.h"
#include "controller.h"
#include "events.h"
#include "net.h"
#include "status_leds.h"

namespace HmiServer {
namespace {

using Fault = TB67S128::Fault;

WebSocketsServer ws(HMI_WS_PORT);

struct Session {
  bool open = false;
  bool authed = false;
  char nonce[33] = {};
};
Session sessions[WEBSOCKETS_SERVER_CLIENT_MAX];

char pairingPin[7] = {};
uint8_t authFails = 0;
uint32_t lockedUntil = 0;
bool started = false;
int8_t jogOwner = -1;
uint32_t lastState = 0;
uint32_t sentSettingsVersion = 0;

// --- Helpers ----------------------------------------------------------------

void makeNonce(char out[33]) {
  for (int i = 0; i < 4; i++) snprintf(out + i * 8, 9, "%08lx", (unsigned long)esp_random());
}

void hmacHex(const char *key, const char *msg, char out[65]) {
  uint8_t mac[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char *)key, strlen(key));
  mbedtls_md_hmac_update(&ctx, (const unsigned char *)msg, strlen(msg));
  mbedtls_md_hmac_finish(&ctx, mac);
  mbedtls_md_free(&ctx);
  for (int i = 0; i < 32; i++) snprintf(out + i * 2, 3, "%02x", mac[i]);
}

bool equalsConstTime(const char *a, const char *b, size_t n) {
  uint8_t d = 0;
  for (size_t i = 0; i < n; i++) d |= uint8_t(a[i] ^ b[i]);
  return d == 0;
}

void send(uint8_t num, const JsonDocument &doc) {
  String s;
  serializeJson(doc, s);
  ws.sendTXT(num, s);
}

void broadcast(const JsonDocument &doc) {
  String s;
  serializeJson(doc, s);
  for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++)
    if (sessions[i].authed) ws.sendTXT(i, s);
}

const char *faultCode(Fault f) {
  switch (f) {
    case Fault::OpenLoad: return "opd";
    case Fault::OverCurrent: return "isd";
    case Fault::ThermalShutdown: return "tsd";
    default: return "none";
  }
}

void fillEvent(JsonObject o, const Events::Entry &e) {
  o["up"] = e.ms;
  o["lvl"] = Events::levelName(e.level);
  o["code"] = e.code;
  o["msg"] = e.msg;
}

// --- Outgoing ---------------------------------------------------------------

void sendHello(uint8_t num) {
  makeNonce(sessions[num].nonce);
  JsonDocument d;
  d["t"] = "hello";
  d["api"] = 1;
  d["id"] = Net::deviceId();
  d["name"] = Net::hostname();
  d["fw"] = FW_VERSION;
  d["nonce"] = sessions[num].nonce;
  send(num, d);
}

void fillState(JsonDocument &d) {
  const Controller::Status s = Controller::status();
  const bool portal = Net::state() == Net::State::Portal;
  d["t"] = "state";
  d["up"] = millis();

  JsonObject drv = d["drv"].to<JsonObject>();
  drv["awake"] = s.awake;
  drv["en"] = s.outputsEnabled;
  drv["fault"] = faultCode(s.fault);
  drv["dac"] = s.dacOk;
  drv["iset"] = s.currentSet;
  drv["amps"] = serialized(String(s.amps, 3));
  drv["stored"] = serialized(String(s.storedAmps, 3));
  drv["vref"] = serialized(String(s.vref, 3));
  drv["code"] = s.dacCode;
  drv["mode"] = Controller::stepMode();

  JsonObject ax = d["ax"].to<JsonObject>();
  ax["pos"] = serialized(String(Axis::positionMm(), 4));
  ax["tgt"] = serialized(String(Axis::targetMm(), 4));
  ax["spd"] = serialized(String(Axis::speedMms(), 2));
  ax["moving"] = s.moving;
  ax["homed"] = Axis::homed();
  ax["estop"] = Axis::estopped();
  ax["jog"] = Axis::jogging();

  const StatusLeds::Patterns p = StatusLeds::patternsFor(s, portal);
  JsonArray led = d["led"].to<JsonArray>();
  for (auto pat : p.led) led.add(StatusLeds::patternName(pat));

  JsonObject net = d["net"].to<JsonObject>();
  net["rssi"] = Net::rssi();
  net["ssid"] = Net::ssid();
  net["ip"] = Net::ip();
  net["clients"] = clientCount();
}

void fillSettings(JsonDocument &d) {
  const Axis::Settings &c = Axis::settings();
  d["t"] = "settings";
  d["lead"] = c.leadMm;
  d["spr"] = c.fullStepsPerRev;
  d["stroke"] = c.strokeMm;
  d["vmax"] = c.maxSpeed;
  d["accel"] = c.accel;
  d["mode"] = c.stepMode;
  d["limits"] = c.softLimits;
  d["spm"] = Axis::stepsPerMm();
  d["vcap"] = Axis::speedCap();
  d["imin"] = MIN_CURRENT_AMPS;
  d["imax"] = MAX_CURRENT_AMPS;

  // Drive setup and the limits it gives at the present current.
  const DriveModel::Setup &dr = Axis::drive();
  d["vsup"] = dr.supplyV;
  d["load"] = dr.loadKg;
  d["vert"] = dr.vertical;
  const DriveModel::Limits lim = Axis::limits();
  JsonObject l = d["lim"].to<JsonObject>();
  l["known"] = lim.known;
  l["corner"] = lim.cornerMms;
  l["vmax"] = lim.speedMms;
  l["accel"] = lim.accelMms2;
  l["tq"] = lim.torqueNm;
  l["need"] = lim.loadNm;
  l["hold"] = lim.canHold;
  JsonObject sup = d["supply"].to<JsonObject>();
  sup["min"] = SUPPLY_MIN_V;
  sup["max"] = SUPPLY_MAX_V;
  sup["warn"] = SUPPLY_WARN_V;
  sup["maxkg"] = DRIVE_MAX_LOAD_KG;
}

void sendWelcome(uint8_t num) {
  JsonDocument d;
  d["t"] = "auth";
  d["ok"] = true;
  send(num, d);

  d.clear();
  fillSettings(d);
  send(num, d);

  d.clear();
  d["t"] = "evlog";
  d["up"] = millis();
  JsonArray items = d["items"].to<JsonArray>();
  for (size_t i = 0; i < Events::count(); i++) fillEvent(items.add<JsonObject>(), Events::at(i));
  send(num, d);

  d.clear();
  fillState(d);
  send(num, d);
}

void onEvent(const Events::Entry &e) {
  if (!started) return;
  JsonDocument d;
  d["t"] = "ev";
  fillEvent(d.as<JsonObject>(), e);
  broadcast(d);
}

// --- Incoming ---------------------------------------------------------------

void handleAuth(uint8_t num, JsonDocument &in) {
  Session &s = sessions[num];
  JsonDocument out;
  out["t"] = "auth";
  const uint32_t now = millis();
  if (int32_t(lockedUntil - now) > 0) {
    out["ok"] = false;
    out["msg"] = "Too many wrong PINs; try again shortly";
    out["locked"] = (lockedUntil - now + 999) / 1000;
  } else {
    char expected[65];
    hmacHex(pairingPin, s.nonce, expected);
    const char *mac = in["mac"] | "";
    if (strlen(mac) == 64 && equalsConstTime(mac, expected, 64)) {
      s.authed = true;
      authFails = 0;
      Events::post(Events::Level::Info, "hmi", "HMI paired (client %u)", num);
      sendWelcome(num);
      return;
    }
    out["ok"] = false;
    out["msg"] = "Incorrect PIN";
    if (++authFails >= HMI_AUTH_MAX_FAILS) {
      authFails = 0;
      lockedUntil = now + HMI_AUTH_LOCKOUT_MS;
      out["locked"] = HMI_AUTH_LOCKOUT_MS / 1000;
      Events::post(Events::Level::Warn, "auth", "HMI pairing locked: too many wrong PINs");
    }
  }
  makeNonce(s.nonce);  // a fresh challenge for every attempt
  out["nonce"] = s.nonce;
  send(num, out);
}

Result applySettingsFrom(JsonDocument &in) {
  Axis::Settings s = Axis::settings();
  if (in["lead"].is<float>()) s.leadMm = in["lead"];
  if (in["spr"].is<int>()) s.fullStepsPerRev = in["spr"];
  if (in["stroke"].is<float>()) s.strokeMm = in["stroke"];
  if (in["vmax"].is<float>()) s.maxSpeed = in["vmax"];
  if (in["accel"].is<float>()) s.accel = in["accel"];
  if (in["mode"].is<int>()) s.stepMode = in["mode"];
  if (in["limits"].is<bool>()) s.softLimits = in["limits"];
  DriveModel::Setup dr = Axis::drive();
  if (in["vsup"].is<float>()) dr.supplyV = in["vsup"];
  if (in["load"].is<float>()) dr.loadKg = in["load"];
  if (in["vert"].is<bool>()) dr.vertical = in["vert"];
  return Axis::applyAll(s, dr);
}

Result dispatch(uint8_t num, const String &c, JsonDocument &in) {
  const float v = in["v"] | NAN;
  if (c == "current") return Controller::setCurrent(v);
  if (c == "enable") {
    if (Axis::estopped()) return Result::fail("Emergency stop active; press RESET");
    return Controller::enableOutputs();
  }
  if (c == "disable") {
    Axis::stop();
    Controller::disableOutputs();
    return Result::okay("outputs disabled");
  }
  if (c == "estop") {
    Axis::estop();
    return Result::okay("emergency stop");
  }
  if (c == "reset") return Axis::reset();
  if (c == "stop") {
    Axis::stop();
    return Result::okay("stopping");
  }
  if (c == "jog") {
    jogOwner = num;
    return Axis::jog(int8_t(in["dir"] | 0), v);
  }
  if (c == "jogstop") {
    Axis::jogStop();
    return Result::okay("jog stopped");
  }
  if (c == "moveto") return isnan(v) ? Result::fail("missing position") : Axis::moveToMm(v);
  if (c == "moveby") return isnan(v) ? Result::fail("missing distance") : Axis::moveByMm(v);
  if (c == "home") return Axis::setHome();
  if (c == "wake") {
    Controller::setAwake(true);
    return Result::okay("driver awake");
  }
  if (c == "sleep") {
    Axis::stop();
    Controller::setAwake(false);
    return Result::okay("driver in standby");
  }
  if (c == "set") return applySettingsFrom(in);
  return Result::fail("unknown command");
}

void handleCommand(uint8_t num, JsonDocument &in) {
  JsonDocument out;
  out["t"] = "ack";
  out["id"] = in["id"] | 0;
  if (!sessions[num].authed) {
    out["ok"] = false;
    out["msg"] = "not paired";
    send(num, out);
    return;
  }
  const String c = in["c"] | "";
  // The portal can drop the link, so acknowledge it before starting it.
  if (c == "wifi_setup") {
    out["ok"] = true;
    out["msg"] = strf("setup portal opening: join \"%s\"", Net::apName());
    send(num, out);
    Net::startPortal();
    return;
  }
  const Result r = dispatch(num, c, in);
  out["ok"] = r.ok;
  out["msg"] = r.msg;
  send(num, out);
}

void onWs(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) return;
  switch (type) {
    case WStype_CONNECTED:
      sessions[num] = Session();
      sessions[num].open = true;
      sendHello(num);
      break;
    case WStype_DISCONNECTED:
      if (sessions[num].authed) Events::post(Events::Level::Info, "hmi", "HMI disconnected (client %u)", num);
      sessions[num] = Session();
      if (jogOwner == num) {
        Axis::jogStop();  // dead-man: never keep jogging for a client that is gone
        jogOwner = -1;
      }
      break;
    case WStype_TEXT: {
      JsonDocument in;
      if (deserializeJson(in, payload, len)) return;
      const char *t = in["t"] | "";
      if (!strcmp(t, "auth")) handleAuth(num, in);
      else if (!strcmp(t, "cmd")) handleCommand(num, in);
      else if (!strcmp(t, "ping")) {
        JsonDocument out;
        out["t"] = "pong";
        out["ts"] = in["ts"];
        send(num, out);
      }
      break;
    }
    default:
      break;
  }
}

void savePin() {
  Preferences p;
  if (!p.begin("hmi", false)) return;
  p.putString("pin", pairingPin);
  p.end();
}

}  // namespace

void begin() {
  Preferences p;
  String stored;
  if (p.begin("hmi", true)) {
    stored = p.getString("pin", "");
    p.end();
  }
  if (stored.length() == 6) strlcpy(pairingPin, stored.c_str(), sizeof pairingPin);
  else {
    snprintf(pairingPin, sizeof pairingPin, "%06lu", (unsigned long)(esp_random() % 1000000UL));
    savePin();
  }
  Events::setListener(onEvent);
}

void loop() {
  if (!started) {
    // Start once the network stack is up (station or setup AP).
    ws.begin();
    ws.onEvent(onWs);
    ws.enableHeartbeat(2000, 1500, 2);  // drops dead clients -> stops their jog
    started = true;
  }
  ws.loop();

  const uint32_t now = millis();
  if (now - lastState >= HMI_STATE_PERIOD_MS && clientCount()) {
    lastState = now;
    JsonDocument d;
    fillState(d);
    broadcast(d);
  }
  if (sentSettingsVersion != Axis::settingsVersion()) {
    sentSettingsVersion = Axis::settingsVersion();
    JsonDocument d;
    fillSettings(d);
    broadcast(d);
  }
}

const char *pin() { return pairingPin; }

void newPin() {
  snprintf(pairingPin, sizeof pairingPin, "%06lu", (unsigned long)(esp_random() % 1000000UL));
  savePin();
  Net::setPairingPin(pairingPin);
  for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++)
    if (sessions[i].open) ws.disconnect(i);
  Events::post(Events::Level::Info, "pin", "New HMI pairing PIN generated; HMIs must pair again");
}

uint8_t clientCount() {
  uint8_t n = 0;
  for (const auto &s : sessions) n += s.authed;
  return n;
}

}  // namespace HmiServer
