#include "net.h"

#include <ESPmDNS.h>
#include <WiFi.h>
#include <WiFiManager.h>

#include "config.h"
#include "events.h"

namespace Net {
namespace {

using Events::Level;

WiFiManager wm;
State st = State::Connecting;
uint32_t stateSince = 0;
uint32_t lostSince = 0;
bool portalOnDemand = false;  // opened by the user, not by a connection failure
bool mdnsUp = false;
uint32_t lastTxtUpdate = 0;
uint32_t bootPressedSince = 0;
bool bootHandled = false;

char id[7];
char host[16];
char ap[24];
char pinHtml[200];
WiFiManagerParameter *pinNote = nullptr;

void enter(State s) {
  st = s;
  stateSince = millis();
}

void startMdns() {
  if (mdnsUp) MDNS.end();
  mdnsUp = MDNS.begin(host);
  if (!mdnsUp) {
    Events::post(Level::Warn, "mdns", "mDNS failed to start; connect to %s by IP",
                 WiFi.localIP().toString().c_str());
    return;
  }
  MDNS.addService("stepperhmi", "tcp", HMI_WS_PORT);
  MDNS.addServiceTxt("stepperhmi", "tcp", "id", (const char *)id);
  MDNS.addServiceTxt("stepperhmi", "tcp", "name", (const char *)host);
  MDNS.addServiceTxt("stepperhmi", "tcp", "fw", FW_VERSION);
  MDNS.addServiceTxt("stepperhmi", "tcp", "rssi", String(WiFi.RSSI()).c_str());
  lastTxtUpdate = millis();
}

void goOnline() {
  if (wm.getConfigPortalActive()) wm.stopConfigPortal();
  WiFi.mode(WIFI_STA);
  enter(State::Online);
  lostSince = 0;
  startMdns();
  Events::post(Level::Info, "wifi", "WiFi connected to \"%s\": %s (%s.local), %d dBm",
               WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), host, WiFi.RSSI());
}

void openPortal(bool onDemand, bool withTimeout) {
  portalOnDemand = onDemand;
  wm.setConfigPortalTimeout(withTimeout ? WIFI_PORTAL_TIMEOUT_S : 0);
  wm.startConfigPortal(ap);  // non-blocking: returns at once
  enter(State::Portal);
  Events::post(Level::Info, "portal",
               "WiFi setup open: join \"%s\" and browse to 192.168.4.1%s", ap,
               withTimeout ? "" : " (no network saved)");
}

void connectSaved() {
  WiFi.mode(WIFI_STA);
  WiFi.begin();  // credentials saved in NVS by the portal
  enter(State::Connecting);
}

void pollBootButton() {
  if (digitalRead(PIN_BOOT_BUTTON) == LOW) {
    if (!bootPressedSince) bootPressedSince = millis();
    if (!bootHandled && millis() - bootPressedSince >= WIFI_SETUP_HOLD_MS) {
      bootHandled = true;
      startPortal();
    }
  } else {
    bootPressedSince = 0;
    bootHandled = false;
  }
}

}  // namespace

void begin(const char *pairingPin) {
  const uint64_t mac = ESP.getEfuseMac();  // bytes are little-endian: mac[0] in bits 0-7
  snprintf(id, sizeof id, "%02x%02x%02x", uint8_t(mac >> 24), uint8_t(mac >> 32), uint8_t(mac >> 40));
  snprintf(host, sizeof host, "stepper-%s", id);
  snprintf(ap, sizeof ap, "Stepper Setup %s", id);
  for (char *c = ap + 14; *c; c++) *c = toupper(*c);

  pinMode(PIN_BOOT_BUTTON, INPUT_PULLUP);

  setPairingPin(pairingPin);
  pinNote = new WiFiManagerParameter(pinHtml);
  wm.addParameter(pinNote);

  wm.setConfigPortalBlocking(false);
  wm.setTitle("Stepper Controller Setup");
  wm.setHostname(host);
  wm.setDarkMode(true);
  wm.setShowInfoUpdate(false);  // no firmware upload from the portal
  std::vector<const char *> menu = {"wifi", "info", "exit"};
  wm.setMenu(menu);
  wm.setConnectTimeout(20);
  wm.setWiFiAutoReconnect(true);

  WiFi.setHostname(host);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  Serial.printf("Device %s, HMI pairing PIN %s\n", host, pairingPin);

  if (wm.getWiFiIsSaved()) {
    Serial.printf("Joining saved WiFi network \"%s\"...\n", wm.getWiFiSSID(true).c_str());
    connectSaved();
  } else {
    openPortal(false, false);
  }
}

void loop() {
  pollBootButton();
  const bool connected = WiFi.status() == WL_CONNECTED;
  const uint32_t now = millis();

  switch (st) {
    case State::Connecting:
      if (connected) goOnline();
      else if (now - stateSince > WIFI_CONNECT_TIMEOUT_MS) {
        Events::post(Level::Warn, "wifi", "Cannot join \"%s\"", wm.getWiFiSSID(true).c_str());
        openPortal(false, true);
      }
      break;

    case State::Online:
      if (!connected) {
        if (!lostSince) {
          lostSince = now;
          Events::post(Level::Warn, "wifi", "WiFi link lost; reconnecting");
        } else if (now - lostSince > WIFI_LOST_PORTAL_MS) {
          openPortal(false, true);  // STA keeps retrying while the portal is up
        }
      } else {
        if (lostSince) {
          lostSince = 0;
          startMdns();
          Events::post(Level::Info, "wifi", "WiFi reconnected: %s", WiFi.localIP().toString().c_str());
        } else if (mdnsUp && now - lastTxtUpdate > 10000) {
          MDNS.addServiceTxt("stepperhmi", "tcp", "rssi", String(WiFi.RSSI()).c_str());
          lastTxtUpdate = now;
        }
      }
      break;

    case State::Portal:
      if (wm.process()) {  // new network saved and joined
        goOnline();
      } else if (!portalOnDemand && connected && now - stateSince > 2000) {
        goOnline();  // the old network came back on its own
      } else if (!wm.getConfigPortalActive()) {
        Events::post(Level::Info, "portal", "WiFi setup closed; retrying saved network");
        if (wm.getWiFiIsSaved()) connectSaved();
        else openPortal(false, false);
      }
      break;
  }
}

void setPairingPin(const char *pin) {
  // WiFiManagerParameter keeps a pointer to this buffer, so the page follows.
  snprintf(pinHtml, sizeof pinHtml,
           "<hr><p style='text-align:center'>HMI pairing PIN<br>"
           "<b style='font-size:2em;letter-spacing:.2em'>%s</b><br>"
           "<small>Controller: %s.local</small></p>",
           pin, host);
}

void startPortal() {
  if (st == State::Portal) return;
  openPortal(true, wm.getWiFiIsSaved());
}

void forgetAndPortal() {
  if (wm.getConfigPortalActive()) wm.stopConfigPortal();
  wm.resetSettings();
  Events::post(Level::Info, "wifi", "Saved WiFi network erased");
  openPortal(true, false);
}

State state() { return st; }

const char *stateName() {
  switch (st) {
    case State::Online: return "online";
    case State::Portal: return "portal";
    default: return "connecting";
  }
}

const char *hostname() { return host; }
const char *deviceId() { return id; }
const char *apName() { return ap; }
String ssid() { return WiFi.SSID(); }
String ip() { return st == State::Online ? WiFi.localIP().toString() : String(); }
int rssi() { return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }

}  // namespace Net
