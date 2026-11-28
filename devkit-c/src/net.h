#pragma once

#include <Arduino.h>

// WiFi station with a setup portal, plus mDNS discovery for the HMI.
//
//  - Saved network: joins it. If that fails within WIFI_CONNECT_TIMEOUT_MS,
//    or the link is lost for WIFI_LOST_PORTAL_MS, the setup portal opens for
//    WIFI_PORTAL_TIMEOUT_S, then the network is tried again (repeating).
//  - No saved network: the portal stays open until one is configured.
//  - Holding BOOT for WIFI_SETUP_HOLD_MS, `wifi setup` on serial, or the HMI's
//    "Change WiFi" opens the portal on demand.
//
// Portal: join the open network "Stepper Setup XXXXXX" and the setup page
// opens (or browse to 192.168.4.1). The page also shows the HMI pairing PIN.
//
// mDNS: hostname "stepper-XXXXXX.local", service _stepperhmi._tcp on HMI_WS_PORT
// with TXT records id, name, fw, rssi.
namespace Net {

enum class State : uint8_t { Connecting, Online, Portal };

void begin(const char *pairingPin);  // the PIN is shown on the setup page
void loop();
void setPairingPin(const char *pin);  // updates the setup page

void startPortal();      // keeps the saved network; it is still used if the portal times out
void forgetAndPortal();  // erases the saved network first

State state();
const char *stateName();
const char *hostname();  // "stepper-a1b2c3"
const char *deviceId();  // "a1b2c3"
const char *apName();    // "Stepper Setup A1B2C3"
String ssid();
String ip();
int rssi();  // dBm, 0 when offline

}  // namespace Net
