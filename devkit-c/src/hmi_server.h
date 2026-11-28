#pragma once

#include <Arduino.h>

// WebSocket link for the Electron HMI (port HMI_WS_PORT, JSON text frames).
//
// Pairing: on connect the server sends
//   {"t":"hello","id","name","fw","api":1,"nonce":"<32 hex>"}
// and the client answers {"t":"auth","mac":hex(HMAC-SHA256(key=PIN, msg=nonce))}.
// The PIN never crosses the network. 5 wrong answers lock pairing for 30 s.
//
// After pairing the server pushes "state" (10 Hz), "settings" (on change),
// "ev" (each event) and, once, "evlog" (recent events). Commands are
//   {"t":"cmd","id":<n>,"c":"<name>",...args}  ->  {"t":"ack","id":<n>,"ok":bool,"msg":"..."}
// See hmi/README.md for the full list.
namespace HmiServer {

void begin();  // loads (or creates) the pairing PIN; call before Net::begin
void loop();

const char *pin();
void newPin();  // generates a new PIN and drops all paired sessions
uint8_t clientCount();

}  // namespace HmiServer
