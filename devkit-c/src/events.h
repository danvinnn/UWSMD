#pragma once

#include <Arduino.h>

// Asynchronous event log (faults, E-stop, network changes). Each event is
// printed on Serial, kept in a small ring buffer (sent to an HMI when it
// connects) and passed to the listener (the HMI server broadcast).
namespace Events {

enum class Level : uint8_t { Info, Warn, Alarm };

struct Entry {
  uint32_t ms;     // uptime
  Level level;
  char code[8];    // machine-readable, e.g. "isd"; may be empty
  char msg[100];
};

using Listener = void (*)(const Entry &);

void setListener(Listener l);
void post(Level level, const char *code, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

size_t count();               // number of buffered entries
const Entry &at(size_t i);    // 0 = oldest
const char *levelName(Level l);

}  // namespace Events
