#pragma once

#include <Arduino.h>

#include <cstdarg>

// Outcome of a command, shared by the serial console and the HMI link.
struct Result {
  bool ok;
  String msg;

  static Result okay(const String &m = "OK") { return {true, m}; }
  static Result fail(const String &m) { return {false, m}; }
};

// printf into a String.
inline String strf(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  return String(buf);
}
