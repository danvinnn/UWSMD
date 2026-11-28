#include "console.h"

#include <Arduino.h>

#include "axis.h"
#include "config.h"
#include "controller.h"
#include "hmi_server.h"
#include "net.h"
#include "stepper_engine.h"

namespace Console {
namespace {

constexpr size_t MAX_LINE = 64;

void print(const Result &r) {
  if (r.ok) Serial.printf("OK %s\n", r.msg == "OK" ? "" : r.msg.c_str());
  else Serial.printf("ERR: %s\n", r.msg.c_str());
}

void printStatus() {
  Serial.println(Controller::describeDrive());
  Serial.println(Controller::describeCurrent());
  const Axis::Settings &c = Axis::settings();
  Serial.printf("axis: %.3f mm (target %.3f), %.2f mm/s, %s%s%s\n", Axis::positionMm(),
                Axis::targetMm(), Axis::speedMms(), Axis::homed() ? "homed" : "NOT HOMED",
                Axis::estopped() ? ", E-STOP" : "", StepperEngine::isRunning() ? ", moving" : "");
  Serial.printf("      lead %.2f mm, %u steps/rev, stroke %.1f mm, %.1f steps/mm, vmax %.1f "
                "(cap %.1f) mm/s, accel %.0f mm/s2, limits %s\n",
                c.leadMm, c.fullStepsPerRev, c.strokeMm, Axis::stepsPerMm(), c.maxSpeed,
                Axis::speedCap(), c.accel, c.softLimits ? "on" : "off");
  Serial.printf("      raw: pos %ld, target %ld steps, %.1f sps\n", (long)StepperEngine::position(),
                (long)StepperEngine::target(), StepperEngine::speed());
  Serial.printf("net: %s, %s %s (%s.local), %d dBm, %u HMI client(s)\n", Net::stateName(),
                Net::ssid().c_str(), Net::ip().c_str(), Net::hostname(), Net::rssi(),
                HmiServer::clientCount());
}

void handleCommand(String line) {
  line.trim();
  if (line.isEmpty()) return;
  const int sp = line.indexOf(' ');
  String cmd = (sp < 0 ? line : line.substring(0, sp));
  String arg = (sp < 0 ? String() : line.substring(sp + 1));
  cmd.toLowerCase();
  arg.trim();
  const bool hasArg = !arg.isEmpty();

  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "status" || cmd == "s") {
    printStatus();
  } else if (cmd == "current" || cmd == "i") {
    if (!hasArg) Serial.println(Controller::describeCurrent());
    else print(Controller::setCurrent(arg.toFloat()));
  } else if (cmd == "move" && hasArg) {
    print(Axis::moveBySteps(arg.toInt()));
  } else if (cmd == "goto" && hasArg) {
    print(Axis::moveToSteps(arg.toInt()));
  } else if (cmd == "run" && hasArg) {
    print(Axis::runSteps(arg.toFloat()));
  } else if (cmd == "stop") {
    Axis::stop();
    print(Result::okay());
  } else if (cmd == "x" || cmd == "estop") {
    Axis::estop();
    print(Result::okay("E-stop latched; 'clear' to release"));
  } else if (cmd == "speed" && hasArg) {
    print(Axis::setMaxSpeedSteps(arg.toFloat()));
  } else if (cmd == "accel" && hasArg) {
    print(Axis::setAccelSteps(arg.toFloat()));
  } else if (cmd == "zero" || cmd == "home") {
    print(Axis::setHome());
  } else if (cmd == "mode" && hasArg) {
    const long m = arg.toInt();
    if (m < 0 || m > 7) print(Result::fail("mode 0-7"));
    else print(Axis::setStepMode(uint8_t(m)));
  } else if (cmd == "en") {
    print(Axis::estopped() ? Result::fail("E-stop active; 'clear' first") : Controller::enableOutputs());
  } else if (cmd == "dis") {
    Axis::stop();
    Controller::disableOutputs();
    print(Result::okay("disabled"));
  } else if (cmd == "wake") {
    Controller::setAwake(true);
    print(Result::okay("awake"));
  } else if (cmd == "sleep") {
    Axis::stop();
    Controller::setAwake(false);
    print(Result::okay("standby"));
  } else if (cmd == "clear" || cmd == "reset") {
    print(Axis::reset());
  } else if (cmd == "wifi") {
    if (arg == "setup") Net::startPortal();
    else if (arg == "forget") Net::forgetAndPortal();
    else
      Serial.printf("wifi: %s, \"%s\" %s, %d dBm, setup AP \"%s\"\n", Net::stateName(),
                    Net::ssid().c_str(), Net::ip().c_str(), Net::rssi(), Net::apName());
  } else if (cmd == "pin") {
    if (arg == "new") HmiServer::newPin();
    Serial.printf("HMI pairing PIN: %s\n", HmiServer::pin());
  } else {
    Serial.println("ERR: unknown command (try 'help')");
  }
}

}  // namespace

void printHelp() {
  Serial.printf(
      "Commands (move/goto/run/speed/accel are in microsteps; the HMI uses mm):\n"
      "  current <A>      set motor current limit, %.1f-%.1f A (stored in DAC)\n"
      "  current          show current limit\n"
      "  move <steps>     relative move\n"
      "  goto <pos>       absolute move (needs home)\n"
      "  run <sps>        continuous, signed speed (0 = ramp to stop)\n"
      "  stop             decelerate to stop\n"
      "  x                E-stop (no ramp, latched)\n"
      "  speed <sps>      max speed\n"
      "  accel <sps2>     acceleration\n"
      "  zero | home      set current position as home (0 mm)\n"
      "  mode <0-7>       microstep: 0=full 1=1/2 ... 7=1/128 (while stopped)\n"
      "  en | dis         enable / disable motor outputs\n"
      "  wake | sleep     leave / enter standby (sleep clears latched faults)\n"
      "  clear            reset: release E-stop and clear a driver fault\n"
      "  wifi [setup|forget]  show Wi-Fi / open setup portal / erase network\n"
      "  pin [new]        show / regenerate the HMI pairing PIN\n"
      "  status           show state\n"
      "  help\n",
      MIN_CURRENT_AMPS, MAX_CURRENT_AMPS);
}

void poll() {
  static String buf;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r' || c == '\n') {
      handleCommand(buf);
      buf = "";
    } else if (buf.length() < MAX_LINE) {
      buf += c;
    }
  }
}

}  // namespace Console
