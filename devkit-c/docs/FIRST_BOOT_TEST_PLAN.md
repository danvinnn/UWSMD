# First Boot Test Plan

Linear axis controller: ESP32 DevKitC, MCP4725 DAC driving VREF, Pololu TB67S128FTG carrier (VREF pot removed), SFU1605 ball screw stage with 5 mm lead and 100 mm stroke. Firmware 1.1.0, Linear Axis HMI 1.0.0.

Work through the phases in order. Each phase only adds one new thing (logic power, then the DAC, then motor power, then motion, then WiFi, then the HMI), so when something fails you know where to look. Tick each box, write measured values in the record sheet at the end, and **stop at any STOP condition** until it is understood.

## Before you start

**You will need**

* [ ] Laptop with PlatformIO (firmware) and Node.js (HMI)
* [ ] USB cable for the ESP32
* [ ] Bench supply for VM with an adjustable current limit, set within the carrier's rated motor voltage range
* [ ] Digital multimeter
* [ ] Calipers or a steel rule
* [ ] A way to remove VM power instantly (supply output switch, or a switch in the VM lead)

**Safety rules for the whole test**

* Never connect or disconnect the motor while VM is on. It can destroy the driver.
* The on screen EMERGENCY STOP is a software stop. Your real emergency stop for this test is the VM switch.
* Keep hands and tools clear of the carriage whenever VM is on.
* If the stage is mounted vertically, support the carriage. A ball screw can be driven backwards by the load when the motor is off or in standby.

## Phase 0: Wiring inspection (no power)

* [ ] **0.1** Check every connection against the pin map:

  * IO33 to STBY, IO25 to STEP, IO26 to DIR, IO27 to EN
  * IO16 to MODE0, IO17 to MODE1, IO18 to MODE2
  * IO34 to LO0, IO35 to LO1
  * IO21 to MCP4725 SDA, IO22 to MCP4725 SCL
  * MCP4725 VOUT to the carrier's VREF pin
  * IO23 to LED1, IO19 to LED2, IO5 to LED3, each through a resistor to GND

* [ ] **0.2** The carrier's **IOREF is wired to 3.3 V**, not 5 V. The LO0 and LO1 pull ups go to IOREF, and IO34 and IO35 must not see more than 3.3 V.
* [ ] **0.3** The MCP4725 is powered from **3.3 V**. Its full scale output equals its supply, and the firmware assumes 3.3 V.
* [ ] **0.4** The VREF pot is fully removed, so nothing else drives VREF.
* [ ] **0.5** ESP32 GND, MCP4725 GND, carrier logic GND and VM supply GND are all common.
* [ ] **0.6** The GAIN_SEL pin is left at its default (low). The current tables assume it.
* [ ] **0.7** With a meter on resistance, there is no short between 3.3 V and GND, or between VM and GND.
* [ ] **0.8** Motor **disconnected** from the carrier for now.
* [ ] **0.9** Move the carriage by hand to roughly the middle of its travel, so the first moves cannot hit an end.

## Phase 1: Logic power and firmware (USB only, VM off)

* [ ] **1.1** Upload the firmware with the PlatformIO Upload button, then open the Serial Monitor (115200 baud).
* [ ] **1.2** Press the ESP32's EN (reset) button and read the boot log. You should see, in this order:

  * `TB67S128FTG + MCP4725 linear axis controller, fw 1.1.0`
  * `MCP4725 found at 0x60` (any address from 0x60 to 0x67 is fine)
  * either `WARNING: No valid stored motor current; set 0.5 to 2.0 A` (normal on a new DAC), or `Stored current limit ...` if the DAC's memory already holds a valid value
  * a line with the device name and the **six digit HMI pairing PIN**. Write both down.
  * `WiFi setup open: join "Stepper Setup XXXXXX" and browse to 192.168.4.1 (no network saved)`
  * the command list

  **STOP** if the log says `MCP4725 not found on I2C`. Check SDA, SCL, power and GND to the DAC. The firmware keeps the motor outputs locked off until the DAC answers.

* [ ] **1.3** LEDs (LED3 may flicker once at reset, which is normal for IO5):

  * LED1 blinks fast (WiFi setup open)
  * LED2 is off (outputs disabled)
  * LED3 blinks slowly (no motor current set)

  If every LED is lit when it should be dark and dark when it should be lit, the LEDs are wired to 3.3 V instead of GND. Set `LED_ACTIVE_HIGH = false` in `include/config.h`.

* [ ] **1.4** Type `status`. Expect `driver: awake, outputs disabled, mode 4 (1/16 step), fault: none` and an axis line ending in `NOT HOMED`.
* [ ] **1.5** With the meter, LO0 and LO1 each read about 3.3 V to GND (pulled up, no fault).

## Phase 2: VREF and current limit (USB only, VM off)

The DAC sets the current limit as `current = 1.56 × VREF`. Measure VREF on the carrier's VREF pin to GND. A reading within 3 % of the expected value passes.

* [ ] **2.1** `current 0.5`. Expect `OK current limit 0.500 A (VREF 0.321 V, DAC code 398), saved`. Meter reads about **0.321 V**. LED3 stops blinking.
* [ ] **2.2** `current 1.0`. Meter reads about **0.641 V** (code 795).
* [ ] **2.3** `current 1.5`. Meter reads about **0.961 V** (code 1193).
* [ ] **2.4** `current 2.0`. Meter reads about **1.282 V** (code 1591).
* [ ] **2.5** `current 2.5`. Expect `ERR: current must be 0.50 to 2.00 A`, and VREF does not change.
* [ ] **2.6** If every reading is off by the same percentage, measure the DAC's supply voltage. Put that value in `DAC_VDD_VOLTS` in `include/config.h`, then reflash.
* [ ] **2.7** Set the current for the first motion: `current 0.5`. Raise it later, but never above the motor's rated phase current.
* [ ] **2.8** Persistence: press EN to reset. The boot log should now say `Stored current limit 0.500 A (VREF 0.321 V)`.

  **STOP** if VREF does not follow the commands. Do not apply VM until it does.

## Phase 3: Motor power and fault detection

* [ ] **3.1** Set the bench supply's current limit to about 1 A. With the **motor still disconnected**, switch VM on.
* [ ] **3.2** `status` still reports `fault: none`.
* [ ] **3.3** Open load test: type `en`. Within about a second expect `ALARM: Driver fault: open load (OPD). Motor stopped, outputs disabled`, and LED3 blinks once per cycle (code 1).

  This proves that LO0, LO1, IO34 and IO35 work end to end. If no alarm appears, note it in the record sheet; open load detection depends on the driver's internal threshold, so continue, but the fault inputs are then unproven.

* [ ] **3.4** `clear`. Expect `OK reset done`, and LED3 goes dark.
* [ ] **3.5** Switch VM **off**. Connect the motor. Check that each coil goes to its own output pair: both ends of one coil on the two A outputs, both ends of the other coil on the two B outputs. Switch VM **on**.
* [ ] **3.6** `en`. Expect `OK outputs enabled`, no fault, and LED2 on. The motor should hold firmly and stay quiet.

  **STOP** if an overcurrent (ISD) fault appears. Switch VM off and check the motor wiring for a short. **STOP** if the motor buzzes loudly or the supply hits its current limit.

## Phase 4: First motion (serial)

At 1/16 step and 5 mm lead, 640 microsteps move the carriage 1 mm, so 3200 microsteps is one screw turn, or 5 mm.

* [ ] **4.1** Slow everything down for the first moves: `speed 3200` (5 mm/s). This setting is saved; Phase 6 sets it back.
* [ ] **4.2** `zero`. This marks the current position as 0 for bench testing only; the real home is set in Phase 6.
* [ ] **4.3** `move 3200`. The carriage travels smoothly and LED2 flickers during the move.
* [ ] **4.4** Measure the travel: **5.00 mm, within 0.05 mm**. If it is twice or half that, check the lead and the motor's steps per revolution.
* [ ] **4.5** Note which way the carriage moved. A positive move should go **away from the end you will use as home**. If it went the wrong way, switch VM off and swap the two wires of **one** coil.
* [ ] **4.6** `goto 0`. The carriage returns to its start mark.
* [ ] **4.7** Repeat 4.3 and 4.6 five times. The carriage returns to the same mark each time, within what you can measure.
* [ ] **4.8** Thermal check: leave the outputs enabled for 5 minutes. The motor may get warm; the driver chip must not be too hot to keep a finger on.

## Phase 5: WiFi setup

* [ ] **5.1** On the laptop, join the WiFi network **Stepper Setup XXXXXX** (the suffix from 1.2). The setup page opens; if not, browse to **192.168.4.1**.
* [ ] **5.2** The page shows the same pairing PIN as the boot log.
* [ ] **5.3** Pick your network, enter its password, and save.
* [ ] **5.4** The serial log shows `WiFi connected to "<network>": <IP address> (<device>.local), <signal> dBm`. Write down the IP address. LED1 changes from fast blinking to solid.
* [ ] **5.5** Reconnect the laptop to your normal WiFi.
* [ ] **5.6** Press EN to reset. The controller rejoins the saved network by itself within about 20 seconds, and LED1 goes solid.

## Phase 6: HMI connection

* [ ] **6.1** In the `hmi` folder, run `npm install` (first time only), then `npm start`.
* [ ] **6.2** If Windows asks whether the app may use the network, allow **private networks**.
* [ ] **6.3** The controller appears under DISCOVERED within a few seconds. If not, use MANUAL CONNECTION with the IP from 5.4 and port 81.
* [ ] **6.4** Click the controller and enter a **wrong** PIN. The boxes shake and show `Incorrect PIN`.
* [ ] **6.5** Enter the correct PIN. The main screen opens, the header shows ONLINE, and the latency is under 50 ms.
* [ ] **6.6** Cross check with serial `status`: the HMI's actual current, VREF, DAC code, driver state and position match.
* [ ] **6.7** The LED mirrors on the HMI match the real LEDs.
* [ ] **6.8** Settings page: set Move speed back to **25.0 mm/s** (undoing 4.1), then SAVE TO CONTROLLER. The VREF to current table shows an ACTUAL row at 0.500 A.

## Phase 7: HMI functional tests

**Current**

* [ ] **7.1** Main page: set the setpoint to 1.00 A and press APPLY CURRENT. The actual readout shows about 1.000 A, and the meter on VREF reads about 0.641 V. (Use your motor's rated current or less.)
* [ ] **7.2** Power cycle the ESP32. After reconnecting, the actual current is still 1.000 A, restored from DAC memory.

**Jog and home**

* [ ] **7.3** Select FINE and hold JOG toward stroke end, then release. The carriage moves only while the button is held.
* [ ] **7.4** Jog to the physical reference mark you want as 0 mm, then press SET HOME and confirm. The travel bar becomes active and NOT HOMED changes to HOMED.
* [ ] **7.5** Enter 50.000 as the target and press GO TO. Measure **50.00 mm from the reference, within 0.1 mm**.
* [ ] **7.6** Enter 150.000 and press GO TO. It is refused because the target is outside the travel, and nothing moves.
* [ ] **7.7** Hold JOG toward stroke end at MEDIUM. The carriage stops by itself at 100 mm (soft limit).

**Safety functions**

* [ ] **7.8** Dead man check: start holding a jog, then close the HMI window while still holding. The carriage stops within about half a second.
* [ ] **7.9** Reopen the HMI. It reconnects to the last controller without asking for the PIN.
* [ ] **7.10** While a GO TO move is running, press EMERGENCY STOP. Motion stops at once. The header shows EMERGENCY STOP, and the alarm banner reports it. The axis reports NOT HOMED, because steps may have been lost.
* [ ] **7.11** While the emergency stop is latched, jog and moves are refused with an explanation.
* [ ] **7.12** Press FAULT RESET. The alarm clears. Set home again as in 7.4.
* [ ] **7.13** Communication loss: power cycle the ESP32 while the HMI is open. The COMMUNICATION LOST overlay appears and the controls lock. The HMI reconnects by itself once the controller is back.
* [ ] **7.14** Alarms page: the alarms from this test are listed with times. ACK clears the flashing.

**WiFi recovery**

* [ ] **7.15** Hold the ESP32's BOOT button for 5 seconds. LED1 blinks fast and the setup network appears.
* [ ] **7.16** Do nothing. After 3 minutes the setup network closes and the controller stays on (or rejoins) your WiFi.

## Phase 8: Sign off

* [ ] All phases passed, or every exception is written down below.
* [ ] Final motor current set to the value you intend to run with.
* [ ] Bench supply current limit raised to suit normal operation.

## Record sheet

* Date and tester:
* Firmware version (boot log):
* MCP4725 I2C address:
* Device name and pairing PIN:
* IP address and WiFi network:
* VREF measured at 0.5 A, 1.0 A, 1.5 A, 2.0 A:
* DAC supply voltage (if 2.6 was needed):
* Open load alarm seen in 3.3 (yes or no):
* Measured travel for 3200 microsteps (expect 5.00 mm):
* Motor wiring swapped for direction in 4.5 (yes or no):
* Measured travel for GO TO 50 mm:
* Motor and driver temperature after 5 minutes:
* Final motor current setting:
* Exceptions and notes:
