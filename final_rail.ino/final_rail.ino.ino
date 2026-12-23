// ===================== SnackBot - RAIL STM32 Blue Pill (cake station) =====================
// One of the two Blue Pills. The other one runs the vending coils + coins.
//
// Runs: rail stepper, box pusher, cutting arm, cake pusher + IR, 2 sauce pumps,
//       2 sprinkle servos, heating hood (PTC relay + DS18B20) and the OLED.
//
// One cake order (starts the moment the user presses B on the ESP):
//   1 'S' arrives -> box pusher pushes a box onto the rail   (stop 1)
//   2 rail +12 cm -> box under the cake                      (stop 2)
//   3 cake pusher lines the cake up: front at 12 cm from the ultrasonic
//   4 cutting arm goes down, then up
//   5 cake pusher pushes until the IR goes LOW (the piece fell in the box)
//   6 cake pusher keeps pushing until the ultrasonic reads 12 cm again
//     (the next piece is now ready under the floss)
//   7 rail +10 cm -> sauce stop, send 'W', wait for "O121" from the ESP
//     (if "O121" came early while cutting, it was saved and is used now)
//   8 sauce pump runs                                        (stop 3)
//   9 (sprinkles are OFF for now: sauce goes straight to the hood)
//   0 the oven door opens as soon as 'S' arrives
//  10 rail -> box in the hood, door closes
//  11 wait HEAT_TIME_MS only if the user chose heating
//  12 send 'I' as soon as the door shuts (the user pays now, while it heats),
//     send 'D' when heating is over. When paid AND 'D', the ESP sends 'G'.
//     The user takes the box and presses #: the ESP sends 'T', the door closes.
//
// Link to ESP32 (UART1, 9600):
//   STM32 PA10 (RX)  <-  ESP32 GPIO14 (TX)
//   STM32 PA9  (TX)  ->  ESP32 GPIO27 (RX)
//   GND              <-> GND
//
// ESP -> STM:  'P' ping
//              'S' start a cake order (box, cut, push, go to the sauce stop)
//              'O' + sauce + sprinkles + heat, e.g. "O121"  (any time after 'S')
//                   sauce '0' none, '1' pump 1, '2' pump 2
//                   sprinkles '0' none, '1' cup A, '2' cup B, '3' both
//                   heat '0' no, '1' yes (heat in the hood for HEAT_TIME_MS)
//              'X' cancel the order that is running
//              'G' open the oven door (the user paid)
//              'T' box taken, door closes     'R' new cake loaded
// STM -> ESP:  'K' got it        'W' waiting at the sauce stop
//              'I' box is in the hood and the door is shut: the user pays now
//                  (the ESP shows the heating countdown while they pay)
//              'D' cake is in the hood (heated)
//              'E' refused or failed           'B' busy
// USB Serial Monitor (115200) also takes:
//              's' start heating, 'x' stop heating, 'r' reset heater fault,
//              '?' status, 'u' print the ultrasonic distance
//              test order from the laptop: S, then O121, then G, then T
//   TUNING keys (laptop only, when no order runs), one move each:
//              'f' rail forward 10 cm      'b' box pusher push (stays)  'v' box pusher back
//              'm' box pusher -10 deg (back)   'l' box pusher +10 deg (forward)
//              (box pusher: 'v' = 180 start, each 'b' = 30 deg less)
//              'c' one cut (down + up)     'i' push until the IR sees a piece fall
//              'p' push cake to MAIN_DISTANCE_CM (ultrasonic, unused now)
//              'a' sprinkle flap A         'n' sprinkle flap B
//              '1' pump 1 for SAUCE_MS     '2' pump 2 for SAUCE_MS
//              'q' pump 1 on/off (by hand)  'w' pump 2 on/off   (max 30 s)
//              'd' oven door open / close   'g' drive through the stations
//              'h' print every servo's angle now
//              'z' FULL TEST: box, cut, push till it falls, sauce (asks 0/1/2), oven,
//                  1 min in the hood, then the rail moves 5 cm
//              'k' cake pusher +10 deg     'j' cake pusher -10 deg   (no IR)
//
// Tools: Generic STM32F1 series, BluePill F103C8,
//        USB support "CDC (generic 'Serial' supersede U(S)ART)",
//        U(S)ART support "Enabled (generic 'Serial')"
//
// Every number marked (P) is PROVISIONAL - change it after testing.
// ============================================================================================

#include <Servo.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <EEPROM.h>                // saves the cake pusher position over power-off

HardwareSerial &espLink = Serial1;   // PA9 / PA10

// ---------------- pins ----------------
const int RAIL_STEP      = PA0;   // A4988 STEP
const int RAIL_DIR       = PA1;   // A4988 DIR
const int RAIL_EN        = PB10;  // A4988 EN (LOW = driver on)
const int BOX_PUSH_PIN   = PA6;   // servo: pushes a box onto the rail
const int CAKE_PUSH_PIN  = PA7;   // servo: pushes the cake toward the rail
const int CUTTER_PIN     = PB0;   // servo: blue cutting arm (MG996R)
const int SPRINKLE_A_PIN = PB1;   // servo: flap under sprinkle cup A
const int SPRINKLE_B_PIN = PA8;   // servo: flap under sprinkle cup B
const int PUMP_1_PIN     = PB12;  // relay IN for sauce pump 1
const int PUMP_2_PIN     = PB13;  // relay IN for sauce pump 2
const int PIECE_IR_PIN   = PB14;  // IR under the cake edge, OUT goes LOW when the piece passes
const int US_TRIG_PIN    = PB9;   // ultrasonic Trig (output)
const int US_ECHO_PIN    = PB15;  // ultrasonic Echo (5 V tolerant pin, Echo is 5 V)
const int DOOR_PIN       = PB8;   // servo: oven door
const int PTC_RELAY_PIN  = PB3;   // heater relay IN
const int PROBE_PIN      = PB4;   // DS18B20 yellow wire (+ pull-up to 3.3)
const int LED_PIN        = PC13;  // board LED, LOW = lit
// OLED (SH1106): SCK -> PB6, SDA -> PB7, VDD -> 3.3, GND -> G

// ---------------- rail (P) ----------------
const float STEPS_PER_CM  = 28.0;   // measured: 364 steps moved 13 cm, checked: f = 10 cm
const int   STEP_US       = 1500;   // half a step period: bigger = slower (800 stalled)
const int   RAIL_FORWARD  = HIGH;   // (P) DIR level that moves boxes toward the hood
// box centre positions measured on the rail:
//   box pushed 10.5 cm, cake 24.5 cm, sauce 33 cm, hood 60 cm
const float CM_TO_CAKE      = 14.0; // stop 1 -> stop 2   (24.5 - 10.5)
const float CM_TO_SAUCE     = 8.5;  // stop 2 -> stop 3   (33 - 24.5), sauce stays where it was
// const float CM_TO_SPRINKLES = 14.0; // SPRINKLES OFF for now
const float CM_TO_HEAT      = 27.0; // stop 3 -> hood     (60 - 33), sprinkles skipped

// ---------------- arms, angles in degrees (P) ----------------
// The box pusher rests at 180 and pushes by going DOWN 30 deg to BOX_PUSHED.
const int BOX_REST       = 180;   // (P) box pusher waiting ('v' goes here)
const int BOX_PUSHED     = 145;   // (P) box pusher fully forward (35 deg push)
const int BOX_MS_PER_DEG = 50;    // (P) box pusher speed: bigger = slower (20 hit too hard)
const int CUT_UP         = 150;   // (P) blue arm waiting above the cake
const int CUT_DOWN       = 35;    // blue arm at the bottom of the cut (40 + 5 deg more swing)
const int CUT_MS_PER_DEG = 15;    // (P) slow swing so the floss cuts cleanly
const int CAKE_START     = 10;    // (P) cake pusher fully back (new cake)
const int CAKE_END       = 170;   // (P) furthest the cake pusher can go
const int PUSH_MS_PER_DEG = 80;   // (P) cake pusher speed while it waits for the IR (25 was too fast)
const int MAX_PUSH_PER_PIECE = 10; // (P) most degrees one slice may take: stops even if the IR misses
const int ARM_MS_PER_DEG = 5;     // (P) speed of the other arms
const unsigned long PIECE_DROP_MS = 1500; // (P) after the IR sees it: time for the piece to land
const unsigned long FALL_WAIT_MS  = 5000; // (P) after pushing, keep watching the IR this long

// ---------------- ultrasonic: cake front distance (P) ----------------
const bool USE_ULTRASONIC = false; // false = IR only (push until the piece falls); true = also ultrasonic back to 12 cm
const int MAIN_DISTANCE_CM = 12;   // (P) cake front must be at 12 cm before every cut
const int US_MIN_VALID_CM  = 3;    // readings outside 3..60 cm are ignored
const int US_MAX_VALID_CM  = 60;
const int US_MAX_BAD_READS = 20;   // this many bad readings in a row = stop pushing
const unsigned long WAIT_CHOICE_MS = 60000;   // (P) longest wait at the sauce stop for "O12"
const unsigned long SETTLE_MS     = 300;  // (P) pause after each move

// ---------------- oven door (P) ----------------
const int DOOR_CLOSED     = 0;     // (P) door shut
const int DOOR_OPEN       = 90;    // (P) door fully open
const int DOOR_MS_PER_DEG = 8;     // (P) bigger = slower, gentler door
const unsigned long DOOR_CLOSE_DELAY_MS = 2000;  // (P) after '#', time to pull the hand out

// ---------------- sprinkles (P) ----------------
const int SPR_CLOSED = 0;                // (P) flap under the hole
const int SPR_OPEN   = 90;               // (P) flap turned outward
const unsigned long SPRINKLE_MS = 700;   // (P) how long the hole stays open

// ---------------- sauce pumps: YX 385, 12 V, through relays (P) ----------------
const unsigned long SAUCE_MS = 1500;     // (P) how long a pump runs ('1'/'2' test keys)
const unsigned long SAUCE_CHOC_MS    = 20000;  // sauce 1 = chocolate: pump 1 runs 20 s
const unsigned long SAUCE_CARAMEL_MS = 30000;  // sauce 2 = caramel:   pump 2 runs 30 s
const bool PUMPS_ON = false;             // false = pumps paused: the box still stops at the sauce, no pumping
const unsigned long PRIME_MAX_MS = 30000; // 'q'/'w' keep a pump running at most this long
const int PUMP_ON  = LOW;                // (P) relay modules like yours: LOW = on
const int PUMP_OFF = HIGH;               //     (a MOSFET module would be HIGH = on)

// ---------------- heating hood (latest oven code) ----------------
const int   RELAY_ON  = LOW;
const int   RELAY_OFF = HIGH;
const float HEAT_ON_BELOW  = 30.0;       // heats again below 30 C
const float HEAT_OFF_ABOVE = 32.0;       // stops above 32 C
const float MAX_SAFE       = 45.0;       // above this = FAULT
const unsigned long MIN_SWITCH_MS = 5000;   // relay rests at least 5 s
const unsigned long PROBE_EVERY_MS = 3000;  // read the probe every 3 s (fewer bursts on its wire)
const unsigned long HEAT_TIME_MS  = 120000; // box stays in the hood 2 min (ESP shows the countdown)
const unsigned long Z_HEAT_MS     = 0;      // 'z' test: no time in the hood (60000 = 1 minute)
const float Z_AFTER_HEAT_CM       = 5.0;    // 'z' test: then the rail moves 5 cm
const bool PRINT_STATUS = false;            // true = print the hood status every 2 s

// ---------------- objects ----------------
Servo boxPusher, cakePusher, cutter, sprinkleA, sprinkleB, door;
OneWire oneWire(PROBE_PIN);
DallasTemperature probe(&oneWire);
Adafruit_SH1106G oled(128, 64, &Wire, -1);
bool oledOk = false;

// ---------------- heater state (same idea as the oven code) ----------------
enum HeatMode { IDLE, RUNNING, FAULT };
const char* heatModeName[] = {"IDLE", "HEATING", "FAULT"};
HeatMode heatMode = IDLE;
bool  ptcOn       = false;
float temp        = 0;
bool  tempOk      = false;
int   badReadings = 0;
bool  converting  = false;
const char* faultReason = "";
unsigned long convStart = 0, lastPtcSwitch = 0, lastPrint = 0, lastOled = 0;
unsigned long lastProbeStart = 0;

// ---------------- order state ----------------
int boxPos  = BOX_REST;            // where each servo is now (degrees)
int cakePos = CAKE_START;
int cutPos  = CUT_UP;
int doorPos = DOOR_CLOSED;
bool busy          = false;        // an order is running
bool servoMoving   = false;        // a servo is attached and moving: don't read the probe
bool choiceReady   = false;        // "O12" arrived (maybe early, while cutting)
int  choiceSauce   = 0;            // what the user picked
int  choiceSpr     = 0;
int  choiceHeat    = 1;
bool cancelAsked   = false;        // 'X' arrived during the order
bool waitingPickup = false;        // box in the hood, not taken yet
bool cakeEmpty     = false;        // pusher reached the end without a piece
const char* orderText = "Ready";   // bottom line of the OLED
bool pump1Running = false;         // 'q' / 'w' test: pump kept on by hand
bool pump2Running = false;
unsigned long pump1Since = 0;
unsigned long pump2Since = 0;

// ---------------- saved cake pusher position ----------------
// A servo can't tell us where it is, so the cake pusher's angle is saved
// after every push and loaded at power-on: it stays where it was instead
// of jumping back to CAKE_START.
const int EE_MAGIC_ADDR = 0;
const int EE_CAKE_ADDR  = 4;
const int EE_MAGIC      = 0x5A17;      // "this was saved by this code"

void saveCakePos() {
  EEPROM.put(EE_CAKE_ADDR, cakePos);
}

void loadCakePos() {
  int magic = 0;
  EEPROM.get(EE_MAGIC_ADDR, magic);
  if (magic != EE_MAGIC) {             // first time ever: start fresh
    magic = EE_MAGIC;
    EEPROM.put(EE_MAGIC_ADDR, magic);
    cakePos = CAKE_START;
    saveCakePos();
    return;
  }
  int saved = CAKE_START;
  EEPROM.get(EE_CAKE_ADDR, saved);
  if (saved >= CAKE_START && saved <= CAKE_END) {
    cakePos = saved;
  }
}

// these are written further down
void runOrder();
int  getMedianDistanceCm();
bool pushToMainDistance();
bool pushUntilPieceFalls();
void railMove(float cm);
void wait(unsigned long ms);
void moveServo(Servo &s, int pin, int &pos, int target, int msPerDeg);
void releaseServo(Servo &s, int pin);
void showOled();

// =====================================================================
//  HEATER (latest oven code, but it never waits for the probe)
// =====================================================================
void setPtc(bool on) {
  if (on == ptcOn) return;
  ptcOn = on;
  digitalWrite(PTC_RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
  lastPtcSwitch = millis();
}

void heaterFault(const char* why) {
  setPtc(false);
  faultReason = why;
  heatMode = FAULT;
  Serial.print("!!! HEATER FAULT: ");
  Serial.println(why);
}

void printStatus() {
  Serial.print("Hood: ");
  if (tempOk) Serial.print(temp, 1); else Serial.print("--.-");
  Serial.print(" C | PTC: ");
  Serial.print(ptcOn ? "ON " : "off");
  Serial.print(" | ");
  Serial.print(heatModeName[heatMode]);
  if (heatMode == FAULT) { Serial.print(" - "); Serial.print(faultReason); }
  Serial.print(" | ");
  Serial.println(orderText);
}

// Starts a reading, and 800 ms later collects it. Then the same
// rules as the oven code: 3 bad readings or over 45 C = FAULT,
// heat below 30 C, stop above 32 C, relay rests 5 s between switches.
void heaterUpdate() {
  // reading the probe pauses the board for a moment, which makes the servos
  // tick: so no readings while a servo is moving (the heater keeps its state)
  if (servoMoving) {
    return;
  }
  unsigned long now = millis();
  if (!converting) {
    if (now - lastProbeStart < PROBE_EVERY_MS) {
      return;                               // not time for the next reading yet
    }
    lastProbeStart = now;
    probe.requestTemperatures();            // returns at once
    convStart = now;
    converting = true;
    return;
  }
  if (now - convStart < 800) return;        // 12-bit reading needs 750 ms
  converting = false;

  float t = probe.getTempCByIndex(0);
  tempOk = !(t == DEVICE_DISCONNECTED_C || t == 85.0);
  if (tempOk) { temp = t; badReadings = 0; }
  else        { badReadings++; }

  if (heatMode != FAULT) {
    if (badReadings >= 3)            heaterFault("probe wires");
    else if (tempOk && temp > MAX_SAFE) heaterFault("over 45C");
  }

  if (heatMode == RUNNING) {
    bool canSwitch = now - lastPtcSwitch > MIN_SWITCH_MS;
    if (tempOk && canSwitch) {
      if (!ptcOn && temp < HEAT_ON_BELOW)  setPtc(true);
      if (ptcOn  && temp > HEAT_OFF_ABOVE) setPtc(false);
    }
  } else {
    setPtc(false);                          // IDLE or FAULT: heater off
  }

  if (PRINT_STATUS && now - lastPrint >= 2000) { lastPrint = now; printStatus(); }
}

// =====================================================================
//  OLED (same screen as the oven code + an order line at the bottom)
// =====================================================================
void showOled() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SH110X_WHITE);

  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("HOOD: ");
  oled.print(heatModeName[heatMode]);

  oled.setTextSize(2);
  oled.setCursor(0, 14);
  if (tempOk) { oled.print(temp, 1); oled.print(" C"); }
  else        { oled.print("--.-"); }

  oled.setTextSize(1);
  oled.setCursor(0, 36);
  oled.print("Heater: ");
  oled.print(ptcOn ? "ON" : "off");

  oled.setCursor(0, 46);
  if (heatMode == FAULT) { oled.print("Check: "); oled.print(faultReason); }
  else                   { oled.print("Target 30-32 C"); }

  oled.setCursor(0, 56);
  oled.print(orderText);
  oled.display();
  lastOled = millis();
}

// new text for the bottom line, shown at once
void setOrderText(const char* t) {
  orderText = t;
  Serial.println(t);
  showOled();
}

// =====================================================================
//  MESSAGES
// =====================================================================
void reply(char c) {
  espLink.write(c);
  Serial.print("  -> ESP: ");
  Serial.println(c);
}

// next letter from the ESP or the laptop, -1 if none
int readLetter(Stream* &from) {
  if (espLink.available()) { from = &espLink; return espLink.read(); }
  if (Serial.available())  { from = &Serial;  return Serial.read(); }
  return -1;
}

// wait up to 200 ms for one more letter on the same port
int nextLetter(Stream* from) {
  unsigned long t = millis();
  while (millis() - t < 200) {
    if (from->available()) return from->read();
  }
  return -1;
}

// duringOrder = true while an order runs: only P, S and the heater keys
// are answered; anything else gets 'B' (busy).
void handleInput(bool duringOrder) {
  Stream* from = nullptr;
  int c = readLetter(from);
  if (c < 0 || c == '\r' || c == '\n') return;

  // ---- always answered ----
  if (c == 'P') { reply('K'); return; }
  if (c == '?') { printStatus(); return; }
  if (c == 'u') {                                    // ultrasonic test from the laptop
    Serial.print("Cake front: ");
    Serial.print(getMedianDistanceCm());
    Serial.println(" cm");
    return;
  }
  if (c == 's') {                                    // heater start
    if (heatMode == IDLE) { heatMode = RUNNING; Serial.println(">> heating started"); }
    return;
  }
  if (c == 'x') {                                    // heater stop
    if (heatMode == RUNNING) { heatMode = IDLE; setPtc(false); Serial.println(">> heating stopped"); }
    return;
  }
  if (c == 'r') {                                    // reset heater fault
    if (heatMode == FAULT) {
      heatMode = IDLE;
      badReadings = 0;
      Serial.println(">> fault cleared, press s to start heating");
    }
    return;
  }

  if (duringOrder) {
    if (c == 'O') {                                  // the choice, maybe early: save it
      int s = nextLetter(from);
      int p = nextLetter(from);
      int h = nextLetter(from);
      if (s < '0' || s > '2' || p < '0' || p > '3') {
        Serial.println("Bad order, e.g. O121");
        reply('E');
        return;
      }
      choiceSauce = s - '0';
      choiceSpr   = p - '0';
      choiceHeat  = 1;                               // no third letter = heat it
      if (h == '0') {
        choiceHeat = 0;
      }
      choiceReady = true;
      reply('K');
      return;
    }
    if (c == 'X') {                                  // the ESP cancelled
      cancelAsked = true;
      reply('K');
      return;
    }
    reply('B');                                      // anything else waits
    return;
  }

  // ---- only when no order is running ----
  if (c == 'S') {                                    // start a cake order
    if (waitingPickup)     { Serial.println("Refused: last box not taken"); reply('E'); return; }
    if (heatMode == FAULT) { Serial.println("Refused: heater fault");       reply('E'); return; }
    if (cakeEmpty || cakePos >= CAKE_END) { Serial.println("Refused: no cake"); reply('E'); return; }
    reply('K');
    runOrder();
    return;
  }

  if (c == 'O') {                                    // a choice with no order running
    nextLetter(from);
    nextLetter(from);
    nextLetter(from);
    Serial.println("Refused: send S first");
    reply('E');
    return;
  }

  if (c == 'X') {                                    // nothing to cancel
    reply('K');
    return;
  }

  if (c == 'G') {                                    // the user paid: open the door
    reply('K');
    setOrderText("Door open");
    moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
    return;
  }

  if (c == 'T') {                                    // customer took the box
    reply('K');
    waitingPickup = false;
    if (doorPos != DOOR_CLOSED) {
      setOrderText("Door closing...");
      wait(DOOR_CLOSE_DELAY_MS);                     // time to pull the hand out
      moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
    }
    setOrderText("Ready");
    return;
  }

  // ---- tuning keys: laptop only, one move each ----
  if (from == &Serial) {
    if (c == 'f') {
      Serial.println("Rail forward 10 cm: measure how far it really went");
      railMove(10.0);
      return;
    }
    if (c == 'b') {                                  // push 60 deg forward from wherever it is, and stay
      int target = boxPos - (BOX_REST - BOX_PUSHED);  // each 'b' = 30 deg less
      if (target < 0) {
        target = 0;
      }
      Serial.println("Box pusher: push");
      moveServo(boxPusher, BOX_PUSH_PIN, boxPos, target, BOX_MS_PER_DEG);
      Serial.print("Box pusher at ");
      Serial.print(boxPos);
      Serial.println(" deg (press v to go back)");
      return;
    }
    if (c == 'm' || c == 'l') {                      // box pusher 10 deg: m back, l forward
      int target = boxPos - 10;
      if (c == 'l') {
        target = boxPos + 10;
      }
      if (target < 0) {
        target = 0;
      }
      if (target > 180) {
        target = 180;
      }
      moveServo(boxPusher, BOX_PUSH_PIN, boxPos, target, BOX_MS_PER_DEG);
      Serial.print("Box pusher at ");
      Serial.print(boxPos);
      Serial.print(" deg (start ");
      Serial.print(BOX_REST);
      Serial.print(", pushed ");
      Serial.print(BOX_PUSHED);
      Serial.println(")");
      return;
    }
    if (c == 'v') {                                  // back to the start position
      Serial.println("Box pusher: back to start");
      moveServo(boxPusher, BOX_PUSH_PIN, boxPos, BOX_REST, BOX_MS_PER_DEG);
      Serial.print("Box pusher at ");
      Serial.print(boxPos);
      Serial.println(" deg (start)");
      return;
    }
    if (c == 'c') {
      Serial.println("One cut");
      moveServo(cutter, CUTTER_PIN, cutPos, CUT_DOWN, CUT_MS_PER_DEG);
      moveServo(cutter, CUTTER_PIN, cutPos, CUT_UP, ARM_MS_PER_DEG);
      return;
    }
    if (c == 'k' || c == 'j') {                      // cake pusher 10 deg, no IR
      int target = cakePos + 10;
      if (c == 'j') {
        target = cakePos - 10;
      }
      if (target > CAKE_END) {
        target = CAKE_END;
      }
      if (target < CAKE_START) {
        target = CAKE_START;
      }
      moveServo(cakePusher, CAKE_PUSH_PIN, cakePos, target, PUSH_MS_PER_DEG);
      saveCakePos();
      Serial.print("Cake pusher at ");
      Serial.print(cakePos);
      Serial.print(" deg (start ");
      Serial.print(CAKE_START);
      Serial.print(", end ");
      Serial.print(CAKE_END);
      Serial.println(")");
      return;
    }
    if (c == 'h') {
      Serial.print("Servo angles now: box ");
      Serial.print(boxPos);
      Serial.print(", cake ");
      Serial.print(cakePos);
      Serial.print(", cutter ");
      Serial.print(cutPos);
      Serial.print(", door ");
      Serial.println(doorPos);
      return;
    }
    if (c == 'i') {
      Serial.println("Pushing until the IR sees a piece fall...");
      bool fell = pushUntilPieceFalls();
      saveCakePos();
      if (fell) {
        Serial.println("Piece fell (IR went LOW)");
      } else if (cakePos >= CAKE_END) {
        Serial.println("Pusher reached its end, no piece seen");
      } else {
        Serial.println("Pushed MAX_PUSH_PER_PIECE degrees, IR saw nothing");
      }
      Serial.print("Cake pusher now at ");
      Serial.print(cakePos);
      Serial.println(" deg");
      return;
    }
    if (c == 'p') {
      Serial.println("Pushing cake to MAIN_DISTANCE_CM");
      pushToMainDistance();
      saveCakePos();
      Serial.print("Cake pusher now at ");
      Serial.print(cakePos);
      Serial.println(" deg");
      return;
    }
    if (c == 'a') {
      Serial.println("Sprinkle flap A");
      servoMoving = true;
      sprinkleA.attach(SPRINKLE_A_PIN);
      sprinkleA.write(SPR_OPEN);
      wait(SPRINKLE_MS);
      sprinkleA.write(SPR_CLOSED);
      wait(SETTLE_MS);
      releaseServo(sprinkleA, SPRINKLE_A_PIN);
      servoMoving = false;
      return;
    }
    if (c == 'n') {
      Serial.println("Sprinkle flap B");
      servoMoving = true;
      sprinkleB.attach(SPRINKLE_B_PIN);
      sprinkleB.write(SPR_OPEN);
      wait(SPRINKLE_MS);
      sprinkleB.write(SPR_CLOSED);
      wait(SETTLE_MS);
      releaseServo(sprinkleB, SPRINKLE_B_PIN);
      servoMoving = false;
      return;
    }
    if (c == 'q') {                                  // pump 1 on/off, stays on until pressed again
      if (pump1Running) {
        digitalWrite(PUMP_1_PIN, PUMP_OFF);
        pump1Running = false;
        Serial.println("Pump 1 OFF");
      } else {
        digitalWrite(PUMP_1_PIN, PUMP_ON);
        pump1Running = true;
        pump1Since = millis();
        Serial.println("Pump 1 ON (press q again to stop, stops by itself after 30 s)");
      }
      return;
    }
    if (c == 'w') {                                  // pump 2 on/off
      if (pump2Running) {
        digitalWrite(PUMP_2_PIN, PUMP_OFF);
        pump2Running = false;
        Serial.println("Pump 2 OFF");
      } else {
        digitalWrite(PUMP_2_PIN, PUMP_ON);
        pump2Running = true;
        pump2Since = millis();
        Serial.println("Pump 2 ON (press w again to stop, stops by itself after 30 s)");
      }
      return;
    }
    if ((c == '1' || c == '2') && PUMPS_ON == false) {
      Serial.println("Pumps are paused (PUMPS_ON = false)");
      return;
    }
    if (c == '1' || c == '2') {
      int pump = PUMP_1_PIN;
      if (c == '2') {
        pump = PUMP_2_PIN;
      }
      Serial.print("Pump ");
      Serial.println((char)c);
      digitalWrite(pump, PUMP_ON);
      wait(SAUCE_MS);
      digitalWrite(pump, PUMP_OFF);
      return;
    }
    if (c == 'z') {                                  // full test: box, cut, push, sauce (asks), oven
      Serial.println("=== FULL TEST: box at the start, cake loaded, IR in place");
      moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
      Serial.println("Box...");
      moveServo(boxPusher, BOX_PUSH_PIN, boxPos, BOX_PUSHED, BOX_MS_PER_DEG);
      moveServo(boxPusher, BOX_PUSH_PIN, boxPos, BOX_REST, BOX_MS_PER_DEG);
      railMove(CM_TO_CAKE);
      Serial.println("Cutting...");
      moveServo(cutter, CUTTER_PIN, cutPos, CUT_DOWN, CUT_MS_PER_DEG);
      moveServo(cutter, CUTTER_PIN, cutPos, CUT_UP, ARM_MS_PER_DEG);
      Serial.println("Pushing until the slice falls...");
      bool fell = pushUntilPieceFalls();
      saveCakePos();
      if (fell == false) {
        Serial.println("No slice fell: the rail stays here. Test stopped.");
        moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
        return;
      }
      railMove(CM_TO_SAUCE);

      // ask for the sauce here, on the laptop
      Serial.println("SAUCE? type 1 = chocolate (20 s), 2 = caramel (30 s), 0 = none");
      int choice = -1;
      while (choice < 0) {
        heaterUpdate();                              // the oven keeps working while we wait
        if (Serial.available()) {
          int ch = Serial.read();
          if (ch == '0' || ch == '1' || ch == '2') {
            choice = ch - '0';
          }
        }
      }
      if (choice == 1) {
        Serial.println("Chocolate: pump 1 for 20 s");
        digitalWrite(PUMP_1_PIN, PUMP_ON);
        wait(SAUCE_CHOC_MS);
        digitalWrite(PUMP_1_PIN, PUMP_OFF);
      } else if (choice == 2) {
        Serial.println("Caramel: pump 2 for 30 s");
        digitalWrite(PUMP_2_PIN, PUMP_ON);
        wait(SAUCE_CARAMEL_MS);
        digitalWrite(PUMP_2_PIN, PUMP_OFF);
      } else {
        Serial.println("No sauce");
      }
      wait(SETTLE_MS);

      Serial.println("Into the oven...");
      moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
      railMove(CM_TO_HEAT);
      moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);

      Serial.println("Heating: 1 minute in the hood...");
      wait(Z_HEAT_MS);                               // oven keeps working while we wait
      Serial.println("Rail forward 5 cm");
      railMove(Z_AFTER_HEAT_CM);
      Serial.println("=== FULL TEST DONE (d opens the door)");
      return;
    }
    if (c == 'g') {
      Serial.println("Stations test: box should start at 10.5 cm");
      wait(2000);
      railMove(CM_TO_CAKE);
      Serial.println("Now at the CAKE (24.5 cm)");
      wait(3000);
      railMove(CM_TO_SAUCE);
      Serial.println("Now at the SAUCE (33 cm)");
      wait(3000);
      moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
      railMove(CM_TO_HEAT);
      moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
      Serial.println("Now in the HOOD (60 cm), door closed");
      return;
    }
    if (c == 'd') {
      if (doorPos == DOOR_CLOSED) {
        Serial.println("Door open");
        moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
      } else {
        Serial.println("Door close");
        moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
      }
      return;
    }
  }

  if (c == 'R') {                                    // new cake loaded
    moveServo(cakePusher, CAKE_PUSH_PIN, cakePos, CAKE_START, ARM_MS_PER_DEG);
    saveCakePos();
    cakeEmpty = false;
    setOrderText(waitingPickup ? "Take your box" : "Ready");
    reply('K');
    return;
  }

  reply('E');                                        // unknown letter
}

// =====================================================================
//  MOVES
// =====================================================================
// Like delay(), but the heater and the messages keep working.
// Long waits also refresh the OLED once a second.
void wait(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) {
    heaterUpdate();
    handleInput(true);
    if (ms >= 300 && millis() - lastOled >= 1000) showOled();
  }
}

// Lets a servo go and holds its signal wire at a solid 0 V, so noise from
// the temperature probe's wire can't make it twitch while it rests.
void releaseServo(Servo &s, int pin) {
  s.detach();
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

// Turns a servo slowly to 'target', one degree at a time.
// It is attached only while moving: a detached servo gets no signal,
// so it can't tick when the temperature probe is read.
void moveServo(Servo &s, int pin, int &pos, int target, int msPerDeg) {
  servoMoving = true;
  s.write(pos);                      // angle first, so attaching doesn't jump
  s.attach(pin);
  while (pos != target) {
    if (target > pos) {
      pos++;
    } else {
      pos--;
    }
    s.write(pos);
    wait(msPerDeg);
  }
  wait(SETTLE_MS);                   // let it arrive before letting go
  releaseServo(s, pin);
  servoMoving = false;
}

// ---------------- ultrasonic (manual timing, pulseIn was unreliable) ----------------
// How long a pin stays HIGH, in microseconds. 0 = timed out.
long measureHighUs(int pin, unsigned long timeoutUs) {
  unsigned long t0 = micros();
  while (digitalRead(pin) == LOW) {
    if (micros() - t0 > timeoutUs) {
      return 0;
    }
  }
  unsigned long t1 = micros();
  while (digitalRead(pin) == HIGH) {
    if (micros() - t1 > timeoutUs) {
      return 0;
    }
  }
  return micros() - t1;
}

int getDistanceCm() {
  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);

  long duration = measureHighUs(US_ECHO_PIN, 30000);
  if (duration == 0) {
    return 999;                                      // nothing heard
  }
  return duration / 58;
}

// middle of 3 readings, so one wrong reading doesn't matter
int getMedianDistanceCm() {
  int v[3];
  for (int i = 0; i < 3; i++) {
    v[i] = getDistanceCm();
    delay(25);
  }
  if (v[0] > v[1]) { int t = v[0]; v[0] = v[1]; v[1] = t; }
  if (v[1] > v[2]) { int t = v[1]; v[1] = v[2]; v[2] = t; }
  if (v[0] > v[1]) { int t = v[0]; v[0] = v[1]; v[1] = t; }
  return v[1];
}

bool distanceIsValid(int d) {
  if (d >= US_MIN_VALID_CM && d <= US_MAX_VALID_CM) {
    return true;
  }
  return false;
}

// one degree forward on the cake pusher
void cakeStep() {
  cakePos++;
  cakePusher.write(cakePos);
  wait(PUSH_MS_PER_DEG);
}

// Pushes the cake until the ultrasonic reads MAIN_DISTANCE_CM or less.
// Returns false if the pusher hit its end or the sensor kept failing.
bool pushToMainDistance() {
  int badReads = 0;
  bool result = false;
  servoMoving = true;
  cakePusher.write(cakePos);
  cakePusher.attach(CAKE_PUSH_PIN);
  while (cakePos < CAKE_END) {
    int d = getMedianDistanceCm();
    if (distanceIsValid(d) == false) {
      badReads++;
      if (badReads >= US_MAX_BAD_READS) {
        Serial.println("Ultrasonic: no good reading, stopped pushing");
        break;                                       // never push blindly
      }
      wait(20);
      continue;
    }
    badReads = 0;
    if (d <= MAIN_DISTANCE_CM) {
      result = true;                                 // cake front is in place
      break;
    }
    cakeStep();
  }
  wait(SETTLE_MS);
  releaseServo(cakePusher, CAKE_PUSH_PIN);
  servoMoving = false;
  return result;
}

// Pushes the cake forward until the IR goes LOW (the cut piece fell).
// Returns false if the pusher reached its end first.
bool pushUntilPieceFalls() {
  bool fell = false;
  int limit = cakePos + MAX_PUSH_PER_PIECE;          // never push more than this for one slice
  if (limit > CAKE_END) {
    limit = CAKE_END;
  }
  servoMoving = true;
  cakePusher.write(cakePos);
  cakePusher.attach(CAKE_PUSH_PIN);
  while (cakePos < limit) {
    if (digitalRead(PIECE_IR_PIN) == LOW) {          // piece passed the IR
      fell = true;
      break;
    }
    cakeStep();
  }
  wait(SETTLE_MS);
  releaseServo(cakePusher, CAKE_PUSH_PIN);
  servoMoving = false;

  // not seen yet: the slice may still be tipping over, keep watching the IR
  if (fell == false) {
    unsigned long t = millis();
    while (millis() - t < FALL_WAIT_MS) {
      if (digitalRead(PIECE_IR_PIN) == LOW) {
        fell = true;
        break;
      }
      wait(5);
    }
  }
  if (fell) {
    wait(PIECE_DROP_MS);                             // let it land in the box
  }
  return fell;
}

// Moves the belt forward by 'cm'.
void railMove(float cm) {
  long steps = lround(cm * STEPS_PER_CM);
  digitalWrite(RAIL_EN, LOW);                         // driver on
  delay(5);
  digitalWrite(RAIL_DIR, RAIL_FORWARD);
  delayMicroseconds(10);
  for (long i = 0; i < steps; i++) {
    digitalWrite(RAIL_STEP, HIGH);
    delayMicroseconds(STEP_US);
    digitalWrite(RAIL_STEP, LOW);
    delayMicroseconds(STEP_US);
  }
  digitalWrite(RAIL_EN, HIGH);                        // driver off
  wait(SETTLE_MS);
}

// =====================================================================
//  ONE ORDER
// =====================================================================
// Sends the box on to the hood without sauce/sprinkles/heat, so the
// rail is clear. Used when an order is cancelled or has no piece.
void clearBoxToHood(bool fromSauceStop) {
  if (fromSauceStop == false) {
    railMove(CM_TO_SAUCE);
  }
  // railMove(CM_TO_SPRINKLES);                    // SPRINKLES OFF for now
  moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);
  railMove(CM_TO_HEAT);
  moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
  busy = false;
  waitingPickup = true;                              // admin opens it ('G') and clears ('T')
  digitalWrite(LED_PIN, HIGH);
}

void runOrder() {
  busy = true;
  choiceReady = false;
  cancelAsked = false;
  digitalWrite(LED_PIN, LOW);
  Serial.println("=== ORDER STARTED");

  // 0) the oven door opens as soon as the order starts
  moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);

  // 1) box onto the rail
  setOrderText("Box...");
  moveServo(boxPusher, BOX_PUSH_PIN, boxPos, BOX_PUSHED, BOX_MS_PER_DEG);
  moveServo(boxPusher, BOX_PUSH_PIN, boxPos, BOX_REST, BOX_MS_PER_DEG);

  // 2) box under the cake
  railMove(CM_TO_CAKE);

  // 3) line the cake up at 12 cm (only with the ultrasonic switched on)
  if (USE_ULTRASONIC) {
    setOrderText("Lining up...");
    pushToMainDistance();
  }

  // 4) cut: arm down slowly, then back up
  setOrderText("Cutting...");
  moveServo(cutter, CUTTER_PIN, cutPos, CUT_DOWN, CUT_MS_PER_DEG);
  moveServo(cutter, CUTTER_PIN, cutPos, CUT_UP, ARM_MS_PER_DEG);

  // 5) push until the IR goes LOW = the piece fell in the box
  setOrderText("Pushing...");
  bool gotPiece = pushUntilPieceFalls();

  // 6) keep pushing until the cake front is back at 12 cm (ultrasonic only)
  //    IR only: the new cake front is left at the edge, ready for the next cut
  if (gotPiece && USE_ULTRASONIC) {
    pushToMainDistance();
  }
  saveCakePos();                                     // remember it over power-off
  if (cakePos >= CAKE_END) {
    cakeEmpty = true;                                // cake finished, load a new one
  }

  if (gotPiece == false) {                           // the IR never saw a slice fall
    // the rail does NOT move: the box stays under the cake
    setOrderText("No slice fell! Fix + T");
    reply('E');                                      // ESP cancels, nothing charged
    moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);   // door was opened at the start
    busy = false;
    waitingPickup = true;                            // no new order until 'T'
    digitalWrite(LED_PIN, HIGH);
    return;
  }

  // 7) to the sauce stop, then wait for the choice
  railMove(CM_TO_SAUCE);
  if (cancelAsked == false && choiceReady == false) {
    reply('W');                                      // tell the ESP we are waiting
    setOrderText("Waiting choice...");
    unsigned long t = millis();
    while (choiceReady == false && cancelAsked == false) {
      wait(20);                                      // heater + messages keep working
      if (millis() - t > WAIT_CHOICE_MS) {
        cancelAsked = true;                          // nobody answered
      }
    }
  }

  if (cancelAsked) {
    setOrderText("Cancelled: clear hood");
    clearBoxToHood(true);
    return;
  }

  int sauce = choiceSauce;
  int sprinkles = choiceSpr;
  int heat = choiceHeat;
  Serial.print("=== CHOICE: sauce ");
  Serial.print(sauce);
  Serial.print(", sprinkles ");
  Serial.print(sprinkles);
  Serial.print(", heat ");
  Serial.println(heat);

  // 8) sauce (skipped while the pumps are paused)
  if (PUMPS_ON && (sauce == 1 || sauce == 2)) {
    setOrderText("Sauce...");
    int pump = PUMP_1_PIN;
    unsigned long pumpMs = SAUCE_CHOC_MS;
    if (sauce == 2) {
      pump = PUMP_2_PIN;
      pumpMs = SAUCE_CARAMEL_MS;
    }
    digitalWrite(pump, PUMP_ON);
    wait(pumpMs);
    digitalWrite(pump, PUMP_OFF);
    wait(SETTLE_MS);
  }

  // 9) sprinkles: OFF for now, the box goes straight from the sauce to the hood
  // railMove(CM_TO_SPRINKLES);
  // if (sprinkles != 0) {
  //   setOrderText("Sprinkles...");
  //   if (sprinkles == 1 || sprinkles == 3) sprinkleA.write(SPR_OPEN);
  //   if (sprinkles == 2 || sprinkles == 3) sprinkleB.write(SPR_OPEN);
  //   wait(SPRINKLE_MS);
  //   sprinkleA.write(SPR_CLOSED);
  //   sprinkleB.write(SPR_CLOSED);
  //   wait(SETTLE_MS);
  // }

  // 10) box goes in (door is already open since the start), door closes
  setOrderText("Into the hood...");
  moveServo(door, DOOR_PIN, doorPos, DOOR_OPEN, DOOR_MS_PER_DEG);   // no move if already open
  railMove(CM_TO_HEAT);
  moveServo(door, DOOR_PIN, doorPos, DOOR_CLOSED, DOOR_MS_PER_DEG);
  reply('I');                                        // box in, door shut: the user pays now

  // 11) heat only if they asked for it
  if (heat == 1) {
    setOrderText("Heating...");
    wait(HEAT_TIME_MS);
  }

  // 12) done: the door stays shut until the ESP sends 'G' (paid)
  busy = false;
  waitingPickup = true;
  digitalWrite(LED_PIN, HIGH);
  setOrderText("Take your box");
  reply('D');
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  // PB3 and PB4 are JTAG pins at start-up: free them (SWD still works)
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  // relays: OFF first, then open-drain. A 5 V relay module doesn't fully
  // switch off with a 3.3 V HIGH; open-drain lets the pin go completely
  // (the module pulls it to 5 V itself). PB12, PB13, PB3 are 5 V tolerant.
  digitalWrite(PTC_RELAY_PIN, RELAY_OFF); pinMode(PTC_RELAY_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(PUMP_1_PIN, PUMP_OFF);     pinMode(PUMP_1_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(PUMP_2_PIN, PUMP_OFF);     pinMode(PUMP_2_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(PTC_RELAY_PIN, RELAY_OFF);
  digitalWrite(PUMP_1_PIN, PUMP_OFF);
  digitalWrite(PUMP_2_PIN, PUMP_OFF);
  pinMode(RAIL_EN, OUTPUT);       digitalWrite(RAIL_EN, HIGH);
  pinMode(RAIL_STEP, OUTPUT);     digitalWrite(RAIL_STEP, LOW);
  pinMode(RAIL_DIR, OUTPUT);
  pinMode(LED_PIN, OUTPUT);       digitalWrite(LED_PIN, HIGH);
  pinMode(PIECE_IR_PIN, INPUT_PULLUP);
  pinMode(US_TRIG_PIN, OUTPUT);   digitalWrite(US_TRIG_PIN, LOW);
  pinMode(US_ECHO_PIN, INPUT);

  // cake pusher: carry on from where it was before power-off
  loadCakePos();
  if (cakePos >= CAKE_END) {
    cakeEmpty = true;
  }

  // servos: angle FIRST, then attach, so they don't jump to 90 deg first.
  // Hold them half a second so they settle, then let go (detach): a
  // detached servo can't tick when the temperature probe is read.
  boxPusher.write(boxPos);           boxPusher.attach(BOX_PUSH_PIN);
  cakePusher.write(cakePos);         cakePusher.attach(CAKE_PUSH_PIN);
  cutter.write(cutPos);              cutter.attach(CUTTER_PIN);
  sprinkleA.write(SPR_CLOSED);       sprinkleA.attach(SPRINKLE_A_PIN);
  sprinkleB.write(SPR_CLOSED);       sprinkleB.attach(SPRINKLE_B_PIN);
  door.write(doorPos);               door.attach(DOOR_PIN);
  delay(500);
  releaseServo(boxPusher, BOX_PUSH_PIN);
  releaseServo(cakePusher, CAKE_PUSH_PIN);
  releaseServo(cutter, CUTTER_PIN);
  releaseServo(sprinkleA, SPRINKLE_A_PIN);
  releaseServo(sprinkleB, SPRINKLE_B_PIN);
  releaseServo(door, DOOR_PIN);

  Serial.begin(115200);              // USB, laptop
  espLink.begin(9600);               // ESP32
  delay(2000);                       // time to open the Serial Monitor

  probe.begin();
  probe.setWaitForConversion(false); // so heaterUpdate() never waits

  Wire.begin();
  oledOk = oled.begin(0x3C, true);
  if (oledOk) oled.setContrast(255);
  else Serial.println("OLED not found - check SCK/SDA");

  heatMode = RUNNING;                // start heating, like the oven code
  Serial.println("Rail board ready. Keys: s x r ? u | test order: S, O121, G, T");
  Serial.println("Tuning keys: f b v m l c i k j a n 1 2 q w d g h | z = full test");
  showOled();
}

// 'q' / 'w' safety: a pump left on by hand stops by itself
void checkPumpTimers() {
  if (pump1Running && millis() - pump1Since > PRIME_MAX_MS) {
    digitalWrite(PUMP_1_PIN, PUMP_OFF);
    pump1Running = false;
    Serial.println("Pump 1 OFF (30 s limit)");
  }
  if (pump2Running && millis() - pump2Since > PRIME_MAX_MS) {
    digitalWrite(PUMP_2_PIN, PUMP_OFF);
    pump2Running = false;
    Serial.println("Pump 2 OFF (30 s limit)");
  }
}

void loop() {
  heaterUpdate();
  checkPumpTimers();
  handleInput(false);
  if (millis() - lastOled >= 1000) showOled();
}