// ===================== SnackBot - ESP32 (UI + payment) ======================
// Runs: LCD, keypad, RFID cards, coin credit, balances.
// Moves nothing itself: it sends short commands to TWO Blue Pills.
// (No voice / DFPlayer any more.)
//
// CAKE FLOW:
//   1) user presses B  ->  'S' sent, the rail starts cutting and moving at once
//   2) while the cake travels the LCD asks: sauce, (topping), heat or not
//   3) the choice is sent as "O121", the rail tops it (and heats it if asked)
//   4) the rail says 'D'  ->  NOW the user pays (card or coins)
//   5) after paying, 'G' opens the oven door; '#' sends 'T' and it closes
//
// Link to the VENDING STM32 (Serial2):
//   ESP32 GPIO25 (TX)  ->  vending PA10 (RX)
//   ESP32 GPIO26 (RX)  <-  vending PA9  (TX)
// Link to the RAIL STM32 (Serial1):
//   ESP32 GPIO14 (TX)  ->  rail PA10 (RX)
//   ESP32 GPIO27 (RX)  <-  rail PA9  (TX)
// RC522 RST: tied to 3.3V (or wire it to GPIO2 and change the RST pin below).
// GND of every board connected together (must be!)
//
// Vending:  ESP -> STM 'P' ping, '1'..'8' vend coil N
//           STM -> ESP 'K' got it, 'D' done, 'E' error,
//                      'c' 1 EGP coin, 'h' 50 pt coin
// Rail:     ESP -> STM 'P' ping,
//                      'S' start a cake (cut, push, go to the sauce station, wait)
//                      "O" + sauce + sprinkles + heat (e.g. "O121") finish it
//                      'G' open the oven door (paid), 'T' box taken (door closes)
//                      'R' new cake loaded, 'X' cancel
//           STM -> ESP 'K' got it, 'W' waiting at the sauce station,
//                      'D' heated and in the hood, 'E' refused/failed, 'B' busy
//
// Coins and cards both pay. Coins become credit (in piasters, 1 EGP = 100 pt);
// the machine gives no change, so extra coins stay as credit for the next buy.
// ===========================================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Preferences.h>

// ================= Links to the two STM32s =================
#define VEND_RX 26
#define VEND_TX 25
#define RAIL_RX 27
#define RAIL_TX 14
HardwareSerial &vendLink = Serial2;   // pins set in setup()
HardwareSerial &railLink = Serial1;   // pins set in setup()

#define CMD_PING   'P'
#define CMD_START  'S'
#define CMD_TAKEN  'T'
#define CMD_RELOAD 'R'
#define CMD_CANCEL 'X'
#define CMD_OPEN   'G'
#define RES_OK     'K'
#define RES_WAIT   'W'
#define RES_DONE   'D'
#define RES_ERR    'E'
#define RES_BUSY   'B'
#define COIN_1EGP  'c'
#define COIN_50PT  'h'

const unsigned long DISPENSE_TIMEOUT = 15000;   // ms for a snack
const unsigned long CAKE_TIMEOUT     = 180000;  // ms for a whole cake order
const unsigned long CHOICE_TIMEOUT   = 60000;   // ms to pick sauce + topping + heat

// ================= LCD (I2C: SDA = 21, SCL = 22) =================
LiquidCrystal_I2C lcd(0x27, 20, 4);

// ================= Keypad =================
const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte rowPins[ROWS] = {32, 33, 16, 17};  // Keypad R1..R4
byte colPins[COLS] = {18, 19, 23, 4};   // Keypad C1..C4
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// ================= RFID RC522 =================
#define RFID_SS   5
#define RFID_SCK  13
#define RFID_MOSI 15
#define RFID_MISO 35
MFRC522 rfid(RFID_SS, UINT8_MAX);   // RST tied to 3.3V

// ================= Shop settings =================
const char* CURRENCY = "EGP";
const int PRICE[9] = {0, 5, 5, 6, 6, 7, 7, 8, 8};  // index = item number 1..8
const int CAKE_PRICE     = 15;     // slice of cake
const int SAUCE_PRICE    = 2;      // added if a sauce is chosen
const int SPRINKLE_PRICE = 2;      // added per sprinkle cup
const String ADMIN_PIN = "1234";   // CHANGE THIS
const unsigned long PAY_TIMEOUT = 30000;   // ms to tap a card or insert coins

// what the keys mean, shown on the screen (keep each name short: max 14 letters)
const char* SAUCE_NAME[3] = {"No sauce", "Chocolate", "Caramel"};
const char* SPR_NAME[4]   = {"None", "Choc chips", "Chocobon", "Both"};
const char* HEAT_NAME[2]  = {"Not heated", "Heated"};

// sprinkles are switched off on the rail for now: the topping question is
// skipped and nothing is charged for it. Set true when the rail does them again.
const bool SPRINKLES_ON = false;

// ================= State =================
Preferences prefs;

enum Mode { MENU, VENDING, CAKE_SAUCE, CAKE_SPRINKLES, CAKE_HEAT,
            CAKE_WAIT, PAY, CAKE_PICKUP, BAL_CHECK, ADMIN_PIN_ENTRY, ADMIN_MENU,
            ADMIN_CLEAR, TOPUP_CARD, TOPUP_AMOUNT, MODE_BUSY };
Mode mode = MENU;

enum Buy { BUY_ITEM, BUY_CAKE };
Buy buyType = BUY_ITEM;
int pendingItem = 0;              // snack 1..8
int cakeSauce = 0;                // 0 none, 1, 2
int cakeSprinkles = 0;            // 0 none, 1 A, 2 B, 3 both
int cakeHeat = 1;                 // 0 no, 1 yes
int payPrice = 0;                 // EGP for what is being bought
long coinCredit = 0;              // piasters inserted and not spent yet
bool cakeWaitingPickup = false;   // a paid box is in the hood
bool lastAcked = false;           // the STM said 'K' to the last command

// the cake order that is running right now
bool cakeRunning  = false;        // 'S' was sent and the rail is working
bool cakeDone     = false;        // the rail said 'D'
bool cakeFailed   = false;        // the rail said 'E' or 'B'
bool choiceSent   = false;        // "O121" was sent
bool railAcked    = false;        // the rail said 'K' to 'S'
unsigned long cakeStart = 0;
unsigned long choiceStart = 0;

unsigned long stateStart = 0;
String pinEntry = "";
String amountEntry = "";
String topupUid = "";

void showCredit();        // written further down
void showMenu();
void showCakePickup();
void pollCoins();

// A delay that still lets the coins work.
void waitMs(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) {
    pollCoins();
    delay(5);
  }
}

// ================= Coins =================
// Counts a coin letter from the vending STM. Returns true if it was a coin.
bool coinByte(char r) {
  if (r == COIN_1EGP) {
    coinCredit += 100;
  } else if (r == COIN_50PT) {
    coinCredit += 50;
  } else {
    return false;
  }
  Serial.print("Coin! credit (pt) = ");
  Serial.println(coinCredit);
  return true;
}

// Reads coin letters that arrive while we are not talking to the vending STM.
void pollCoins() {
  bool got = false;
  while (vendLink.available()) {
    if (coinByte(vendLink.read())) {
      got = true;
    }
  }
  if (got && mode == PAY) {
    showCredit();
  }
}

// ================= Rail link (never blocks) =================
// Reads whatever the rail sent and remembers it. Called from loop().
void pollRail() {
  while (railLink.available()) {
    char r = railLink.read();
    Serial.print("<- rail: ");
    Serial.println(r);
    if (r == RES_OK) {
      railAcked = true;
    } else if (r == RES_WAIT) {
      // the cake is parked at the sauce station, nothing to do here:
      // the choice is sent as soon as the user picks it
    } else if (r == RES_DONE) {
      cakeDone = true;
    } else if (r == RES_ERR || r == RES_BUSY) {
      cakeFailed = true;
    }
  }
}

// ================= Vending link (blocking, snacks are quick) =================
// Sends a command and waits for 'D' or 'E'.
// Returns 'D', 'E', 'T' (acked but timed out) or 'N' (no answer at all).
char sendCommand(HardwareSerial &link, const char* cmd, unsigned long timeoutMs) {
  bool isVend = (&link == &vendLink);
  while (link.available()) {                 // clear old bytes (coins still count)
    char r = link.read();
    if (isVend) {
      coinByte(r);
    }
  }
  link.print(cmd);
  if (isVend) {
    Serial.print("-> vending: ");
  } else {
    Serial.print("-> rail: ");
  }
  Serial.println(cmd);

  lastAcked = false;
  unsigned long t = millis();
  while (millis() - t < timeoutMs) {
    if (link.available()) {
      char r = link.read();
      if (isVend && coinByte(r)) {
        continue;
      }
      Serial.print("<- ");
      Serial.println(r);
      if (r == RES_OK) {
        lastAcked = true;
        continue;
      }
      if (r == RES_DONE || r == RES_ERR) {
        return r;
      }
      if (r == RES_BUSY) {
        return RES_ERR;
      }
    }
  }
  if (lastAcked) {
    return 'T';
  }
  return 'N';
}

// Sends one letter and waits up to 1 s for 'K'.
bool sendAndWaitOk(HardwareSerial &link, char c) {
  bool isVend = (&link == &vendLink);
  while (link.available()) {
    char r = link.read();
    if (isVend) {
      coinByte(r);
    }
  }
  link.write(c);
  unsigned long t = millis();
  while (millis() - t < 1000) {
    if (link.available()) {
      char r = link.read();
      if (isVend && coinByte(r)) {
        continue;
      }
      if (r == RES_OK) {
        return true;
      }
    }
  }
  return false;
}

// ================= Helpers =================
bool readCard(String &uid) {
  if (!rfid.PICC_IsNewCardPresent()) return false;
  if (!rfid.PICC_ReadCardSerial()) return false;
  uid = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) uid += "0";
    uid += String(rfid.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  Serial.print("Card UID: ");
  Serial.println(uid);
  return true;
}

long getBalance(const String &uid) { return prefs.getLong(uid.c_str(), 0); }
void setBalance(const String &uid, long bal) { prefs.putLong(uid.c_str(), bal); }

// what the cake costs with the choices made so far
int cakeTotal() {
  int cups = 0;
  if (cakeSprinkles == 3) {
    cups = 2;
  } else if (cakeSprinkles != 0) {
    cups = 1;
  }
  int extra = 0;
  if (cakeSauce != 0) {
    extra = SAUCE_PRICE;
  }
  return CAKE_PRICE + extra + cups * SPRINKLE_PRICE;
}

// ================= LCD helpers (20 x 4) =================
// Every row is written as exactly 20 letters: longer text is cut,
// shorter text is padded with spaces so old letters are wiped.
void lcdLine(int row, const char* text) {
  char buf[21];
  int i = 0;
  while (i < 20 && text[i] != 0) {
    buf[i] = text[i];
    i++;
  }
  while (i < 20) {
    buf[i] = ' ';
    i++;
  }
  buf[20] = 0;
  lcd.setCursor(0, row);
  lcd.print(buf);
}

// writes all 4 rows at once (use "" for an empty row)
void lcdScreen(const char* r0, const char* r1, const char* r2, const char* r3) {
  lcdLine(0, r0);
  lcdLine(1, r1);
  lcdLine(2, r2);
  lcdLine(3, r3);
}

// piasters as "12.50" into buf
void moneyText(long pt, char* buf, int size) {
  snprintf(buf, size, "%ld.%02ld", pt / 100, pt % 100);
}

// ================= Screens =================
void showMenu() {
  mode = MENU;
  lcdScreen("A: Snacks",
            "B: Cake",
            "C: Balance",
            "D: Admin");
}

void showVending() {
  mode = VENDING;
  lcdScreen("SNACKS",
            "Enter item 1 to 8",
            "",
            "*: back");
}

void showCakePickup() {
  mode = CAKE_PICKUP;
  lcdScreen("Your cake is ready!",
            "Take the box from",
            "the heating hood",
            "#: I took it");
}

// asked WHILE the cake is being cut and moved
void showCakeSauce() {
  mode = CAKE_SAUCE;
  choiceStart = millis();
  char r1[21], r2[21], r3[21];
  snprintf(r1, sizeof(r1), "0: %s", SAUCE_NAME[0]);
  snprintf(r2, sizeof(r2), "1: %s", SAUCE_NAME[1]);
  snprintf(r3, sizeof(r3), "2: %s", SAUCE_NAME[2]);
  lcdScreen("Cutting... SAUCE?", r1, r2, r3);
}

void showCakeSprinkles() {
  mode = CAKE_SPRINKLES;
  char r1[21], r2[21], r3[21];
  snprintf(r1, sizeof(r1), "0: %s   3: %s", SPR_NAME[0], SPR_NAME[3]);
  snprintf(r2, sizeof(r2), "1: %s", SPR_NAME[1]);
  snprintf(r3, sizeof(r3), "2: %s", SPR_NAME[2]);
  lcdScreen("Moving... TOPPING?", r1, r2, r3);
}

void showCakeHeat() {
  mode = CAKE_HEAT;
  char r3[21];
  if (SPRINKLES_ON) {
    snprintf(r3, sizeof(r3), "Topping: %s", SPR_NAME[cakeSprinkles]);
  } else {
    snprintf(r3, sizeof(r3), "Sauce: %s", SAUCE_NAME[cakeSauce]);
  }
  lcdScreen("Heat it? ",
            "1: Yes, warm",
            "0: No, as it is",
            r3);
}

// choice sent, the rail is finishing (and heating if asked)
void showCakeWait() {
  mode = CAKE_WAIT;
  char r1[21], r2[21], r3[21];
  snprintf(r1, sizeof(r1), "Sauce: %s", SAUCE_NAME[cakeSauce]);
  if (SPRINKLES_ON) {
    snprintf(r2, sizeof(r2), "Topping: %s", SPR_NAME[cakeSprinkles]);
  } else {
    r2[0] = 0;
  }
  snprintf(r3, sizeof(r3), "%s - %d %s", HEAT_NAME[cakeHeat], cakeTotal(), CURRENCY);
  lcdScreen("Making your cake...", r1, r2, r3);
}

// row 2 of the pay screen: the coins inserted so far
void showCredit() {
  char m[12];
  moneyText(coinCredit, m, sizeof(m));
  char r[21];
  snprintf(r, sizeof(r), "Coins: %s %s", m, CURRENCY);
  lcdLine(2, r);
}

void showPay() {
  mode = PAY;
  stateStart = millis();
  char r0[21];
  if (buyType == BUY_ITEM) {
    snprintf(r0, sizeof(r0), "Item %d: %d %s", pendingItem, payPrice, CURRENCY);
  } else {
    snprintf(r0, sizeof(r0), "Cake: %d %s", payPrice, CURRENCY);
  }
  lcdLine(0, r0);
  lcdLine(1, "Tap card or coins");
  showCredit();
  if (buyType == BUY_ITEM) {
    lcdLine(3, "*: cancel");
  } else {
    lcdLine(3, "Pay to open hood");
  }
}

void showBalanceCheck() {
  mode = BAL_CHECK;
  stateStart = millis();
  lcdScreen("CHECK BALANCE",
            "Tap your card",
            "",
            "*: cancel");
}

void showAdminPin() {
  mode = ADMIN_PIN_ENTRY;
  pinEntry = "";
  lcdScreen("ADMIN PIN:",
            "",
            "",
            "#: ok    *: cancel");
}

void showAdminMenu() {
  mode = ADMIN_MENU;
  lcdScreen("1: Top up a card",
            "2: New cake loaded",
            "3: Clear the hood",
            "*: exit");
}

// the oven door is open so the admin can take the box out
void showAdminClear() {
  mode = ADMIN_CLEAR;
  lcdScreen("HOOD DOOR OPEN",
            "Take the box out,",
            "then press #",
            "");
}

void showTopupCard() {
  mode = TOPUP_CARD;
  stateStart = millis();
  lcdScreen("TOP UP",
            "Tap the card",
            "",
            "*: cancel");
}

void showTopupAmount() {
  mode = TOPUP_AMOUNT;
  amountEntry = "";
  char r0[21];
  snprintf(r0, sizeof(r0), "Amount to add (%s)", CURRENCY);
  lcdScreen(r0,
            "",
            "",
            "#: ok    *: cancel");
}

// a short message, then back to a screen
void showMessage(const char* line1, const char* line2) {
  lcdScreen(line1, line2, "", "");
  waitMs(2000);
}

// ================= Cake order =================
// Starts the rail straight away, then the questions come while it works.
void startCake() {
  if (cakeWaitingPickup) {      // the last box is still in the hood
    showMessage("Take the last box", "from the hood first");
    showCakePickup();
    return;
  }
  if (cakeRunning) {
    return;
  }

  while (railLink.available()) {
    railLink.read();
  }
  railLink.write(CMD_START);
  Serial.println("-> rail: S");

  buyType      = BUY_CAKE;
  cakeRunning  = true;
  cakeDone     = false;
  cakeFailed   = false;
  choiceSent   = false;
  railAcked    = false;
  cakeSauce    = 0;
  cakeSprinkles = 0;
  cakeHeat     = 1;
  cakeStart    = millis();

  showCakeSauce();
}

// Sends the choice to the rail, the cake is waiting at the sauce station.
void sendChoice() {
  char cmd[5] = { 'O', (char)('0' + cakeSauce), (char)('0' + cakeSprinkles),
                  (char)('0' + cakeHeat), 0 };
  railLink.print(cmd);
  Serial.print("-> rail: ");
  Serial.println(cmd);
  choiceSent = true;
  showCakeWait();
}

// Something went wrong: tell the rail to stop, no money is taken.
void abortCake(const char* line1, const char* line2) {
  railLink.write(CMD_CANCEL);
  cakeRunning = false;
  cakeDone = false;
  cakeFailed = false;
  choiceSent = false;
  showMessage(line1, line2);
  showMenu();
}

// ================= Buying =================
// Only snacks are made here: a cake is already finished before paying.
char makeIt() {
  mode = MODE_BUSY;
  lcdLine(2, "Dispensing...");
  char cmd[2] = { (char)('0' + pendingItem), 0 };
  return sendCommand(vendLink, cmd, DISPENSE_TIMEOUT);
}

// Shows the snack result on line 4, then the next screen.
void showResult(char r) {
  if (r == RES_DONE) {
    lcdLine(3, "Done! Enjoy :)");
  } else if (r == 'N') {
    lcdLine(3, "No reply - refunded");
  } else {
    lcdLine(3, "Error - refunded");
  }
  waitMs(3500);
  showVending();
}

// The cake is paid for: open the oven door, then let them take it.
void cakePaid() {
  cakeRunning = false;
  cakeDone = false;
  choiceSent = false;
  cakeWaitingPickup = true;
  waitMs(1800);
  if (sendAndWaitOk(railLink, CMD_OPEN) == false) {
    showMessage("Door did not open", "Call for help");
  }
  showCakePickup();
}

void payWithCard(const String &uid) {
  long bal = getBalance(uid);

  if (bal < payPrice) {
    char r1[21], r2[21];
    snprintf(r1, sizeof(r1), "Balance: %ld %s", bal, CURRENCY);
    snprintf(r2, sizeof(r2), "Price:   %d %s", payPrice, CURRENCY);
    lcdScreen("Not enough balance", r1, r2, "You can use coins");
    waitMs(4000);
    showPay();                       // they can still use coins
    return;
  }

  setBalance(uid, bal - payPrice);   // charge first, refund if it fails
  char r0[21], r1[21];
  snprintf(r0, sizeof(r0), "Paid %d %s", payPrice, CURRENCY);
  snprintf(r1, sizeof(r1), "Balance: %ld %s", bal - payPrice, CURRENCY);
  lcdScreen(r0, r1, "", "");

  if (buyType == BUY_CAKE) {         // the cake is already made and heated
    cakePaid();
    return;
  }

  char r = makeIt();
  if (r != RES_DONE) {
    setBalance(uid, bal);            // refund
  }
  showResult(r);
}

void payWithCoins() {
  coinCredit -= (long)payPrice * 100;        // spend the coins first
  char m[12], r1[21];
  moneyText(coinCredit, m, sizeof(m));
  snprintf(r1, sizeof(r1), "Credit left: %s", m);
  lcdScreen("Paid with coins", r1, "", "");

  if (buyType == BUY_CAKE) {
    cakePaid();
    return;
  }

  char r = makeIt();
  if (r != RES_DONE) {
    coinCredit += (long)payPrice * 100;      // refund as credit
  }
  showResult(r);
}

void processBalanceCheck(const String &uid) {
  char r1[21];
  snprintf(r1, sizeof(r1), "%ld %s", getBalance(uid), CURRENCY);
  lcdScreen("Your balance:", r1, "", "");
  waitMs(4000);
  showMenu();
}

void processTopup() {
  long add = amountEntry.toInt();
  long bal = getBalance(topupUid) + add;
  setBalance(topupUid, bal);
  char r0[21], r1[21];
  snprintf(r0, sizeof(r0), "Added %ld %s", add, CURRENCY);
  snprintf(r1, sizeof(r1), "New balance: %ld", bal);
  lcdScreen(r0, r1, "", "");
  waitMs(3000);
  showMenu();
}

// ================= Setup / loop =================
void setup() {
  Serial.begin(115200);
  vendLink.begin(9600, SERIAL_8N1, VEND_RX, VEND_TX);
  railLink.begin(9600, SERIAL_8N1, RAIL_RX, RAIL_TX);

  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.clear();

  SPI.begin(RFID_SCK, RFID_MISO, RFID_MOSI, RFID_SS);
  rfid.PCD_Init();
  Serial.print("RC522 firmware version: 0x");
  Serial.println(rfid.PCD_ReadRegister(MFRC522::VersionReg), HEX);  // 0x91 or 0x92 = OK

  prefs.begin("snackbot", false);

  lcdScreen("Welcome to SnackBot", "", "Snack link: ...", "Cake link:  ...");
  if (sendAndWaitOk(vendLink, CMD_PING)) {
    lcdLine(2, "Snack link: OK");
  } else {
    lcdLine(2, "Snack link: NO REPLY");
  }
  if (sendAndWaitOk(railLink, CMD_PING)) {
    lcdLine(3, "Cake link:  OK");
  } else {
    lcdLine(3, "Cake link: NO REPLY");
  }
  delay(2000);

  showMenu();
}

void loop() {
  pollCoins();                               // coins count on every screen
  pollRail();                                // the rail talks while we ask

  // ---- a cake order is running in the background ----
  if (cakeRunning) {
    if (cakeFailed) {
      abortCake("Cake failed", "Nothing was charged");
      return;
    }
    // once the cake is finished it can no longer time out
    if (cakeDone == false && millis() - cakeStart > CAKE_TIMEOUT) {
      abortCake("Cake timed out", "Nothing was charged");
      return;
    }
    // they took too long to choose: cancel, the rail is holding the cake
    if (choiceSent == false && millis() - choiceStart > CHOICE_TIMEOUT) {
      abortCake("No answer given", "Order cancelled");
      return;
    }
    // the rail finished and heated it ('D'): now they pay
    if (cakeDone && mode != PAY) {
      payPrice = cakeTotal();
      buyType = BUY_CAKE;
      showPay();
      return;
    }
  }

  // ---- payment screen: coins or card ----
  if (mode == PAY) {
    if (coinCredit >= (long)payPrice * 100) {
      payWithCoins();
      return;
    }
    String uid;
    if (readCard(uid)) {
      payWithCard(uid);
      return;
    }
    // a snack can be given up on, a finished cake cannot
    if (buyType == BUY_ITEM && millis() - stateStart > PAY_TIMEOUT) {
      showVending();
      return;
    }
    if (buyType == BUY_CAKE && millis() - stateStart > PAY_TIMEOUT) {
      lcdLine(1, "Waiting for payment");
      stateStart = millis();          // keep asking, the cake is made
    }
  }

  // ---- other card screens ----
  if (mode == BAL_CHECK || mode == TOPUP_CARD) {
    if (millis() - stateStart > PAY_TIMEOUT) { showMenu(); return; }
    String uid;
    if (readCard(uid)) {
      if (mode == BAL_CHECK) { processBalanceCheck(uid); return; }
      if (mode == TOPUP_CARD) { topupUid = uid; showTopupAmount(); return; }
    }
  }

  // ---- keypad ----
  char k = keypad.getKey();
  if (!k) return;
  Serial.print("Key: ");
  Serial.println(k);

  // '*' goes back, but not out of a cake that is already being made
  if (k == '*') {
    if (cakeRunning || cakeWaitingPickup || mode == ADMIN_CLEAR) {
      return;
    }
    showMenu();
    return;
  }

  switch (mode) {
    case MENU:
      if (k == 'A') showVending();
      else if (k == 'B') startCake();
      else if (k == 'C') showBalanceCheck();
      else if (k == 'D') showAdminPin();
      break;

    case VENDING:
      if (k >= '1' && k <= '8') {
        buyType = BUY_ITEM;
        pendingItem = k - '0';
        payPrice = PRICE[pendingItem];
        showPay();
      }
      break;

    case CAKE_SAUCE:
      if (k >= '0' && k <= '2') {
        cakeSauce = k - '0';
        if (SPRINKLES_ON) {
          showCakeSprinkles();
        } else {
          cakeSprinkles = 0;            // no topping, not charged
          showCakeHeat();
        }
      }
      break;

    case CAKE_SPRINKLES:
      if (k >= '0' && k <= '3') {
        cakeSprinkles = k - '0';
        showCakeHeat();
      }
      break;

    case CAKE_HEAT:
      if (k == '0' || k == '1') {
        cakeHeat = k - '0';
        sendChoice();
      }
      break;

    case CAKE_PICKUP:
      if (k == '#') {
        if (sendAndWaitOk(railLink, CMD_TAKEN)) {
          cakeWaitingPickup = false;
          showMessage("Thank you!", "Enjoy your cake");
        } else {
          showMessage("Cake link:", "no reply");
        }
        showMenu();
      }
      break;

    case ADMIN_PIN_ENTRY:
      if (k >= '0' && k <= '9' && pinEntry.length() < 8) {
        pinEntry += k;
        char stars[21];
        unsigned n = pinEntry.length();
        for (unsigned i = 0; i < n; i++) {
          stars[i] = '*';
        }
        stars[n] = 0;
        lcdLine(1, stars);
      } else if (k == '#') {
        if (pinEntry == ADMIN_PIN) {
          showAdminMenu();
        } else {
          showMessage("Wrong PIN", "");
          showMenu();
        }
      }
      break;

    case ADMIN_MENU:
      if (k == '1') {
        showTopupCard();
      } else if (k == '2') {
        if (sendAndWaitOk(railLink, CMD_RELOAD)) {
          showMessage("New cake:", "pusher went back");
        } else {
          showMessage("New cake:", "no reply");
        }
        showAdminMenu();
      } else if (k == '3') {
        if (sendAndWaitOk(railLink, CMD_OPEN)) {
          showAdminClear();               // door open, wait for '#'
        } else {
          showMessage("Cake link:", "no reply");
          showAdminMenu();
        }
      }
      break;

    case ADMIN_CLEAR:
      if (k == '#') {
        if (sendAndWaitOk(railLink, CMD_TAKEN)) {   // door closes
          cakeWaitingPickup = false;
          cakeRunning = false;
          cakeDone = false;
          choiceSent = false;
          showMessage("Hood cleared", "Rail ready");
        } else {
          showMessage("Cake link:", "no reply");
        }
        showAdminMenu();
      }
      break;

    case TOPUP_AMOUNT:
      if (k >= '0' && k <= '9' && amountEntry.length() < 4) {
        amountEntry += k;
        lcdLine(1, amountEntry.c_str());
      } else if (k == '#' && amountEntry.toInt() > 0) {
        processTopup();
      }
      break;

    default:
      break;
  }
}