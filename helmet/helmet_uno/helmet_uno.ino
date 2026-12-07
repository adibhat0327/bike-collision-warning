/*
  ENG 003 - Bike Collision Warning System: HELMET
  Version for: Arduino Uno R3 + HC-05 + 2 ACTIVE buzzers + RGB LED

  The Raspberry Pi on the bike sends one line about every 100 ms:
      A,<L_hz>,<L_on_ms>,<L_off_ms>,<R_hz>,<R_on_ms>,<R_off_ms>\n
  e.g.  A,0,0,0,0,0,0            all clear
        A,1800,100,500,0,0,0     level 1 on the LEFT   (slow beeps)
        A,2500,100,200,0,0,0     level 2 on the LEFT   (faster)
        A,0,0,0,3200,60,60       level 3 on the RIGHT  (rapid)
  Active buzzers have one fixed pitch, so the level is heard as the beep RATE.
  The hz number only says "this side is on" (0 = off).

  WIRING
    HC-05 VCC   -> 5V
    HC-05 GND   -> GND
    HC-05 TXD   -> D10  (Arduino receives on D10)
    HC-05 RXD   <- D11  through a divider: 1k from D11 to RXD, 2k from RXD to GND
    HC-05 STATE -> not needed
    Left  buzzer (+) -> D7,  (-) -> GND   (active buzzer)
    Right buzzer (+) -> D8,  (-) -> GND   (active buzzer)
    RGB LED: Red -> 220R -> D6, Green -> 220R -> D5, Blue -> 220R -> D9,
             common leg -> GND (common cathode) or 5V (common anode, set below)

  LED
    blinking red  = no messages from the Pi (not connected, or Pi not running)
    solid green   = connected, all clear
    solid red     = connected, warning playing

  FAILSAFE: no message for 500 ms -> buzzers stop, then two short beeps
  (left, right) every 3 s until messages come back. So silence always means
  "connected and clear", never "broken".

  TEST WITHOUT THE PI: Serial Monitor, 9600 baud, "Newline", type a line
  such as  A,2500,100,200,0,0,0
*/
#include <SoftwareSerial.h>

const bool COMMON_ANODE = false;          // true if the RGB LED's long leg goes to 5V

SoftwareSerial bt(10, 11);                // RX, TX  (to HC-05)

const uint8_t BUZ[2] = {7, 8};            // left, right buzzer
const uint8_t LED_R = 6, LED_G = 5, LED_B = 9;

const unsigned long LINK_TIMEOUT = 500;   // ms without a message = link lost
const unsigned long LOST_PERIOD = 3000;   // link-lost double beep every 3 s

struct Pat { unsigned int hz, on, off; };
Pat pat[2] = {{0, 0, 0}, {0, 0, 0}};
unsigned long phaseStart[2] = {0, 0};     // when each side's current pattern began

unsigned long lastPacket = 0, lostStart = 0;
bool linkLost = true;

char bufBt[48], bufUsb[48];
byte lenBt = 0, lenUsb = 0;

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LED_R, COMMON_ANODE ? !r : r);
  digitalWrite(LED_G, COMMON_ANODE ? !g : g);
  digitalWrite(LED_B, COMMON_ANODE ? !b : b);
}

void buzz(bool left, bool right) {
  digitalWrite(BUZ[0], left ? HIGH : LOW);
  digitalWrite(BUZ[1], right ? HIGH : LOW);
}

// Parse "A,1,2,3,4,5,6" into pat[]. Returns true if it was a valid message.
bool parsePacket(char *line) {
  if (line[0] != 'A' || line[1] != ',') return false;
  long v[6];
  char *p = line + 2;
  for (int i = 0; i < 6; i++) {
    char *end;
    v[i] = strtol(p, &end, 10);
    if (end == p || v[i] < 0 || v[i] > 20000) return false;
    p = end;
    if (i < 5) {
      if (*p != ',') return false;
      p++;
    }
  }
  for (int s = 0; s < 2; s++) {
    Pat n = {(unsigned int)v[3 * s], (unsigned int)v[3 * s + 1], (unsigned int)v[3 * s + 2]};
    if (n.hz != pat[s].hz || n.on != pat[s].on || n.off != pat[s].off) {
      pat[s] = n;
      phaseStart[s] = millis();           // new warning starts with a beep straight away
    }
  }
  return true;
}

// Collect characters from one stream; on newline try to parse a message.
bool readFrom(Stream &s, char *buf, byte &len) {
  bool got = false;
  while (s.available()) {
    char c = s.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (parsePacket(buf)) got = true;
      len = 0;
    } else if (len < 47) {
      buf[len++] = c;
    } else {
      len = 0;                            // garbage / overflow: start over
    }
  }
  return got;
}

bool sideOn(int s, unsigned long now) {
  if (pat[s].hz == 0 || pat[s].on == 0) return false;
  unsigned long period = (unsigned long)pat[s].on + pat[s].off;
  return (now - phaseStart[s]) % period < pat[s].on;
}

void setup() {
  pinMode(BUZ[0], OUTPUT);
  pinMode(BUZ[1], OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  Serial.begin(9600);                     // USB: for testing from the Serial Monitor
  bt.begin(9600);                         // HC-05 default baud

  // power-on check: LED red, green, blue, then a short beep left, then right
  setRGB(1, 0, 0); delay(150);
  setRGB(0, 1, 0); delay(150);
  setRGB(0, 0, 1); delay(150);
  setRGB(0, 0, 0);
  buzz(1, 0); delay(80); buzz(0, 0); delay(120);
  buzz(0, 1); delay(80); buzz(0, 0);

  Serial.println(F("Helmet ready. Type e.g. A,2500,100,200,0,0,0"));
  lostStart = millis();
}

void loop() {
  unsigned long now = millis();
  bool got = readFrom(bt, bufBt, lenBt);
  got |= readFrom(Serial, bufUsb, lenUsb);
  if (got) {
    lastPacket = now;
    linkLost = false;
  }

  if (!linkLost && now - lastPacket > LINK_TIMEOUT) {
    linkLost = true;
    lostStart = now;
  }

  if (linkLost) {                         // silence + double beep every 3 s
    unsigned long k = (now - lostStart) % LOST_PERIOD;
    buzz(k < 80, k >= 160 && k < 240);
    setRGB((now / 400) % 2 == 0, 0, 0);   // blinking red
    return;
  }

  bool L = sideOn(0, now), R = sideOn(1, now);
  buzz(L, R);
  bool warning = pat[0].hz > 0 || pat[1].hz > 0;
  setRGB(warning, !warning, 0);           // red = warning, green = all clear
}
