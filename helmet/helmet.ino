/*
  ENG 003 - Bike Collision Warning System: HELMET (Arduino Nano + HC-05 + 2 passive buzzers)

  The Raspberry Pi on the bike sends one line about every 100 ms:
      A,<L_hz>,<L_on_ms>,<L_off_ms>,<R_hz>,<R_on_ms>,<R_off_ms>\n
  e.g.  A,0,0,0,0,0,0          all clear
        A,2500,100,200,0,0,0   level 2 warning on the LEFT
        A,0,0,0,3200,60,60     level 3 danger on the RIGHT
  This sketch just plays that pattern on the left / right buzzer.

  Wiring (from the design guide):
    HC-05 VCC/GND -> Nano 5V/GND
    HC-05 TXD     -> Nano D10   (SoftwareSerial RX)
    Nano D11      -> HC-05 RXD through a 1k / 2k divider (HC-05 RX is 3.3 V)
    Left buzzer + -> D5 via 100 ohm, other leg GND
    Right buzzer+ -> D6 via 100 ohm, other leg GND
    Battery + (via switch) -> VIN (7-12 V)

  Behaviour:
    - Rising chirp at power-on so the rider knows the helmet is on.
    - Never uses delay() in loop(): always listening.
    - tone() can only drive one pin at a time on a Nano, so if both sides are
      active it alternates left / right beeps, starting with the more urgent one.
    - FAILSAFE: no packet for 500 ms -> both buzzers silent, then two short
      low beeps every 3 s until packets come back, so a dead Pi / dead camera /
      lost Bluetooth is never mistaken for "all clear".
    - Packets typed into the USB Serial Monitor (9600 baud, "Newline") work
      too, so you can test every level without the Pi.
*/
#include <SoftwareSerial.h>

SoftwareSerial bt(10, 11);                 // RX, TX  (to HC-05)

const int PIN[2] = {5, 6};                 // left, right buzzer
const unsigned long LINK_TIMEOUT = 500;    // ms without a packet = link lost
const unsigned long LOST_PERIOD = 3000;    // link-lost chirp every 3 s
const unsigned int LOST_HZ = 900;          // low pitch for the link-lost chirp

struct Pat { unsigned int hz, on, off; };
Pat pat[2] = {{0, 0, 0}, {0, 0, 0}};

unsigned long lastPacket = 0;              // millis() of the last good packet
unsigned long nextBeep = 0;                // when the next beep may start
int turn = 0;                              // which side beeps next when both active
int sounding = -1;                         // pin index currently playing a tone
bool linkLost = true;
unsigned long lostStart = 0;

char bufBt[48], bufUsb[48];
byte lenBt = 0, lenUsb = 0;

// ---------------------------------------------------------------- helpers --
void quiet() {
  noTone(PIN[0]);
  noTone(PIN[1]);
  sounding = -1;
}

void beep(int side, unsigned int hz, unsigned int ms) {
  if (sounding >= 0 && sounding != side) noTone(PIN[sounding]);  // one pin at a time
  tone(PIN[side], hz, ms);                                       // stops itself after ms
  sounding = side;
}

void startupChirp() {                       // rising 3-note chirp, both ears
  const unsigned int notes[3] = {1500, 2200, 3000};
  for (int i = 0; i < 3; i++) {
    tone(PIN[i % 2], notes[i], 90);
    delay(110);
    noTone(PIN[i % 2]);
  }
}

// Parse "A,1,2,3,4,5,6" into pat[]. Returns true if it was a valid packet.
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
  pat[0] = {(unsigned int)v[0], (unsigned int)v[1], (unsigned int)v[2]};
  pat[1] = {(unsigned int)v[3], (unsigned int)v[4], (unsigned int)v[5]};
  return true;
}

// Collect characters from one stream; on newline try to parse a packet.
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
      len = 0;                              // garbage / overflow: start over
    }
  }
  return got;
}

// ------------------------------------------------------------------ main --
void setup() {
  pinMode(PIN[0], OUTPUT);
  pinMode(PIN[1], OUTPUT);
  Serial.begin(9600);                       // USB: for testing from the Serial Monitor
  bt.begin(9600);                           // HC-05 default baud
  startupChirp();
  Serial.println(F("Helmet ready. Type e.g. A,2500,100,200,0,0,0"));
  lostStart = millis();
}

void loop() {
  unsigned long now = millis();
  bool got = readFrom(bt, bufBt, lenBt);
  got |= readFrom(Serial, bufUsb, lenUsb);
  if (got) {
    lastPacket = now;
    if (linkLost) {                         // link just came back
      linkLost = false;
      quiet();
      nextBeep = now;
    }
  }

  // ---- failsafe: no packets -> silence + "link lost" double chirp every 3 s
  if (!linkLost && now - lastPacket > LINK_TIMEOUT) {
    linkLost = true;
    lostStart = now;
    quiet();
  }
  if (linkLost) {
    unsigned long k = (now - lostStart) % LOST_PERIOD;
    if (k < 80)                    { if (sounding != 0) beep(0, LOST_HZ, 80); }
    else if (k >= 160 && k < 240)  { if (sounding != 1) beep(1, LOST_HZ, 80); }
    else                           { sounding = -1; }
    return;
  }

  // ---- normal alert pattern
  bool L = pat[0].hz > 0, R = pat[1].hz > 0;
  if (!L && !R) {                           // all clear
    if (sounding >= 0) quiet();
    return;
  }
  if (now < nextBeep) return;

  int s;
  if (L && R) {
    // alternate; after a change of pattern start with the more urgent side
    s = turn;
    turn = 1 - turn;
  } else {
    s = L ? 0 : 1;
    turn = (pat[0].hz >= pat[1].hz) ? 0 : 1;
  }
  beep(s, pat[s].hz, pat[s].on);
  nextBeep = now + pat[s].on + pat[s].off;
}
