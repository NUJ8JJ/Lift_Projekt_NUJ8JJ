#include <Arduino.h>
#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>

hd44780_I2Cexp lcd;  
bool lcdReady = false;

constexpr uint8_t floorCount = 9;
constexpr unsigned long debounceMs = 25;

const uint8_t cabinPins[floorCount] = {10, 9, 8, 7, 6, 5, 4, 3, 2};
const uint8_t callPins[floorCount]  = {22, 23, 24, 25, 26, 27, 28, 29, 30};
const uint8_t bluePins[floorCount]  = {31, 32, 33, 34, 35, 36, 37, 38, 39};
const uint8_t redPins[floorCount]   = {40, 41, 42, 43, 44, 45, 46, 47, 48};

constexpr uint8_t segmentCount = 7;
constexpr uint8_t segmentPins[segmentCount] = {A0, A1, A2, A3, A4, A5, A6}; 
constexpr uint8_t digitSegments[7] = { 
  0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101
};

constexpr uint8_t Q   = 6;
constexpr int32_t T_H = 1;
constexpr int32_t T_M = 3;
constexpr int32_t T_R = 0;
constexpr unsigned long HALADAS_MS  = 1000UL * T_H;  // K-06
constexpr unsigned long MEGALLAS_MS = 1000UL * T_M;  // K-10, K-12, K-13
constexpr unsigned long HIBA_MS     = 3000UL;        // K-11

constexpr uint8_t NINCS = 0xFF;

uint8_t f = 0;               // aktuális szint
int8_t  d = 0;               // menetirány: +1, −1, 0
bool    allo = true;         // áll a lift egy szinten (K-04)
uint8_t h[floorCount] = {};  // nyitott hívások
uint8_t u[floorCount] = {};  // utasok célszintenként
uint8_t n = 0;               // utasszám

struct Button {
  bool rawPressed = false;
  bool stablePressed = false;
  unsigned long changedAt = 0;

  bool newPress(bool pressed, unsigned long now) {
    if (pressed != rawPressed) {
      rawPressed = pressed;
      changedAt = now;
    }
    if (rawPressed == stablePressed || now - changedAt < debounceMs) {
      return false;
    }
    stablePressed = rawPressed;
    return stablePressed;
  }
};

Button cabinButtons[floorCount];
Button callButtons[floorCount];

void showPassengers(uint8_t value) {
  const uint8_t activeSegments = digitSegments[value];
  for (uint8_t segment = 0; segment < segmentCount; segment++) {
    const bool segmentOn = (activeSegments & (1U << segment)) != 0;
    digitalWrite(segmentPins[segment], segmentOn ? HIGH : LOW);
  }
}

void showPosition(uint8_t floor) {  // K-07
  for (uint8_t s = 0; s < floorCount; s++) {
    digitalWrite(redPins[s], s == floor ? HIGH : LOW);
  }
}

void floorText(char *buf, uint8_t s) {
  if (s == 0) {
    strcpy(buf, "FSZ");
  } else {
    buf[0] = '0' + s;
    buf[1] = '\0';
  }
}

void stopLine(char *buf, uint8_t s, const char *what) {
  if (s == 0) {
    snprintf(buf, 17, "FSZ: %s", what);
  } else {
    snprintf(buf, 17, "%u. szint: %s", (unsigned)s, what);
  }
}

void lcdWrite(const char *line1, const char *line2) {
  if (!lcdReady) return;
  lcd.clear();
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

//modell

int8_t sgn(int v) { return (v > 0) - (v < 0); }

// D) W_c: előretekintő útvonal, (8)–(14)
int32_t szamolW(uint8_t f, int8_t d, const uint8_t h[], const uint8_t u[], uint8_t c) {
  bool    H[floorCount];
  uint8_t U[floorCount];
  int32_t T[floorCount];
  bool    Tset[floorCount];
  uint8_t ell = 0;
  for (uint8_t s = 0; s < floorCount; s++) {
    H[s] = h[s] != 0;
    U[s] = u[s];
    T[s] = 0;
    Tset[s] = false;
    ell += u[s];
  }
  uint8_t p = f;
  int32_t t = 0;
  uint8_t r = c;
  int8_t delta = (c != f) ? sgn((int)c - (int)f) : d;

  for (uint8_t guard = 0; guard < 2 * floorCount + 2; guard++) {
    t += T_H * abs((int)r - (int)p);
    if (r != p) delta = sgn((int)r - (int)p);
    p = r;
    if (!Tset[p]) { T[p] = t; Tset[p] = true; }
    ell -= U[p];                      // kiszállás
    U[p] = 0;
    uint8_t b = 0;
    if (H[p]) {                       // beszállás
      H[p] = false;
      ell++;
      b = 1;
    }
    t += T_M + T_R * b;

    // következő: menetirányban legközelebbi feladat, ha nincs, a legközelebbi
    uint8_t bestAhead = NINCS, bestAny = NINCS;
    int distAhead = 100, distAny = 100;
    for (uint8_t s = 0; s < floorCount; s++) {
      const bool inR = (U[s] > 0) || (ell < Q && H[s]);
      if (!inR) continue;
      const int dist = abs((int)s - (int)p);
      if (dist < distAny) { distAny = dist; bestAny = s; }
      if (delta * ((int)s - (int)p) > 0 && dist < distAhead) { distAhead = dist; bestAhead = s; }
    }
    if (bestAny == NINCS) break;
    r = (bestAhead != NINCS) ? bestAhead : bestAny;
  }

  for (uint8_t s = 0; s < floorCount; s++) {  // ki nem szolgált hívás (13)
    if (H[s]) { T[s] = t + T_H * abs((int)s - (int)p); Tset[s] = true; }
  }

  int32_t W = 0;
  for (uint8_t s = 0; s < floorCount; s++) {
    if (h[s] || u[s]) W += (int32_t)(h[s] + u[s]) * T[s];
  }
  return W;
}

// (i, c) ∈ E, (7)
bool elozes(uint8_t f, uint8_t i, uint8_t c) {
  if (i == c) return false;
  const int di = (int)i - (int)f, dc = (int)c - (int)f;
  if (!(abs(di) < abs(dc))) return false;
  return (i == f) || (sgn(di) == sgn(dc));
}

// C) Következő megálló, (23)–(24); NINCS, ha J = ∅
uint8_t kovetkezoMegallo(uint8_t f, int8_t d, const uint8_t h[], const uint8_t u[]) {
  uint8_t n = 0;
  for (uint8_t s = 0; s < floorCount; s++) n += u[s];
  bool J[floorCount], z[floorCount], k[floorCount];
  bool Jempty = true;
  for (uint8_t s = 0; s < floorCount; s++) {
    J[s] = (h[s] == 1) || (u[s] >= 1);
    z[s] = J[s] && (u[s] == 0) && (n == Q);
    k[s] = J[s] && ((u[s] >= 1) || (h[s] == 1 && n <= Q - 2));
    if (J[s]) Jempty = false;
  }
  if (Jempty) return NINCS;

  bool a = false;
  if (d != 0) {
    for (uint8_t i = 0; i < floorCount; i++) {
      if (J[i] && d * ((int)i - (int)f) >= 0 && !z[i]) { a = true; break; }
    }
  }

  bool inF[floorCount];
  uint8_t Fcount = 0, Fonly = NINCS;
  for (uint8_t c = 0; c < floorCount; c++) {
    inF[c] = false;
    if (!J[c]) continue;
    const bool k2 = z[c];
    const bool k3 = a && (d * ((int)c - (int)f) < 0);
    bool k4 = false;
    for (uint8_t i = 0; i < floorCount; i++) {
      if (J[i] && k[i] && elozes(f, i, c)) { k4 = true; break; }
    }
    inF[c] = !k2 && !k3 && !k4;
    if (inF[c]) { Fcount++; Fonly = c; }
  }

  if (Fcount == 1) return Fonly;

  // legkisebb W; holtversenynél kisebb |c − f|, majd kisebb c
  uint8_t best = NINCS;
  int32_t bestW = 0;
  for (uint8_t c = 0; c < floorCount; c++) {
    if (!inF[c]) continue;
    const int32_t W = szamolW(f, d, h, u, c);
    if (best == NINCS || W < bestW ||
        (W == bestW && abs((int)c - (int)f) < abs((int)best - (int)f))) {
      best = c;
      bestW = W;
    }
  }
  return best;
}

//gombok
// E) Hívásgombok (K-02 – K-05)
void hivasgombokKezelese() {
  const unsigned long now = millis();
  for (uint8_t s = 0; s < floorCount; s++) {
    if (!callButtons[s].newPress(digitalRead(callPins[s]) == LOW, now)) continue;
    if (allo && s == f) continue;  // K-04
    if (h[s]) continue;            // K-05
    h[s] = 1;
    digitalWrite(bluePins[s], HIGH);
  }
}

// Első új fülkegomb-lenyomás szintje, vagy NINCS. Minden várakozásban fut, hogy a prellmentesítő állapota naprakész legyen; lenyomást csak a G) fogad el (K-14).
uint8_t fulkegombUjLenyomas() {
  const unsigned long now = millis();
  uint8_t Y = NINCS;
  for (uint8_t s = 0; s < floorCount; s++) {
    if (cabinButtons[s].newPress(digitalRead(cabinPins[s]) == LOW, now) && Y == NINCS) {
      Y = s;
    }
  }
  return Y;
}

// F) Várakozás
void varakozas(unsigned long delta) {
  const unsigned long t0 = millis();
  do {
    hivasgombokKezelese();
    fulkegombUjLenyomas();  // eldobva (K-14)
  } while (millis() - t0 < delta);
}

// G) Várakozás fülkegombra, időkorlát nélkül
uint8_t varakozasFulkegombra() {
  for (;;) {
    hivasgombokKezelese();
    const uint8_t Y = fulkegombUjLenyomas();
    if (Y != NINCS) return Y;
  }
}

//megállás

void megallas() {
  allo = true;
  const uint8_t Z = u[f];
  const bool B = h[f] != 0;
  char line1[17], line2[17], Ytext[4];

  if (B) {                          // K-03
    h[f] = 0;
    digitalWrite(bluePins[f], LOW);
  }
  if (Z > 0) {
    u[f] = 0;
    n -= Z;
    showPassengers(n);
  }

  if (!B) {                         // K-12
    stopLine(line1, f, "ki");
    snprintf(line2, sizeof(line2), "Kiszallas: %u", (unsigned)Z);
    lcdWrite(line1, line2);
    varakozas(MEGALLAS_MS);
    return;
  }

  uint8_t Y;
  for (;;) {                        // K-09, K-13
    if (Z > 0) {
      stopLine(line1, f, "ki+be");
      snprintf(line2, sizeof(line2), "Cel: ? Ki: %u", (unsigned)Z);
    } else {
      stopLine(line1, f, "be");
      strcpy(line2, "Cel: ?");
    }
    lcdWrite(line1, line2);
    Y = varakozasFulkegombra();
    if (Y != f) break;
    lcdWrite("HIBA!", "Azonos szint!");  // K-11
    varakozas(HIBA_MS);
  }

  u[Y]++;                           // K-10
  n++;
  showPassengers(n);
  floorText(Ytext, Y);
  if (Z > 0) {
    snprintf(line2, sizeof(line2), "Cel: %s Ki: %u", Ytext, (unsigned)Z);
  } else {
    snprintf(line2, sizeof(line2), "Cel: %s", Ytext);
  }
  lcdWrite(line1, line2);
  varakozas(MEGALLAS_MS);
}

//főprogram

void setup() {
  for (const uint8_t pin : segmentPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  for (uint8_t s = 0; s < floorCount; s++) {
    pinMode(cabinPins[s], INPUT_PULLUP);
    pinMode(callPins[s], INPUT_PULLUP);
    digitalWrite(redPins[s], LOW);
    digitalWrite(bluePins[s], LOW);
    pinMode(redPins[s], OUTPUT);
    pinMode(bluePins[s], OUTPUT);
  }

  // K-01
  f = 0;
  d = 0;
  allo = true;
  n = 0;
  for (uint8_t s = 0; s < floorCount; s++) { h[s] = 0; u[s] = 0; }
  showPosition(f);
  showPassengers(n);

  lcdReady = lcd.begin(16, 2) == 0;
}

static bool vanFeladat() {
  for (uint8_t s = 0; s < floorCount; s++) {
    if (h[s] || u[s]) return true;
  }
  return false;
}

// Egy lefutás: döntési ponttól a következő döntési pontig.
void loop() {
  if (!vanFeladat()) {                        // K-01, K-16
    lcdWrite("Kezdeshez", "hivja a liftet!");
    d = 0;
    do {
      hivasgombokKezelese();
      fulkegombUjLenyomas();
    } while (!vanFeladat());
  }

  const uint8_t c = kovetkezoMegallo(f, d, h, u);

  if (c == f) {
    megallas();
  } else {                                    // K-06 – K-08
    d = (c > f) ? 1 : -1;
    allo = false;
    char X[4], C[4], line1[17];
    floorText(X, f);
    floorText(C, c);
    snprintf(line1, sizeof(line1), "Halad: %s -> %s", X, C);
    lcdWrite(line1, "");
    varakozas(HALADAS_MS);
    f += d;
    showPosition(f);
  }
}
