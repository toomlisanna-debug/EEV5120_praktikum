/*
 * ROOTORI TASAKAALUSTUSSTEND – Arduino Uno
 * TalTech EEV5120 Mehhatroonikasüsteemid – projekt
 *
 * Ühendused:
 *  BS01 ADXL335 X (horisontaalne, risti võlliga), laagripukk A → A0
 *  BS02 ADXL335 X, laagripukk B                               → A1
 *  ADXL335 VCC → 3.3V, COM → GND
 *  Uno 3.3V → AREF
 *  Laserandur DOUT → D2
 *  (valikuline) mootori PWM → D3. D9/D10 EI SAA kasutada (Timer1 = ADC takt).
 *
 * Serial Monitor 115200, rida lõpeb LF. Kirjuta "abi".
 */
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// =========================== SEADISTUS ===========================
const uint8_t  PIN_LASER       = 2;
const bool     LASER_RISING    = true;
#define        MOTOR_PWM_PIN   -1        // 3 = mootori PWM D3; -1 = käsitsi
const uint8_t  ADC_CH_S1       = 0;
const uint8_t  ADC_CH_S2       = 1;
const float    ADC_VREF        = 3.30f;
const float    SENS_V_PER_G    = 0.330f;
const int      ANGLE_SIGN      = +1;     // kui parandus kasvatab vibratsiooni, pane -1
const uint16_t FS              = 2000;
const uint32_t PERIOD_MIN_US   = 5000;
const uint32_t PERIOD_MAX_US   = 240000;

const float MG_PER_COUNT = ADC_VREF / 1024.0f / SENS_V_PER_G * 1000.0f;

// =========================== KOMPLEKSARVUD ===========================
struct Cx { float re, im; };
static inline Cx cx(float r, float i) { Cx c; c.re = r; c.im = i; return c; }
static inline Cx operator+(Cx a, Cx b) { return cx(a.re + b.re, a.im + b.im); }
static inline Cx operator-(Cx a, Cx b) { return cx(a.re - b.re, a.im - b.im); }
static inline Cx operator-(Cx a) { return cx(-a.re, -a.im); }
static inline Cx operator*(Cx a, Cx b) { return cx(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static inline Cx operator*(Cx a, float k) { return cx(a.re * k, a.im * k); }
static inline Cx operator/(Cx a, Cx b) {
  float d = b.re * b.re + b.im * b.im;
  return cx((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d);
}
static inline float cabs(Cx a) { return sqrtf(a.re * a.re + a.im * a.im); }
static inline float norm360(float d) { while (d < 0) d += 360; while (d >= 360) d -= 360; return d; }
static inline float cdeg(Cx a) { return norm360(ANGLE_SIGN * atan2f(a.im, a.re) * 57.29578f); }
static inline Cx polarDeg(float mag, float deg) {
  float r = ANGLE_SIGN * deg * 0.01745329f;
  return cx(mag * cosf(r), mag * sinf(r));
}

// =========================== MÕÕTMINE (katkestused) ===========================
struct RevRaw { uint32_t periodUs, prevPeriodUs; uint16_t n; int32_t c[2], s[2]; };

static int16_t SIN_T[128], COS_T[128];
static RevRaw revBuf[4];
static volatile uint8_t revHead = 0, revTail = 0;
static volatile uint16_t revDrops = 0;

static volatile bool     trigPending = false;
static volatile uint32_t lastTrigUs = 0, trigPeriodUs = 0;
static volatile uint16_t trigCount = 0;

static volatile uint32_t blkSq[2];
static volatile int32_t  blkDc[2];
static volatile uint16_t blkN = 0;
static volatile uint8_t  blkSeq = 0;

static volatile uint8_t curCh = 0;

void laserIsr() {
  uint32_t t = micros();
  uint32_t dt = t - lastTrigUs;
  if (dt < 1000UL) return;
  if (trigPeriodUs && dt < (trigPeriodUs >> 1)) return;
  trigPeriodUs = (dt <= PERIOD_MAX_US) ? dt : 0;
  lastTrigUs = t;
  trigPending = true;
  trigCount++;
}

void processSample(uint8_t ch, uint16_t v) {
  static int32_t dcq[2] = {512L << 8, 512L << 8};
  static uint16_t phase = 0, inc = 0, nCount = 0;
  static bool accOn = false;
  static uint32_t curPeriod = 0;
  static int32_t accC[2], accS[2];
  static uint32_t bSq[2]; static uint16_t bN = 0;

  dcq[ch] += (int32_t)v - (dcq[ch] >> 8);
  int16_t x = (int16_t)v - (int16_t)(dcq[ch] >> 8);

  if (ch == 0) {
    if (trigPending) {
      trigPending = false;
      uint32_t per = trigPeriodUs;
      if (accOn && per >= PERIOD_MIN_US && per <= PERIOD_MAX_US && nCount > 4) {
        uint8_t nh = (revHead + 1) & 3;
        if (nh == revTail) revDrops++;
        else {
          RevRaw &r = revBuf[revHead];
          r.periodUs = per; r.prevPeriodUs = curPeriod; r.n = nCount;
          r.c[0] = accC[0]; r.c[1] = accC[1]; r.s[0] = accS[0]; r.s[1] = accS[1];
          revHead = nh;
        }
      }
      bool ok = per >= PERIOD_MIN_US && per <= PERIOD_MAX_US;
      curPeriod = ok ? per : 0;
      accOn = ok;
      accC[0] = accC[1] = accS[0] = accS[1] = 0;
      nCount = 0;
      if (ok) {
        inc = (uint16_t)(32768000UL / per);
        uint32_t el = micros() - lastTrigUs;
        if (el > 500) el = 500;
        phase = (uint16_t)((el * inc) / 500UL);
      }
    }
    if (accOn) {
      nCount++;
      if ((uint32_t)nCount * 500UL > PERIOD_MAX_US + 20000UL) accOn = false;
    }
  }

  if (accOn) {
    uint8_t i = phase >> 9;
    accC[ch] += (int32_t)x * COS_T[i];
    accS[ch] += (int32_t)x * SIN_T[i];
  }
  if (ch == 1) phase += inc;

  bSq[ch] += (uint32_t)((int32_t)x * x);
  if (ch == 1 && ++bN >= 400) {
    blkSq[0] = bSq[0]; blkSq[1] = bSq[1];
    blkDc[0] = dcq[0] >> 8; blkDc[1] = dcq[1] >> 8;
    blkN = bN; blkSeq++;
    bSq[0] = bSq[1] = 0; bN = 0;
  }
}

ISR(ADC_vect) {
  uint16_t v = ADC;
  uint8_t ch = curCh;
  curCh ^= 1;
  ADMUX = (ADMUX & 0xF0) | (curCh ? ADC_CH_S2 : ADC_CH_S1);
  processSample(ch, v);
}
EMPTY_INTERRUPT(TIMER1_COMPB_vect);

void startSampling() {
  cli();
  ADMUX  = ADC_CH_S1 & 0x0F;                       // väline AREF
  ADCSRB = (1 << ADTS2) | (1 << ADTS0);            // trigger: Timer1 COMPB
  ADCSRA = (1 << ADEN) | (1 << ADATE) | (1 << ADIE) | (1 << ADPS2) | (1 << ADPS1);
  DIDR0  = (1 << ADC_CH_S1) | (1 << ADC_CH_S2);
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);             // CTC, /8
  OCR1A  = (F_CPU / 8 / (2UL * FS)) - 1;
  OCR1B  = OCR1A;
  TCNT1  = 0;
  TIMSK1 = (1 << OCIE1B);
  sei();
}

// =========================== SEADED ===========================
struct Settings {
  float targetRpm = 3000;
  float measSec   = 10;
  uint8_t planes  = 2;
  float rA = 10, rB = 10;
  float trialA = 0.2f, angA = 0;
  float trialB = 0.2f, angB = 0;
  float isoG = 2.5f;
  float rotorKg = 0.5f;
  float serviceRpm = 100000;
  float ePer = 0;
  float fracA = 0.5f;
} S;

struct Meas { bool have; Cx v[2]; float rpm; uint16_t revs; };
static Meas mO, mT1, mT2, mK;
static Cx A11, A12, A21, A22;
static bool haveCoef = false;
static Cx Winst[2];
static bool csvOn = false, liveOn = false, rawOn = false;

#if MOTOR_PWM_PIN >= 0
static float motorDuty = 0; static bool motorAuto = false;
void motorSet(float d) { if (d < 0) d = 0; if (d > 100) d = 100; motorDuty = d; analogWrite(MOTOR_PWM_PIN, (int)(d * 2.55f + 0.5f)); }
void motorRegulate(float rpm) {
  if (!motorAuto || rpm <= 0) return;
  motorSet(motorDuty + 30.0f * (S.targetRpm - rpm) / S.targetRpm);
}
#else
static inline void motorRegulate(float) {}
#endif

// =========================== ABIFUNKTSIOONID ===========================
struct Rev { float rpm; Cx v[2]; bool steady; };

bool nextRev(Rev &r) {
  RevRaw raw;
  noInterrupts();
  if (revHead == revTail) { interrupts(); return false; }
  raw = revBuf[revTail];
  revTail = (revTail + 1) & 3;
  interrupts();
  float k = 2.0f / raw.n / 4096.0f * MG_PER_COUNT;
  for (uint8_t i = 0; i < 2; i++) r.v[i] = cx(raw.c[i] * k, -raw.s[i] * k);
  r.rpm = 60.0e6f / raw.periodUs;
  r.steady = raw.prevPeriodUs && fabsf((float)raw.periodUs - raw.prevPeriodUs) < 0.03f * raw.prevPeriodUs;
  motorRegulate(r.rpm);
  return true;
}
void flushRevs() { Rev r; while (nextRev(r)) {} revDrops = 0; }

bool abortKey() {
  while (Serial.available()) { char c = Serial.read(); if (c == 'q' || c == 'Q') return true; }
  return false;
}
void pv(Cx v) { Serial.print(cabs(v), 1); Serial.print(F(" mg ∠ ")); Serial.print(cdeg(v), 1); Serial.print(F("°")); }
void pm(Cx w, float r) {
  Serial.print(cabs(w), 3); Serial.print(F(" g nurgal ")); Serial.print(cdeg(w), 1);
  Serial.print(F("° (r=")); Serial.print(r, 1); Serial.print(F(" mm)  | või eemalda samapalju nurgal "));
  Serial.print(norm360(cdeg(w) + 180), 1); Serial.println(F("°"));
}

float uPerTotal() {
  if (S.ePer > 0) return S.ePer * S.rotorKg;
  return 9549.0f * S.isoG * S.rotorKg / S.serviceRpm;
}
float uPerPlane(uint8_t p) {
  if (S.planes == 1) return uPerTotal();
  return uPerTotal() * (p == 0 ? S.fracA : 1.0f - S.fracA);
}

// =========================== MÕÕTMINE ===========================
bool measure(Meas &m, const char *name) {
  m.have = false;
  Serial.print(F("\n== Mõõtmine ")); Serial.print(name);
  Serial.print(F(": ootan stabiilseid pöördeid ")); Serial.print(S.targetRpm, 0);
  Serial.println(F(" p/min ±1 %  (q = katkesta)"));
  flushRevs();

  float rpmF = 0; uint32_t stableSince = 0, lastMsg = millis(), lastRev = millis();
  for (;;) {
    if (abortKey()) { Serial.println(F("Katkestatud.")); return false; }
    Rev r;
    while (nextRev(r)) { rpmF = (rpmF == 0) ? r.rpm : 0.8f * rpmF + 0.2f * r.rpm; lastRev = millis(); }
    uint32_t now = millis();
    if (now - lastRev > 1000) rpmF = 0;
    bool ok = rpmF > 0 && fabsf(rpmF - S.targetRpm) <= 0.01f * S.targetRpm;
    if (ok) { if (!stableSince) stableSince = now; if (now - stableSince >= 2000) break; }
    else stableSince = 0;
    if (now - lastMsg >= 1000) {
      lastMsg = now;
      if (rpmF == 0) Serial.println(F("  pöörlemist ei tuvastata (laser?)"));
      else { Serial.print(F("  pöörded ")); Serial.print(rpmF, 0);
             Serial.println(ok ? F(" OK, stabiliseerub...") : F(" → reguleeri mootori kiirust")); }
    }
    delay(1);
  }

  Serial.print(F("  Salvestan ")); Serial.print(S.measSec, 0); Serial.println(F(" s..."));
  if (csvOn) Serial.println(F("CSV,mootmine,rpm,a1_mg,f1_deg,a2_mg,f2_deg"));
  Cx sum[2] = {cx(0, 0), cx(0, 0)}; float sq[2] = {0, 0}; float rpmSum = 0;
  uint16_t used = 0, skipped = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)(S.measSec * 1000)) {
    if (abortKey()) { Serial.println(F("Katkestatud.")); return false; }
    Rev r;
    while (nextRev(r)) {
      if (!r.steady || fabsf(r.rpm - S.targetRpm) > 0.01f * S.targetRpm) { skipped++; continue; }
      for (uint8_t i = 0; i < 2; i++) { sum[i] = sum[i] + r.v[i]; sq[i] += cabs(r.v[i]) * cabs(r.v[i]); }
      rpmSum += r.rpm; used++;
      if (csvOn) {
        Serial.print(F("CSV,")); Serial.print(name); Serial.print(','); Serial.print(r.rpm, 1);
        for (uint8_t i = 0; i < 2; i++) { Serial.print(','); Serial.print(cabs(r.v[i]), 2); Serial.print(','); Serial.print(cdeg(r.v[i]), 1); }
        Serial.println();
      }
    }
    delay(1);
  }
  if (used < 20) { Serial.println(F("VIGA: liiga vähe stabiilseid pöördeid. Korda.")); return false; }

  for (uint8_t i = 0; i < 2; i++) m.v[i] = sum[i] * (1.0f / used);
  m.rpm = rpmSum / used; m.revs = used; m.have = true;
  Serial.print(F("  Tulemus ")); Serial.print(name); Serial.print(F(": pöörded ")); Serial.print(m.rpm, 1);
  Serial.print(F(", pöördeid ")); Serial.print(used); Serial.print(F(" (välja jäetud ")); Serial.print(skipped);
  Serial.println(F(")"));
  for (uint8_t i = 0; i < 2; i++) {
    float mean = cabs(m.v[i]);
    float scat = sqrtf(fmaxf(sq[i] / used - mean * mean, 0));
    Serial.print(F("  Andur ")); Serial.print(i + 1); Serial.print(F(": ")); pv(m.v[i]);
    Serial.print(F("   hajuvus/pööre ")); Serial.print(mean > 0 ? 100 * scat / mean : 0, 0); Serial.println(F(" %"));
  }
  if (revDrops) { Serial.print(F("  Hoiatus: kaotatud pöördeid ")); Serial.println(revDrops); }
  return true;
}

// =========================== ARVUTUS ===========================
bool solve(const Cx V[2], Cx W[2]) {
  if (S.planes == 1) {
    float d = cabs(A11) * cabs(A11) + cabs(A21) * cabs(A21);
    if (d <= 0) return false;
    Cx a11c = cx(A11.re, -A11.im), a21c = cx(A21.re, -A21.im);
    W[0] = -(a11c * V[0] + a21c * V[1]) * (1.0f / d);
    W[1] = cx(0, 0);
    return true;
  }
  Cx det = A11 * A22 - A12 * A21;
  if (cabs(det) < 1e-4f * cabs(A11) * cabs(A22)) return false;
  W[0] = (A12 * V[1] - A22 * V[0]) / det;
  W[1] = (A21 * V[0] - A11 * V[1]) / det;
  return true;
}

void compute() {
  if (!mO.have || !mT1.have || (S.planes == 2 && !mT2.have)) {
    Serial.println(F("Puudu mõõtmised: vaja mo, m1")); if (S.planes == 2) Serial.println(F("ja m2"));
    return;
  }
  if (fabsf(mT1.rpm - mO.rpm) > 0.02f * mO.rpm || (S.planes == 2 && fabsf(mT2.rpm - mO.rpm) > 0.02f * mO.rpm)) {
    Serial.println(F("VIGA: mõõtmiste pöörded erinevad üle 2 %. Korda mõõtmisi.")); return;
  }
  float e1 = fmaxf(cabs(mT1.v[0] - mO.v[0]) / cabs(mO.v[0]), cabs(mT1.v[1] - mO.v[1]) / cabs(mO.v[1]));
  Serial.print(F("Proovimass A muutis vibratsiooni ")); Serial.print(e1 * 100, 0); Serial.println(F(" %"));
  if (e1 < 0.3f) { Serial.println(F("VIGA: alla 30 %. Suurenda proovimassi A ja korda m1.")); return; }
  if (S.planes == 2) {
    float e2 = fmaxf(cabs(mT2.v[0] - mO.v[0]) / cabs(mO.v[0]), cabs(mT2.v[1] - mO.v[1]) / cabs(mO.v[1]));
    Serial.print(F("Proovimass B muutis vibratsiooni ")); Serial.print(e2 * 100, 0); Serial.println(F(" %"));
    if (e2 < 0.3f) { Serial.println(F("VIGA: alla 30 %. Suurenda proovimassi B ja korda m2.")); return; }
  }
  Cx TA = polarDeg(S.trialA, S.angA), TB = polarDeg(S.trialB, S.angB);
  A11 = (mT1.v[0] - mO.v[0]) / TA;  A21 = (mT1.v[1] - mO.v[1]) / TA;
  if (S.planes == 2) { A12 = (mT2.v[0] - mO.v[0]) / TB;  A22 = (mT2.v[1] - mO.v[1]) / TB; }
  haveCoef = true;

  Cx W[2];
  if (!solve(mO.v, W)) { Serial.println(F("VIGA: tasandid pole eristatavad (determinant ~0).")); haveCoef = false; return; }
  Winst[0] = W[0]; Winst[1] = W[1];

  Serial.println(F("\n===== PARANDUSMASSID (eemalda enne proovimassid!) ====="));
  Serial.print(F("Tasand A: lisa ")); pm(W[0], S.rA);
  if (S.planes == 2) { Serial.print(F("Tasand B: lisa ")); pm(W[1], S.rB); }
  Serial.println(F("Algne disbalanss vs lubatud (g·mm):"));
  for (uint8_t p = 0; p < S.planes; p++) {
    Serial.print(p == 0 ? F("  A: ") : F("  B: ")); Serial.print(cabs(W[p]) * (p ? S.rB : S.rA), 3);
    Serial.print(F(" / ")); Serial.println(uPerPlane(p), 3);
  }
  Serial.println(F("Paigalda massid ja tee kontrollmõõtmine: mk"));
}

void control() {
  if (!measure(mK, "K")) return;
  if (!haveCoef) { Serial.println(F("Mõjutegurid puuduvad – tee enne 'arvuta'.")); return; }
  Cx dW[2];
  if (!solve(mK.v, dW)) return;
  bool allOk = true;
  Serial.println(F("\n===== KONTROLL: jääkdisbalanss (g·mm) / lubatud ====="));
  for (uint8_t p = 0; p < S.planes; p++) {
    float u = cabs(dW[p]) * (p ? S.rB : S.rA), up = uPerPlane(p);
    Serial.print(p == 0 ? F("  A: ") : F("  B: ")); Serial.print(u, 3); Serial.print(F(" / ")); Serial.print(up, 3);
    Serial.println(u <= up ? F("  OK") : F("  ÜLE PIIRI"));
    if (u > up) allOk = false;
  }
  if (allOk) { Serial.println(F(">>> LÕPP: rootor on tasakaalus. <<<")); return; }
  Serial.println(F("Lisaparandus:"));
  for (uint8_t p = 0; p < S.planes; p++) {
    float r = p ? S.rB : S.rA;
    Serial.print(p == 0 ? F("  A lisatav: ") : F("  B lisatav: ")); pm(dW[p], r);
    Serial.print(F("    või asendav kokku: ")); pm(Winst[p] + dW[p], r);
    Winst[p] = Winst[p] + dW[p];
  }
  Serial.println(F("Paigalda (lisatav VÕI asendav) ja korda mk."));
}

// =========================== LIVE / TOORES ===========================
void liveTick() {
  static Cx s[2]; static float rs = 0; static uint16_t n = 0; static uint32_t t = 0;
  Rev r;
  while (nextRev(r)) { s[0] = s[0] + r.v[0]; s[1] = s[1] + r.v[1]; rs += r.rpm; n++; }
  if (millis() - t < 500) return;
  t = millis();
  if (!n) { Serial.println(F("live: pöörlemist pole")); return; }
  Serial.print(F("live ")); Serial.print(rs / n, 0); Serial.print(F(" p/min | A1 "));
  pv(s[0] * (1.0f / n)); Serial.print(F(" | A2 ")); pv(s[1] * (1.0f / n)); Serial.println();
  s[0] = s[1] = cx(0, 0); rs = 0; n = 0;
}

void rawTick() {
  static uint8_t seen = 0;
  if (blkSeq == seen) return;
  noInterrupts();
  uint32_t q0 = blkSq[0], q1 = blkSq[1]; int32_t d0 = blkDc[0], d1 = blkDc[1]; uint16_t n = blkN; seen = blkSeq;
  uint16_t tc = trigCount;
  interrupts();
  Serial.print(F("toores A1: DC ")); Serial.print(d0 * ADC_VREF / 1024, 3); Serial.print(F(" V, RMS "));
  Serial.print(sqrtf((float)q0 / n) * MG_PER_COUNT, 0); Serial.print(F(" mg | A2: DC "));
  Serial.print(d1 * ADC_VREF / 1024, 3); Serial.print(F(" V, RMS "));
  Serial.print(sqrtf((float)q1 / n) * MG_PER_COUNT, 0); Serial.print(F(" mg | laser "));
  Serial.print(digitalRead(PIN_LASER)); Serial.print(F(" impulsse ")); Serial.println(tc);
}

// =========================== KÄSUD ===========================
void help() {
  Serial.println(F(
    "\nKÄSUD:\n"
    " seaded              näita seadeid\n"
    " siht 3000           sihtpöörded p/min\n"
    " aeg 10              mõõtmise kestus s\n"
    " tasandid 2          1 või 2 tasandit\n"
    " raadius 10 10       parandusraadius A B, mm\n"
    " proov A 0.2 0       proovimass: tasand, grammid, nurk°\n"
    " iso 2.5 0.5 100000  ISO 1940: G, rootori mass kg, tööpöörded\n"
    " lubatud 0.4         lubatud jääk g·mm/kg otse (0 = kasuta ISO)\n"
    " jaotus 0.5          lubatud jäägi osa tasandil A\n"
    " toores              andurite test sisse/välja\n"
    " live                vibratsioon reaalajas sisse/välja\n"
    " csv                 iga pöörde CSV-rida sisse/välja\n"
    " mo                  mõõtmine O (ilma proovimassita)\n"
    " m1                  mõõtmine T1 (proovimass tasandil A)\n"
    " m2                  mõõtmine T2 (proovimass B, A eemaldatud)\n"
    " arvuta              parandusmassid\n"
    " mk                  kontrollmõõtmine\n"
    " uus                 kustuta mõõtmised\n"
#if MOTOR_PWM_PIN >= 0
    " mootor 40           mootori PWM %\n"
    " auto                automaatne kiiruse hoidmine\n"
#endif
    " q                   katkesta mõõtmine"));
}

void showSettings() {
  Serial.print(F("siht ")); Serial.print(S.targetRpm, 0); Serial.print(F(" p/min, aeg ")); Serial.print(S.measSec, 0);
  Serial.print(F(" s, tasandeid ")); Serial.println(S.planes);
  Serial.print(F("raadius A ")); Serial.print(S.rA, 1); Serial.print(F(" mm, B ")); Serial.print(S.rB, 1); Serial.println(F(" mm"));
  Serial.print(F("proov A ")); Serial.print(S.trialA, 3); Serial.print(F(" g @ ")); Serial.print(S.angA, 1);
  Serial.print(F("°, proov B ")); Serial.print(S.trialB, 3); Serial.print(F(" g @ ")); Serial.print(S.angB, 1); Serial.println(F("°"));
  Serial.print(F("ISO G")); Serial.print(S.isoG, 1); Serial.print(F(", mass ")); Serial.print(S.rotorKg, 3);
  Serial.print(F(" kg, tööpöörded ")); Serial.print(S.serviceRpm, 0); Serial.print(F(", lubatud g·mm/kg "));
  Serial.println(S.ePer, 2);
  Serial.print(F("Lubatud jääk kokku ")); Serial.print(uPerTotal(), 3); Serial.print(F(" g·mm (A ")); Serial.print(uPerPlane(0), 3);
  Serial.print(F(", B ")); Serial.print(uPerPlane(1), 3); Serial.println(F(")"));
  Serial.print(F("Mõõtmised: O ")); Serial.print(mO.have); Serial.print(F(" T1 ")); Serial.print(mT1.have);
  Serial.print(F(" T2 ")); Serial.print(mT2.have); Serial.print(F(" mõjutegurid ")); Serial.println(haveCoef);
}

void handle(char *line) {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  char *a1 = strtok(NULL, " \t"), *a2 = strtok(NULL, " \t"), *a3 = strtok(NULL, " \t");
  float f1 = a1 ? atof(a1) : 0, f2 = a2 ? atof(a2) : 0, f3 = a3 ? atof(a3) : 0;

  if      (!strcmp(cmd, "abi") || !strcmp(cmd, "?")) help();
  else if (!strcmp(cmd, "seaded")) showSettings();
  else if (!strcmp(cmd, "siht") && f1 > 0) S.targetRpm = f1;
  else if (!strcmp(cmd, "aeg") && f1 > 0) S.measSec = f1;
  else if (!strcmp(cmd, "tasandid") && (f1 == 1 || f1 == 2)) { S.planes = (uint8_t)f1; haveCoef = false; }
  else if (!strcmp(cmd, "raadius") && f1 > 0) { S.rA = f1; S.rB = f2 > 0 ? f2 : f1; }
  else if (!strcmp(cmd, "proov") && a1 && f2 > 0) {
    if (a1[0] == 'A' || a1[0] == 'a') { S.trialA = f2; S.angA = f3; } else { S.trialB = f2; S.angB = f3; }
  }
  else if (!strcmp(cmd, "iso") && f1 > 0 && f2 > 0 && f3 > 0) { S.isoG = f1; S.rotorKg = f2; S.serviceRpm = f3; }
  else if (!strcmp(cmd, "lubatud")) S.ePer = f1;
  else if (!strcmp(cmd, "jaotus") && f1 > 0 && f1 < 1) S.fracA = f1;
  else if (!strcmp(cmd, "toores")) { rawOn = !rawOn; liveOn = false; }
  else if (!strcmp(cmd, "live")) { liveOn = !liveOn; rawOn = false; flushRevs(); }
  else if (!strcmp(cmd, "csv")) { csvOn = !csvOn; Serial.println(csvOn ? F("CSV sees") : F("CSV väljas")); }
  else if (!strcmp(cmd, "mo")) { liveOn = rawOn = false; if (measure(mO, "O")) Serial.println(F("Järgmiseks: pane proovimass tasandile A → m1")); }
  else if (!strcmp(cmd, "m1")) { liveOn = rawOn = false; if (measure(mT1, "T1") && S.planes == 2) Serial.println(F("Järgmiseks: eemalda proov A, pane proov B → m2")); }
  else if (!strcmp(cmd, "m2")) { liveOn = rawOn = false; if (measure(mT2, "T2")) Serial.println(F("Järgmiseks: arvuta")); }
  else if (!strcmp(cmd, "arvuta")) compute();
  else if (!strcmp(cmd, "mk")) { liveOn = rawOn = false; control(); }
  else if (!strcmp(cmd, "uus")) { mO.have = mT1.have = mT2.have = mK.have = false; haveCoef = false; Serial.println(F("Mõõtmised kustutatud.")); }
#if MOTOR_PWM_PIN >= 0
  else if (!strcmp(cmd, "mootor")) { motorAuto = false; motorSet(f1); }
  else if (!strcmp(cmd, "auto")) { motorAuto = !motorAuto; Serial.println(motorAuto ? F("auto sees") : F("auto väljas")); }
#endif
  else { Serial.println(F("Tundmatu käsk. Kirjuta: abi")); return; }
  Serial.println(F("ok"));
}

// =========================== SETUP / LOOP ===========================
void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 128; i++) {
    float a = 2 * PI * i / 128.0f;
    SIN_T[i] = (int16_t)lroundf(4096 * sinf(a));
    COS_T[i] = (int16_t)lroundf(4096 * cosf(a));
  }
  pinMode(PIN_LASER, INPUT);
#if MOTOR_PWM_PIN >= 0
  pinMode(MOTOR_PWM_PIN, OUTPUT); motorSet(0);
#endif
  attachInterrupt(digitalPinToInterrupt(PIN_LASER), laserIsr, LASER_RISING ? RISING : FALLING);
  startSampling();
  Serial.println(F("\nRootori tasakaalustusstend (Arduino Uno) valmis. Kirjuta: abi"));
}

void loop() {
  static char buf[48]; static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[len] = 0; len = 0; handle(buf); }
    else if (len < sizeof(buf) - 1) buf[len++] = c;
  }
  if (liveOn) liveTick();
  else if (rawOn) rawTick();
  else { Rev r; while (nextRev(r)) {} }
}