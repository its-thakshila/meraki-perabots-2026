#include "perception.h"

#include <Preferences.h>

#include "hw.h"
#include "motion.h"

namespace perception {

// fixed thresholds (perception.py) - used until the colours are calibrated on the arena
constexpr float DARK_CLEAR = 4000;      // black ~1400, white ~8800 clear counts
constexpr float RATIO_DOMINANT = 0.55f;

// calibrated colour centres: (r/c, g/c, b/c, log10 c)
static bool have_cal = false;
static float centre[5][4];
static const Colour CAL_ORDER[5] = {RED, WHITE, BLACK, BLUE, GREEN};

const char* name(Colour c) {
  static const char* n[] = {"BLACK", "WHITE", "RED", "GREEN", "BLUE"};
  return n[c];
}

static void features(uint16_t r, uint16_t g, uint16_t b, uint16_t c, float f[4]) {
  float cc = max(1.0f, float(c));
  f[0] = r / cc;
  f[1] = g / cc;
  f[2] = b / cc;
  f[3] = log10f(cc);
}

void load_calibration() {
  Preferences p;
  p.begin("colour", true);
  have_cal = p.getBytes("centres", centre, sizeof centre) == sizeof centre;
  p.end();
}

// USB check (2026-12-11): the stored colour centres and how far apart they are (same distance as classify)
void print_calibration() {
  load_calibration();
  if (!have_cal) { Serial.println("COLOUR CAL: none stored"); return; }
  for (int k = 0; k < 5; k++)
    Serial.printf("COLOUR CAL %-5s r%.3f g%.3f b%.3f clear %.0f\n", name(CAL_ORDER[k]), centre[k][0], centre[k][1],
                  centre[k][2], powf(10, centre[k][3]));
  for (int a = 0; a < 5; a++)
    for (int b = a + 1; b < 5; b++) {
      float d = 0;
      for (int j = 0; j < 3; j++) d += (centre[a][j] - centre[b][j]) * (centre[a][j] - centre[b][j]);
      d += 0.25f * (centre[a][3] - centre[b][3]) * (centre[a][3] - centre[b][3]);
      Serial.printf("COLOUR GAP %s-%s %.4f\n", name(CAL_ORDER[a]), name(CAL_ORDER[b]), sqrtf(d));
    }
}

Colour classify(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
  if (have_cal) {                        // nearest calibrated colour; brightness weighted less
    float f[4];
    features(r, g, b, c, f);
    int best = 0;
    float bd = 1e9f;
    for (int k = 0; k < 5; k++) {
      float d = 0;
      for (int j = 0; j < 3; j++) d += (f[j] - centre[k][j]) * (f[j] - centre[k][j]);
      d += 0.25f * (f[3] - centre[k][3]) * (f[3] - centre[k][3]);
      if (d < bd) bd = d, best = k;
    }
    return CAL_ORDER[best];
  }
  if (c == 0) return BLACK;
  float rr = float(r) / c, gg = float(g) / c, bb = float(b) / c;
  float top = max(rr, max(gg, bb));
  if (c > 600 && top > RATIO_DOMINANT) return top == rr ? RED : (top == gg ? GREEN : BLUE);
  return c < DARK_CLEAR ? BLACK : WHITE;
}

bool read_colour(Colour& out, uint16_t* raw4) {
  uint16_t r, g, b, c;
  if (!hw::colour::read(r, g, b, c)) return false;
  if (raw4) raw4[0] = r, raw4[1] = g, raw4[2] = b, raw4[3] = c;
  out = classify(r, g, b, c);
  return true;
}

uint8_t line_bits() {
  uint8_t b = hw::expander::line_bits();
#ifndef VHW_SIM
  // 2026-12-11 real array (one shared threshold screw): D6 (bit 5, rightmost) reads black on plain white and D3
  // (bit 2) reads white on black. D6 is ignored; D3 counts as black when both its neighbours D2 and D4 see black
  // (a real line can't light D2 and D4 and miss D3 between them). Raw readings: systest live view.
  b &= uint8_t(~(1u << 5));
  if ((b & (1u << 1)) && (b & (1u << 3))) b |= uint8_t(1u << 2);
  // D3 is blind on the line: when the line slides from D2 or D4 into D3, every sensor reads white. If the last line
  // seen was on D2 and/or D4 only (and under 0.4 s ago), the line is under D3 - report D3 instead of "no line".
  // (Real run 2026-12-11: 4 stop-and-search recoveries in 30 cm of straight line, each finding the line at 0 deg.)
  static uint8_t last = 0;
  static uint32_t last_ms = 0;
  if (b) {
    last = b;
    last_ms = millis();
  } else if ((last & 0x0A) && !(last & uint8_t(~0x0E)) && millis() - last_ms < 400) {
    b = uint8_t(1u << 2);
  }
#endif
  return b;
}

int count_bits(uint8_t b) {
  int n = 0;
  for (int k = 0; k < motion::LINE_N; k++) n += (b >> k) & 1;
  return n;
}

bool line_offset(uint8_t bits, float& off) {
  float sum = 0;
  int n = 0;
  for (int k = 0; k < motion::LINE_N; k++)
    if ((bits >> k) & 1) sum += motion::LINE_POS[k], n++;
  if (!n) return false;
  off = sum / n;
  return true;
}

// ------------------------------------------------------------------------- calibration
// LEDs show the colour asked for (red / all on = white / blinking off = black / blue / green).
// CALIBRATE samples it (0.5 s average), START skips it (keeps the stored value).
static void show(Colour c, bool blink_phase) {
  hw::ui::led('r', c == RED || c == WHITE);
  hw::ui::led('b', c == BLUE || c == WHITE);
  hw::ui::led('g', c == GREEN || c == WHITE);
  if (c == BLACK) hw::ui::led('r', blink_phase);
}

static void wait_release() {
  while (hw::ui::calibrate_pressed() || hw::ui::start_pressed()) delay(10);
  delay(30);
}

void run_calibration() {
  Serial.println("CAL: colour calibration - CALIBRATE samples, START skips");
  load_calibration();
  float c_new[5][4];
  memcpy(c_new, centre, sizeof centre);
  bool any = false;
  wait_release();
  for (int k = 0; k < 5; k++) {
    Colour want = CAL_ORDER[k];
    Serial.printf("CAL: put the robot on %s\n", name(want));
    for (;;) {
      show(want, (millis() / 400) % 2);
      if (hw::ui::start_pressed()) { Serial.printf("CAL: %s skipped\n", name(want)); wait_release(); break; }
      if (!hw::ui::calibrate_pressed()) { delay(10); continue; }
      wait_release();
      double acc[4] = {0, 0, 0, 0};
      int n = 0;
      uint32_t end = millis() + 500;
      while (millis() < end) {
        uint16_t r, g, b, c;
        if (hw::colour::read(r, g, b, c)) {
          float f[4];
          features(r, g, b, c, f);
          for (int j = 0; j < 4; j++) acc[j] += f[j];
          n++;
        }
        delay(5);
      }
      if (!n) { Serial.println("CAL: no colour readings - check the sensor"); continue; }
      float f[4];
      for (int j = 0; j < 4; j++) f[j] = float(acc[j] / n);
      // sanity: a colour tile must be dominated by its own channel
      // (was: own channel >= 45 % of clear - real blue paper under the TCS's warm LED read less, 2026-12-10: now the
      // own channel only has to be the strongest of r, g, b)
      // White balance (2026-12-10): the TCS's warm LED tints everything yellow, so compare each channel RELATIVE to the
      // white sample (index 1 in CAL_ORDER, measured before blue / green; this run's or the stored one).
      float w[3] = {1, 1, 1};
      if (c_new[1][3] > 0) for (int j = 0; j < 3; j++) w[j] = max(0.02f, c_new[1][j]);
      float n0 = f[0] / w[0], n1 = f[1] / w[1], n2 = f[2] / w[2];
      bool bad = (want == RED && !(n0 > n1 && n0 > n2)) || (want == GREEN && !(n1 > n0 && n1 > n2)) ||
                 (want == BLUE && !(n2 > n0 && n2 > n1));
      if (bad) {
        Serial.printf("CAL: that does not look %s (r%.2f g%.2f b%.2f) - try again\n", name(want), f[0], f[1], f[2]);
        for (int i = 0; i < 3; i++) { hw::ui::led('r', true); delay(120); hw::ui::led('r', false); delay(120); }   // rejected
        continue;
      }
      memcpy(c_new[k], f, sizeof f);
      any = true;
      Serial.printf("CAL: %s = r%.2f g%.2f b%.2f clear %.0f\n", name(want), f[0], f[1], f[2], powf(10, f[3]));
      break;
    }
  }
  if (any) {
    if (!have_cal)                                       // fill skipped colours from the defaults
      for (int k = 0; k < 5; k++)
        if (c_new[k][3] == 0) {
          static const float def[5][4] = {{0.68f, 0.16f, 0.16f, 3.6f}, {0.33f, 0.33f, 0.33f, 3.95f},
                                          {0.33f, 0.33f, 0.33f, 3.15f}, {0.07f, 0.07f, 0.86f, 3.05f},
                                          {0.06f, 0.88f, 0.06f, 3.12f}};
          memcpy(c_new[k], def[k], sizeof def[k]);
        }
    Preferences p;
    p.begin("colour", false);
    p.putBytes("centres", c_new, sizeof c_new);
    p.end();
    load_calibration();
  }
  hw::ui::led('r', false); hw::ui::led('g', false); hw::ui::led('b', false);
  Serial.println(any ? "CAL: saved" : "CAL: nothing changed");
}

}  // namespace perception
