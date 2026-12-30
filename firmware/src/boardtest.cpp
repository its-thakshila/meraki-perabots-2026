// Main-board test firmware: ESP32 plugged into the finished board, USB only, no sensors / motors / battery.
//   pio run -e boardtest -t upload    then    pio device monitor
// 1. I2C scan (the PCF8574 must answer at 0x20).
// 2. Inputs: touch a jumper from a GND pin to an input pin (or 5V -> an ECHO pin) and the change is printed.
// 3. Outputs: one at a time goes HIGH for 2 s; put the multimeter (DC volts, black on GND) on the named pin: ~3.3 V.
// Pin names are the printed perfboard labels. Only built in the boardtest env (build_src_filter).
#ifdef BOARDTEST
#include <Arduino.h>
#include <Wire.h>

struct In { int gpio; const char* name; const char* pin; const char* how; bool pullup; };
static const In INS[] = {     // main board v3 (PCB): connector + pin name on the silkscreen
    {27, "ENC L", "ENC L OUT", "jumper to GND", true},     {26, "ENC R", "ENC R OUT", "jumper to GND", true},
    {15, "BACKSTOP IR", "BUTTONS START", "jumper to GND", true}, {12, "START", "BACK SIG", "jumper to GND", true},
    {2, "CAL", "BUTTONS CAL", "jumper to 3V3 (CAL is active HIGH)", false},
    {35, "ECHO front", "SF ECHO", "jumper from SF 5V", false}, {34, "ECHO rear", "SR ECHO", "jumper from SR 5V", false},
    {39, "ECHO left", "SL ECHO", "jumper from SL 5V", false},  {36, "ECHO right", "SRt ECHO", "jumper from SRt 5V", false},
};
struct Out { int gpio; const char* name; const char* pin; };
static const Out OUTS[] = {
    {33, "TRIG front+rear", "SF/SR TRIG"}, {32, "TRIG left+right", "SL/SRt TRIG"}, {17, "SERVO signal", "SERVO SIG"},
    {4, "BLUE LED", "BUTTONS BLUE"}, {16, "GREEN LED", "BUTTONS GREEN"},
    {5, "TB6612 PWMA", "TB6612 PWMA"}, {18, "TB6612 AIN2", "TB6612 AIN2"}, {19, "TB6612 AIN1", "TB6612 AIN1"},
    {21, "TB6612 BIN1", "TB6612 BIN1"}, {22, "TB6612 BIN2", "TB6612 BIN2"}, {23, "TB6612 PWMB", "TB6612 PWMB"},
};
constexpr uint8_t PCF = 0x20;
static int last_in[sizeof INS / sizeof INS[0]];
static int last_pcf = -1;
static bool pcf_ok = false;

static void scan() {
  Serial.println("\nI2C scan (SDA 14, SCL 13):");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X%s\n", a, a == PCF ? "  = PCF8574  OK" : "");
      n++;
      if (a == PCF) pcf_ok = true;
    }
  }
  if (!pcf_ok) Serial.println("  PCF8574 NOT found at 0x20: check SDA/SCL jumpers to the module, its 3V3 + GND, A0-A2 to GND");
  if (!n) Serial.println("  nothing answered");
}

static int pcf_read() {
  if (Wire.requestFrom((int)PCF, 1) != 1) return -1;
  return Wire.read();
}
static void pcf_write(uint8_t v) { Wire.beginTransmission(PCF); Wire.write(v); Wire.endTransmission(); }

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== PeraBot main-board test ===");
  Serial.printf("3V3 rail: measure ~3.3 V on A22 (any 3V3 pin).  5V rail: ~4.6-5 V on C5 (USB feeds it through the ESP32's VIN).\n");
  Serial.printf("Battery sense (GPIO32) reads %.2f V (no battery: ~0)\n", analogReadMilliVolts(32) / 1000.0 * (10.0 + 3.3) / 3.3);
  for (size_t i = 0; i < sizeof INS / sizeof INS[0]; i++) {
    pinMode(INS[i].gpio, INS[i].pullup ? INPUT_PULLUP : INPUT);
    last_in[i] = -1;
  }
  for (auto& o : OUTS) { pinMode(o.gpio, OUTPUT); digitalWrite(o.gpio, LOW); }
  Wire.begin(14, 13);           // v3: SDA 14, SCL 13
  scan();
  if (pcf_ok) pcf_write(0xFE);       // v3: P0 XSHUT low, P1 high (red LED off), P2-P7 line inputs (1)
  Serial.println("\nInputs (touch them now, any time):");
  for (auto& in : INS) Serial.printf("  %-11s pin %-4s: %s\n", in.name, in.pin, in.how);
  Serial.println("  LINE pins 1..6: jumper to GND (read through the PCF8574)");
  Serial.println("Outputs: each goes HIGH for 2 s in turn; measure it. Type 's' to scan I2C again.\n");
}

void loop() {
  static uint32_t t_out = 0;
  static int k = -1;
  // inputs
  for (size_t i = 0; i < sizeof INS / sizeof INS[0]; i++) {
    int v = digitalRead(INS[i].gpio);
    if (v != last_in[i]) {
      if (last_in[i] != -1) Serial.printf("INPUT  %-11s (%s) -> %s\n", INS[i].name, INS[i].pin, v ? "HIGH" : "LOW");
      last_in[i] = v;
    }
  }
  if (pcf_ok) {
    int v = pcf_read();
    if (v >= 0) {
      v = (v >> 2) & 0x3F;          // v3: line on P2-P7
      if (last_pcf >= 0 && v != last_pcf)
        for (int b = 0; b < 6; b++)
          if (((v ^ last_pcf) >> b) & 1)
            Serial.printf("INPUT  LINE D%d (B%d) -> %s\n", b + 1, 8 - b, (v >> b) & 1 ? "HIGH" : "LOW (touched)");
      last_pcf = v;
    }
  }
  // outputs: walk ESP32 pins, then the PCF8574's P6 (XSHUT) and P7 (red LED cathode)
  if (millis() - t_out > 2000) {
    t_out = millis();
    if (k >= 0 && k < (int)(sizeof OUTS / sizeof OUTS[0])) digitalWrite(OUTS[k].gpio, LOW);
    k = (k + 1) % (int)(sizeof OUTS / sizeof OUTS[0] + 2);
    if (k < (int)(sizeof OUTS / sizeof OUTS[0])) {
      digitalWrite(OUTS[k].gpio, HIGH);
      Serial.printf("OUTPUT %-16s HIGH now: pin %s should read ~3.3 V\n", OUTS[k].name, OUTS[k].pin);
    } else if (pcf_ok && k == (int)(sizeof OUTS / sizeof OUTS[0])) {
      pcf_write(0xFF);
      Serial.println("OUTPUT XSHUT (PCF P0)    HIGH now: ToF R XSHUT pin should read ~3.3 V");
    } else if (pcf_ok) {
      pcf_write(0xFC);               // P0 low again, P1 LOW = red LED on once the button board is connected
      Serial.println("OUTPUT RED LED (PCF P1)  LOW now:  BUTTONS RED-K should read ~0 V (XSHUT back to 0 V)");
    }
  }
  if (Serial.available() && Serial.read() == 's') scan();
  delay(5);
}
#endif
