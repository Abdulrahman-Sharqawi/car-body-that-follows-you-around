#include "CarHW.h"
#include <Wire.h>
#include <driver/gpio.h>

namespace car {

// ======================================================================
// I2C
// ======================================================================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
bool i2cWrite(uint8_t addr, const uint8_t *data, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(data, n);
  return Wire.endTransmission() == 0;
}
int i2cReadReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)addr, 1) != 1) return -1;
  return Wire.read();
}

// ======================================================================
// PCA9685
// ======================================================================
static bool s_pcaReady = false;

static bool pcaWrite8(uint8_t reg, uint8_t v) {
  uint8_t b[2] = {reg, v};
  return i2cWrite(PCA9685_ADDR, b, 2);
}
void pcaSetPWM(uint8_t ch, uint16_t on, uint16_t off) {
  uint8_t b[5] = {uint8_t(0x06 + 4 * ch), uint8_t(on & 0xFF), uint8_t(on >> 8),
                  uint8_t(off & 0xFF), uint8_t(off >> 8)};
  i2cWrite(PCA9685_ADDR, b, 5);
}
void pcaDuty(uint8_t ch, int v) {
  if (v <= 0) pcaSetPWM(ch, 0, 4096);          // full off
  else if (v >= 4095) pcaSetPWM(ch, 4096, 0);  // full on
  else pcaSetPWM(ch, 0, v);
}
bool pcaInit() {
  s_pcaReady = false;
  if (!i2cPresent(PCA9685_ADDR)) return false;
  pcaWrite8(0x00, 0x10);  // MODE1: sleep (required to change the prescaler)
  pcaWrite8(0xFE, 121);   // 25 MHz / (4096 * 50 Hz) - 1 = 121 -> 50 Hz, same as Freenove
  pcaWrite8(0x00, 0x20);  // wake, register auto-increment
  delay(2);
  pcaWrite8(0x00, 0xA0);  // restart PWM
  pcaWrite8(0x01, 0x04);  // MODE2: totem-pole outputs
  for (uint8_t ch = 0; ch < 16; ch++) pcaSetPWM(ch, 0, 4096);
  s_pcaReady = i2cReadReg(PCA9685_ADDR, 0xFE) == 121;
  return s_pcaReady;
}
bool pcaReady() { return s_pcaReady; }

static const uint8_t kMotorCh[4][2] = {
    {M1_IN1, M1_IN2}, {M2_IN1, M2_IN2}, {M3_IN1, M3_IN2}, {M4_IN1, M4_IN2}};

void motorSet(int i, int speed) {
  if (!s_pcaReady || i < 0 || i > 3) return;
  speed = constrain(speed, -4095, 4095);
  if (speed >= 0) { pcaDuty(kMotorCh[i][0], speed); pcaDuty(kMotorCh[i][1], 0); }
  else            { pcaDuty(kMotorCh[i][0], 0);     pcaDuty(kMotorCh[i][1], -speed); }
}
void motorsStop() {
  for (int i = 0; i < 4; i++) motorSet(i, 0);
}
void servoSet(uint8_t ch, int angle) {
  if (!s_pcaReady) return;
  if (ch == SERVO_2_CH) angle = constrain(angle, 80, 180);
  angle = constrain(angle, 0, 180);
  pcaSetPWM(ch, 0, 102 + (512 - 102) * angle / 180);  // 0.5 .. 2.5 ms pulse
}

// ======================================================================
// Sensors
// ======================================================================
int trackerRead() {
  uint8_t ff = 0xFF;  // all pins high = inputs (quasi-bidirectional port)
  if (!i2cWrite(PCF8574_ADDR, &ff, 1)) return -1;
  if (Wire.requestFrom((int)PCF8574_ADDR, 1) != 1) return -1;
  return Wire.read() & 0x07;
}

float sonicReadCm(uint32_t timeoutUs) {
  static bool init = false;
  if (!init) {
    pinMode(PIN_SONIC_TRIG, OUTPUT);
    pinMode(PIN_SONIC_ECHO, INPUT);
    init = true;
  }
  digitalWrite(PIN_SONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_SONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_SONIC_TRIG, LOW);
  unsigned long t = pulseIn(PIN_SONIC_ECHO, HIGH, timeoutUs);
  return t ? t * 0.0343f / 2.0f : -1.0f;
}

int adcAvg(int pin, int n, int *mn, int *mx) {
  long sum = 0;
  int lo = 9999, hi = 0;
  for (int i = 0; i < n; i++) {
    int v = analogReadMilliVolts(pin);
    sum += v; lo = min(lo, v); hi = max(hi, v);
  }
  if (mn) *mn = lo;
  if (mx) *mx = hi;
  return sum / n;
}

static void detachPin(int pin) {
  gpio_reset_pin((gpio_num_t)pin);  // unroute RMT / LEDC etc. from the pin
  gpio_pullup_dis((gpio_num_t)pin);
  gpio_pulldown_dis((gpio_num_t)pin);
  analogSetPinAttenuation(pin, ADC_11db);
}

int readPinMv(int pin, int n) {
  detachPin(pin);
  return adcAvg(pin, n);
}

// A divider / sensor barely moves when the internal ~45k pull-up is swapped for the
// pull-down; an unconnected pin swings almost rail to rail.
AdcProbe adcProbe(int pin) {
  AdcProbe p;
  detachPin(pin);
  gpio_pullup_en((gpio_num_t)pin);
  delay(5);
  p.mvPullUp = adcAvg(pin, 16);
  gpio_pullup_dis((gpio_num_t)pin);
  gpio_pulldown_en((gpio_num_t)pin);
  delay(5);
  p.mvPullDown = adcAvg(pin, 16);
  gpio_pulldown_dis((gpio_num_t)pin);
  delay(5);
  p.mv = adcAvg(pin, 32, &p.mvMin, &p.mvMax);
  p.driven = abs(p.mvPullUp - p.mvPullDown) < 1200;
  return p;
}

float batteryVolts(int *pinMv) {
  int mv = readPinMv(PIN_BATTERY, 16);
  if (PIN_BATTERY == PIN_WS2812) {
    // The LED strip shares this pin: hold it low >300 us so a stray edge from the
    // pin switching to input is discarded by the WS2812s instead of shifting the data.
    pinMode(PIN_BATTERY, OUTPUT);
    digitalWrite(PIN_BATTERY, LOW);
    delayMicroseconds(350);
  }
  if (pinMv) *pinMv = mv;
  return mv / 1000.0f * BATTERY_COEFF;
}

int batteryPercent(float v) {
  int p = (int)((v - 6.4f) / (8.4f - 6.4f) * 100.0f + 0.5f);
  return constrain(p, 0, 100);
}

// ======================================================================
// Buzzer
// ======================================================================
#define BUZZER_LEDC_CH 4
void buzzerTone(uint32_t hz) {
  static bool attached = false;
  if (!attached) {
    ledcSetup(BUZZER_LEDC_CH, 2000, 10);
    ledcAttachPin(PIN_BUZZER, BUZZER_LEDC_CH);
    attached = true;
  }
  ledcWriteTone(BUZZER_LEDC_CH, hz);
}

// ======================================================================
// IR receiver (NEC). Receiver output is active-low: 9 ms mark, 4.5 ms space, 32 bits.
// Codes are assembled MSB-first, matching the Freenove remote table (e.g. 0xFF02FD).
// ======================================================================
static volatile uint32_t s_irT[160];
static volatile int s_irN = 0;
static volatile uint32_t s_irLast = 0;

static void IRAM_ATTR irIsr() {
  uint32_t now = micros();
  if (s_irN < 160) s_irT[s_irN++] = now;
  s_irLast = now;
}
void irBegin() {
  pinMode(PIN_IR_RECV, INPUT_PULLUP);
  s_irN = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_IR_RECV), irIsr, CHANGE);
}
void irEnd() { detachInterrupt(digitalPinToInterrupt(PIN_IR_RECV)); }

static bool near(uint32_t v, uint32_t target, uint32_t tol) { return v + tol > target && v < target + tol; }

IrResult irPoll(uint32_t &code) {
  if (s_irN == 0 || micros() - s_irLast < 15000) return IR_NONE;
  uint32_t t[160];
  noInterrupts();
  int n = s_irN;
  for (int i = 0; i < n; i++) t[i] = s_irT[i];
  s_irN = 0;
  interrupts();
  for (int k = 0; k + 2 < n; k++) {
    uint32_t mark = t[k + 1] - t[k], space = t[k + 2] - t[k + 1];
    if (!near(mark, 9000, 1500)) continue;
    if (near(space, 2250, 600)) return IR_REPEAT;
    if (!near(space, 4500, 1000) || k + 2 + 64 >= n) continue;
    uint32_t value = 0;
    for (int b = 0; b < 32; b++) {
      uint32_t sp = t[k + 4 + 2 * b] - t[k + 3 + 2 * b];
      value = (value << 1) | (sp > 1100 ? 1 : 0);
    }
    code = value;
    return IR_CODE;
  }
  return IR_UNKNOWN;
}

// ======================================================================
// VK16K33 / HT16K33 matrix
// ======================================================================
static bool matrixCmd(uint8_t c) { return i2cWrite(MATRIX_ADDR, &c, 1); }
bool matrixBegin() {
  return i2cPresent(MATRIX_ADDR) && matrixCmd(0x21) && matrixCmd(0x81) && matrixCmd(0xE8);
}
bool matrixShow(const uint8_t rows16[16]) {
  uint8_t b[17];
  b[0] = 0x00;
  memcpy(b + 1, rows16, 16);
  return i2cWrite(MATRIX_ADDR, b, 17);
}

}  // namespace car
