// Freenove 4WD Car Kit for ESP32 - hardware self-test   (pio run -e selftest -t upload)
// On boot: runs every test that does NOT move anything, then prints a summary.
// Then waits for single-letter commands on the serial monitor (115200 baud). Send 'h' for help.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <stdarg.h>
#include <Adafruit_NeoPixel.h>
#include "esp_camera.h"
#include "CarHW.h"

using namespace car;

// ======================================================================
// Reporting
// ======================================================================
static int nPass, nFail, nWarn;

static void report(const char *tag, const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  Serial.printf("[%s] %s\n", tag, buf);
  if (!strcmp(tag, "PASS")) nPass++;
  else if (!strcmp(tag, "FAIL")) nFail++;
  else if (!strcmp(tag, "WARN")) nWarn++;
}
#define PASS(...) report("PASS", __VA_ARGS__)
#define FAIL(...) report("FAIL", __VA_ARGS__)
#define WARN(...) report("WARN", __VA_ARGS__)
#define INFO(...) report("INFO", __VA_ARGS__)

static void section(const char *name) { Serial.printf("\n=== %s ===\n", name); }

// ======================================================================
// Tests
// ======================================================================
static void testSystem() {
  section("ESP32 system");
  INFO("Chip %s rev %d, %d cores @ %d MHz", ESP.getChipModel(), ESP.getChipRevision(),
       ESP.getChipCores(), ESP.getCpuFreqMHz());
  INFO("Flash %u KB, free heap %u bytes", ESP.getFlashChipSize() / 1024, ESP.getFreeHeap());
  uint64_t mac = ESP.getEfuseMac();
  INFO("MAC %02X:%02X:%02X:%02X:%02X:%02X", (uint8_t)mac, (uint8_t)(mac >> 8), (uint8_t)(mac >> 16),
       (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  if (psramFound()) PASS("PSRAM found: %u KB (needed for the camera)", ESP.getPsramSize() / 1024);
  else FAIL("No PSRAM - camera frame buffers will not fit (wrong board selected?)");
}

static void testI2C() {
  section("I2C bus scan (SDA 13, SCL 14)");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!i2cPresent(a)) continue;
    found++;
    const char *what = "unknown device";
    if (a == PCA9685_ADDR) what = "PCA9685 PWM driver (motors/servos)";
    else if (a == PCA9685_ALLCALL) what = "PCA9685 all-call address (normal)";
    else if (a == PCF8574_ADDR) what = "PCF8574 line-tracking sensor";
    else if (a == MATRIX_ADDR) what = "VK16K33 LED matrix";
    INFO("0x%02X  %s", a, what);
  }
  if (!found) {
    FAIL("No I2C devices at all - car board unpowered or ESP32 not seated (turn the battery switch ON)");
    return;
  }
  if (i2cPresent(PCA9685_ADDR)) PASS("PCA9685 @0x5F present");
  else FAIL("PCA9685 @0x5F missing - motors and servos cannot work");
  if (i2cPresent(PCF8574_ADDR)) PASS("PCF8574 line tracker @0x20 present");
  else WARN("PCF8574 line tracker @0x20 missing - check the tracking module cable");
  if (i2cPresent(MATRIX_ADDR)) PASS("LED matrix @0x71 present");
  else WARN("LED matrix @0x71 not found (optional module, may not be fitted)");
}

static void testPCA() {
  section("PCA9685 init");
  if (pcaInit()) PASS("PCA9685 configured for 50 Hz, all outputs off (prescaler read back OK)");
  else FAIL("PCA9685 did not accept configuration");
}

static void testBattery() {
  section("Battery voltage (GPIO 32)");
  AdcProbe p = adcProbe(PIN_BATTERY);
  float vb = p.mv / 1000.0f * BATTERY_COEFF;
  INFO("pin %d mV (min %d, max %d) | pull-up %d mV, pull-down %d mV", p.mv, p.mvMin, p.mvMax,
       p.mvPullUp, p.mvPullDown);
  if (!p.driven) {
    WARN("GPIO 32 is floating - no battery divider on this pin");
    return;
  }
  INFO("Battery estimate = %.2f V (x%.1f divider)", vb, BATTERY_COEFF);
  if (vb < 1.0f) FAIL("Battery reads ~0 V - batteries missing or power switch OFF");
  else if (vb < 6.4f) WARN("Battery LOW (%.2f V) - charge the 18650s (motors may stall)", vb);
  else if (vb <= 8.8f) PASS("Battery OK (%.2f V, 2x18650 range 6.4-8.4 V)", vb);
  else WARN("Battery reads %.2f V - above 2x18650 max, divider coefficient may differ", vb);
}

static void testPhoto(int seconds) {
  section("Photoresistor (GPIO 33)");
  AdcProbe p = adcProbe(PIN_PHOTO);
  INFO("light %d mV | pull-up %d mV, pull-down %d mV", p.mv, p.mvPullUp, p.mvPullDown);
  if (!p.driven) { FAIL("GPIO 33 is floating - photoresistor not connected"); return; }
  if (p.mv < 20 || p.mv > 3150) WARN("Reading stuck at a rail (%d mV) - check sensor", p.mv);
  else PASS("Photoresistor responds (%d mV)", p.mv);
  if (seconds <= 0) return;
  Serial.printf("Cover / shine a light on the sensor for %d s...\n", seconds);
  int lo = 9999, hi = 0;
  uint32_t end = millis() + seconds * 1000UL;
  while (millis() < end) {
    int v = adcAvg(PIN_PHOTO, 8);
    lo = min(lo, v); hi = max(hi, v);
    Serial.printf("  light %4d mV\n", v);
    delay(250);
  }
  if (hi - lo > 150) PASS("Light level changed by %d mV - sensor works", hi - lo);
  else WARN("Light level only changed by %d mV", hi - lo);
}

static void testUltrasonic(int samples) {
  section("Ultrasonic HC-SR04 (Trig 12, Echo 15)");
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    float cm = sonicReadCm();
    if (cm > 0) { ok++; Serial.printf("  distance %.1f cm\n", cm); }
    else Serial.println("  no echo");
    delay(80);
  }
  if (ok) PASS("Ultrasonic echoes received (%d/%d)", ok, samples);
  else FAIL("No echo - module not plugged in, wrong orientation, or nothing within 4 m");
}

static void printTrack(int v) {
  Serial.printf("  L:%d M:%d R:%d  (value %d)\n", v & 1, (v >> 1) & 1, (v >> 2) & 1, v);
}
static void testTracker(int seconds) {
  section("Line tracker (PCF8574 @0x20)");
  int v = trackerRead();
  if (v < 0) { FAIL("Cannot read line tracker"); return; }
  printTrack(v);
  PASS("Line tracker readable (1 = black line / no reflection)");
  if (seconds <= 0) return;
  Serial.printf("Move a black line / your finger under each sensor for %d s...\n", seconds);
  int seen = 0, last = -1;
  uint32_t end = millis() + seconds * 1000UL;
  while (millis() < end) {
    v = trackerRead();
    if (v >= 0 && v != last) { printTrack(v); last = v; seen |= v; }
    delay(30);
  }
  if (seen == 7) PASS("All three tracking sensors changed state");
  else WARN("Sensors that never triggered: %s%s%s", (seen & 1) ? "" : "L ", (seen & 2) ? "" : "M ",
            (seen & 4) ? "" : "R");
}

static void testMatrix() {
  section("LED matrix (VK16K33 @0x71)");
  if (!i2cPresent(MATRIX_ADDR)) { WARN("Matrix not present - skipped"); return; }
  bool ok = matrixBegin();
  uint8_t buf[16];
  memset(buf, 0xFF, 16);
  ok &= matrixShow(buf);
  delay(700);
  for (int i = 0; i < 16; i++) buf[i] = ((i / 2) & 1) ? 0x55 : 0xAA;  // checkerboard
  ok &= matrixShow(buf);
  delay(700);
  memset(buf, 0, 16);
  ok &= matrixShow(buf);
  if (ok) PASS("Matrix accepted data (you should have seen ALL ON, then a checkerboard)");
  else FAIL("Matrix I2C writes failed");
}

static void testBuzzer() {
  section("Buzzer (GPIO 2)");
  const int notes[] = {1000, 1500, 2000};
  for (int f : notes) { buzzerTone(f); delay(150); }
  buzzerTone(0);
  INFO("Played 3 rising beeps - confirm you heard them");
}

static Adafruit_NeoPixel strip(WS2812_COUNT, PIN_WS2812, NEO_GRB + NEO_KHZ800);
static void testLeds() {
  section("WS2812 RGB LEDs (GPIO 32, 12 LEDs)");
  strip.begin();
  strip.setBrightness(40);
  const uint32_t colors[] = {strip.Color(255, 0, 0), strip.Color(0, 255, 0), strip.Color(0, 0, 255)};
  for (uint32_t c : colors) { strip.fill(c); strip.show(); delay(400); }
  for (int i = 0; i < WS2812_COUNT; i++) {
    strip.clear();
    strip.setPixelColor(i, strip.Color(255, 255, 255));
    strip.show();
    delay(60);
  }
  strip.clear();
  strip.show();
  INFO("Showed RED, GREEN, BLUE, then a white chase - confirm all 12 LEDs lit (needs battery ON)");
}

static void testIR(int seconds) {
  section("IR receiver (GPIO 0)");
  pinMode(PIN_IR_RECV, INPUT_PULLUP);
  delay(5);
  if (digitalRead(PIN_IR_RECV) == HIGH) PASS("IR receiver idle level HIGH (correct)");
  else WARN("IR line is LOW at idle - receiver missing or noisy");
  if (seconds <= 0) return;
  Serial.printf("Point the IR remote at the car and press keys for %d s...\n", seconds);
  irBegin();
  int codes = 0;
  uint32_t end = millis() + seconds * 1000UL, code;
  while (millis() < end) {
    switch (irPoll(code)) {
      case IR_CODE:    Serial.printf("  IR: NEC code 0x%08X\n", code); codes++; break;
      case IR_REPEAT:  Serial.println("  IR: repeat"); break;
      case IR_UNKNOWN: Serial.println("  IR: signal, not NEC"); break;
      default: break;
    }
    delay(5);
  }
  irEnd();
  if (codes) PASS("IR receiver decoded %d key presses", codes);
  else WARN("No IR key press decoded");
}

static void testCamera() {
  section("Camera (OV2640)");
  camera_config_t c = {};
  c.pin_pwdn = CAM_PIN_PWDN;   c.pin_reset = CAM_PIN_RESET; c.pin_xclk = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD; c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7; c.pin_d6 = CAM_PIN_D6; c.pin_d5 = CAM_PIN_D5; c.pin_d4 = CAM_PIN_D4;
  c.pin_d3 = CAM_PIN_D3; c.pin_d2 = CAM_PIN_D2; c.pin_d1 = CAM_PIN_D1; c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF; c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 10000000;
  c.ledc_timer = LEDC_TIMER_1;
  c.ledc_channel = LEDC_CHANNEL_1;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = psramFound() ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
  c.jpeg_quality = 12;
  c.fb_count = 1;
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    FAIL("esp_camera_init failed (0x%x) - check the camera ribbon cable", err);
    return;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) INFO("Sensor PID 0x%X (%s)", s->id.PID, s->id.PID == 0x26 ? "OV2640" : "other");
  int good = 0;
  for (int i = 0; i < 3; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
      Serial.printf("  frame %d: %ux%u, %u bytes JPEG\n", i, fb->width, fb->height, fb->len);
      if (fb->len > 1000) good++;
      esp_camera_fb_return(fb);
    } else {
      Serial.printf("  frame %d: capture failed\n", i);
    }
  }
  esp_camera_deinit();
  if (good) PASS("Camera captured %d/3 frames", good);
  else FAIL("Camera initialised but no frames captured");
}

static void testWifi() {
  section("WiFi radio");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks();
  if (n > 0) {
    PASS("WiFi scan found %d networks", n);
    for (int i = 0; i < n && i < 5; i++)
      INFO("  %-28s %4d dBm ch%d", WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
  } else if (n == 0) WARN("WiFi radio works but no networks in range");
  else FAIL("WiFi scan failed (%d)", n);
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);
}

static void testServos() {
  section("Servos (PCA9685 ch0 = pan, ch1 = tilt)");
  if (!pcaReady()) { FAIL("PCA9685 not ready"); return; }
  int pan[] = {90, 45, 135, 90};
  for (int a : pan) { Serial.printf("  servo1 -> %d deg\n", a); servoSet(SERVO_1_CH, a); delay(600); }
  int tilt[] = {90, 150, 90};
  for (int a : tilt) { Serial.printf("  servo2 -> %d deg\n", a); servoSet(SERVO_2_CH, a); delay(600); }
  INFO("Servo 1 swept 45..135, servo 2 swept 90..150 - confirm both moved (needs battery ON)");
}

static void testMotors() {
  section("Motors - car should be LIFTED so wheels spin freely");
  if (!pcaReady()) { FAIL("PCA9685 not ready"); return; }
  const int speed = 2000;
  for (int i = 0; i < 4; i++) {
    Serial.printf("  M%d forward\n", i + 1);
    motorSet(i, speed);  delay(700); motorSet(i, 0); delay(300);
    Serial.printf("  M%d backward\n", i + 1);
    motorSet(i, -speed); delay(700); motorSet(i, 0); delay(400);
  }
  Serial.println("  all 4 forward");
  for (int i = 0; i < 4; i++) motorSet(i, speed);
  delay(800);
  motorsStop();
  INFO("Each wheel ran forward then back, then all together - note any wheel that did not spin or spun the wrong way");
}

// ======================================================================
// Runner / menu
// ======================================================================
static void runSafeTests() {
  nPass = nFail = nWarn = 0;
  Serial.println("\n##### AUTO SELF-TEST (nothing moves) #####");
  testSystem();
  testI2C();
  testPCA();
  testBattery();
  testPhoto(0);
  testUltrasonic(5);
  testTracker(0);
  testMatrix();
  testBuzzer();
  testLeds();
  testIR(0);
  testCamera();
  testWifi();
  Serial.printf("\n##### SUMMARY: %d PASS, %d WARN, %d FAIL #####\n", nPass, nWarn, nFail);
}

static void help() {
  Serial.println(
      "\nCommands:\n"
      "  a  run all safe tests again     s  system info\n"
      "  i  I2C scan                     b  battery\n"
      "  l  light sensor (10 s live)     u  ultrasonic (20 readings)\n"
      "  t  line tracker (15 s live)     r  IR remote (15 s listen)\n"
      "  z  buzzer                       w  WS2812 LEDs\n"
      "  e  LED matrix                   c  camera\n"
      "  f  WiFi scan\n"
      "  v  SERVOS sweep   (moves)\n"
      "  m  MOTORS test    (wheels spin - lift the car!)\n"
      "  x  stop motors    h  help");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  pcaInit();  // first thing: make sure no motor keeps running from an old program
  delay(800);
  Serial.println("\n\nFreenove 4WD Car (ESP32) - hardware self-test");
  runSafeTests();
  help();
}

void loop() {
  if (!Serial.available()) { delay(10); return; }
  char c = Serial.read();
  if (c == '\r' || c == '\n' || c == ' ') return;
  nPass = nFail = nWarn = 0;
  switch (c) {
    case 'a': runSafeTests(); break;
    case 's': testSystem(); break;
    case 'i': testI2C(); break;
    case 'b': testBattery(); break;
    case 'l': testPhoto(10); break;
    case 'u': testUltrasonic(20); break;
    case 't': testTracker(15); break;
    case 'r': testIR(15); break;
    case 'z': testBuzzer(); break;
    case 'w': testLeds(); break;
    case 'e': testMatrix(); break;
    case 'c': testCamera(); break;
    case 'f': testWifi(); break;
    case 'v': testServos(); break;
    case 'm': testMotors(); break;
    case 'x': motorsStop(); Serial.println("motors stopped"); break;
    case 'h': default: help(); break;
  }
  Serial.println("> ready");
}
