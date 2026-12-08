// Freenove 4WD Car Kit for ESP32 - WiFi + USB control firmware   (pio run -e control -t upload)
//
// Control it either over the USB cable (open web/index.html in Chrome/Edge, click "Connect USB")
// or over WiFi: it creates a hotspot "FreenoveCar-XXXX" (password in wifi_config.h) and serves the control
// page (web/index.html, embedded at build time) at http://192.168.4.1
//   port 80 : page + JSON API (/api/...) + /capture snapshot
//   port 81 : /stream  MJPEG camera stream
//   leg detector (follow-me, step 1: detect + plan a path, no driving): vision.cpp / legs_core.h
//
// Threading: HTTP handlers only write "command" variables; loop() owns the I2C bus, the LEDs,
// the ADC and the buzzer, and applies the commands. If the page stops sending drive commands
// for 700 ms the motors stop (watchdog), so a lost connection cannot leave the car running.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "mbedtls/base64.h"
#include "CarHW.h"
#include "wifi_config.h"
#include "vision.h"

using namespace car;

extern const char index_html_start[] asm("_binary_web_index_html_start");

// ======================================================================
// State
// ======================================================================
enum Mode { MODE_MANUAL, MODE_LINE, MODE_AVOID, MODE_COUNT };
static const char *kModeNames[] = {"manual", "line", "avoid"};

enum LedMode { LED_OFF, LED_SOLID, LED_BLINK, LED_BREATHE, LED_RAINBOW, LED_CHASE, LED_POLICE, LED_CUSTOM, LED_COUNT };
static const char *kLedNames[] = {"off", "solid", "blink", "breathe", "rainbow", "chase", "police", "custom"};

// Settings (saved in flash)
static Preferences prefs;
static volatile int  cfgSpeed = 2600;    // max motor duty 0..4095
static volatile int  cfgMinDuty = 1300;  // motors stall below this
static volatile int  cfgInvert = 0;      // bit i = reverse motor i
static volatile bool cfgSwap = false;    // swap left / right side

// Commands (written by HTTP task, consumed by loop)
static volatile Mode     mode = MODE_MANUAL;
static volatile bool     modeChanged = false;
static volatile int      driveL = 0, driveR = 0;  // -100..100 %
static volatile uint32_t driveStamp = 0;
static volatile int      rawMotor[4] = {0, 0, 0, 0};
static volatile uint32_t rawUntil = 0;
static volatile int      servoTarget[2] = {90, 90};
static volatile bool     servoDirty = true;
static volatile uint32_t toneHz = 0, toneMs = 0;
static volatile bool     toneDirty = false;
static volatile int      tuneRequest = 0;      // 0 = none, else song number (1 = chime, 2 = chess)
static volatile int      sirenRequest = -1;    // -1 = none, 0 = siren off, 1 wail, 2 yelp, 3 hi-lo
static volatile int      sSiren = 0;           // siren playing now
static volatile bool     irDrive = true;

static volatile LedMode  ledMode = LED_SOLID;
static volatile uint32_t ledColor = 0x0040FF;
static volatile uint8_t  ledBright = 40;
static volatile bool     ledDirty = true;
static uint32_t ledCustom[WS2812_COUNT];
static uint32_t ledFrame[WS2812_COUNT];  // what is currently shown
static portMUX_TYPE ledMux = portMUX_INITIALIZER_UNLOCKED;

// Sensor cache (written by loop, read by HTTP task)
static volatile float    sBat = 0;
static volatile int      sBatMv = 0;
static volatile int      sLight = 0;
static volatile float    sDist = -1;
static volatile int      sTrack = -1;
static volatile uint32_t sIrCode = 0, sIrCount = 0;
static volatile int      sMotor[4] = {0, 0, 0, 0};
static volatile uint32_t streamFrames = 0;
static volatile int      streamClients = 0;
static bool camOk = false;

static Adafruit_NeoPixel strip(WS2812_COUNT, PIN_WS2812, NEO_GRB + NEO_KHZ800);

// ======================================================================
// Motor logic
// ======================================================================
static int dutyFromPct(int pct) {
  if (pct == 0) return 0;
  int a = min(abs(pct), 100);
  int lo = min((int)cfgMinDuty, (int)cfgSpeed);
  int d = lo + (cfgSpeed - lo) * a / 100;
  return pct < 0 ? -d : d;
}

// IR remote (Freenove remote codes)
static int irDir = 0;  // 0 none, 1 fwd, 2 back, 3 left, 4 right
static uint32_t irUntil = 0;
static int irDirFor(uint32_t code) {
  switch (code & 0xFFFFFF) {
    case 0xFF02FD: return 1;
    case 0xFF9867: return 2;
    case 0xFFE01F: return 3;
    case 0xFF906F: return 4;
    default: return 0;
  }
}

static int avoidState = 0;
static uint32_t avoidUntil = 0;
static bool avoidRight = true;

static void computeTargets(uint32_t now, int out[4]) {
  int L = 0, R = 0;
  bool raw = false;

  if (mode == MODE_LINE) {
    switch (sTrack) {
      case 2: case 5: L = R = dutyFromPct(55); break;                 // on the line
      case 1: case 3: L = dutyFromPct(-60); R = dutyFromPct(80); break;  // line on the left
      case 4: case 6: L = dutyFromPct(80); R = dutyFromPct(-60); break;  // line on the right
      default: break;                                                 // 0 = lost, 7 = cross / lifted
    }
  } else if (mode == MODE_AVOID) {
    if (avoidState == 0) {
      if (sDist > 0 && sDist < 30) { avoidState = 1; avoidUntil = now + 400; }
      else L = R = dutyFromPct(55);
    }
    if (avoidState == 1) {
      L = R = dutyFromPct(-55);
      if ((int32_t)(now - avoidUntil) >= 0) { avoidState = 2; avoidUntil = now + 450; avoidRight = !avoidRight; }
    } else if (avoidState == 2) {
      L = dutyFromPct(avoidRight ? 75 : -75);
      R = -L;
      if ((int32_t)(now - avoidUntil) >= 0) avoidState = 0;
    }
  } else {  // manual
    if ((int32_t)(rawUntil - now) > 0) {
      raw = true;
      for (int i = 0; i < 4; i++) out[i] = rawMotor[i];
    } else if (irDrive && irDir && (int32_t)(irUntil - now) > 0) {
      const int p = 75;
      if (irDir == 1) L = R = dutyFromPct(p);
      if (irDir == 2) L = R = dutyFromPct(-p);
      if (irDir == 3) { L = dutyFromPct(-p); R = dutyFromPct(p); }
      if (irDir == 4) { L = dutyFromPct(p); R = dutyFromPct(-p); }
    } else if (now - driveStamp < 700) {
      L = dutyFromPct(driveL);
      R = dutyFromPct(driveR);
    }
  }
  if (!raw) {
    if (cfgSwap) { int t = L; L = R; R = t; }
    out[0] = out[1] = L;  // M1, M2 = left side
    out[2] = out[3] = R;  // M3, M4 = right side
  }
  for (int i = 0; i < 4; i++)
    if (cfgInvert & (1 << i)) out[i] = -out[i];
}

// ======================================================================
// LEDs
// ======================================================================
static uint32_t scaleColor(uint32_t c, float f) {
  uint8_t r = ((c >> 16) & 0xFF) * f, g = ((c >> 8) & 0xFF) * f, b = (c & 0xFF) * f;
  return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}

static void updateLeds(uint32_t now) {
  static uint32_t last = 0;
  LedMode m = ledMode;
  bool animated = m >= LED_BLINK && m <= LED_POLICE;
  if (!ledDirty && !(animated && now - last >= 30)) return;
  last = now;
  ledDirty = false;

  uint32_t c = ledColor, f[WS2812_COUNT];
  for (int i = 0; i < WS2812_COUNT; i++) {
    switch (m) {
      case LED_SOLID:   f[i] = c; break;
      case LED_BLINK:   f[i] = (now / 400) % 2 ? c : 0; break;
      case LED_BREATHE: f[i] = scaleColor(c, (1 - cosf(now * 2 * PI / 2400.0f)) / 2); break;
      case LED_RAINBOW: f[i] = Adafruit_NeoPixel::ColorHSV((now * 24 + i * 65536 / WS2812_COUNT) & 0xFFFF); break;
      case LED_CHASE: {
        int head = (now / 70) % WS2812_COUNT, d = (head - i + WS2812_COUNT) % WS2812_COUNT;
        f[i] = d < 4 ? scaleColor(c, 1.0f - d / 4.0f) : 0;
        break;
      }
      case LED_POLICE: {
        int ph = (now / 120) % 6;
        bool left = i < WS2812_COUNT / 2;
        if (ph < 3) f[i] = left && ph != 1 ? 0xFF0000 : 0;
        else        f[i] = !left && ph != 4 ? 0x0000FF : 0;
        break;
      }
      case LED_CUSTOM:
        portENTER_CRITICAL(&ledMux);
        f[i] = ledCustom[i];
        portEXIT_CRITICAL(&ledMux);
        break;
      default: f[i] = 0;
    }
  }
  strip.setBrightness(ledBright);
  for (int i = 0; i < WS2812_COUNT; i++) {
    strip.setPixelColor(i, f[i]);
    ledFrame[i] = f[i];
  }
  strip.show();
}

// ======================================================================
// Camera
// ======================================================================
struct FsName { const char *name; framesize_t fs; };
static const FsName kFrameSizes[] = {
    {"QVGA", FRAMESIZE_QVGA}, {"CIF", FRAMESIZE_CIF}, {"VGA", FRAMESIZE_VGA}, {"SVGA", FRAMESIZE_SVGA},
    {"XGA", FRAMESIZE_XGA},   {"HD", FRAMESIZE_HD},   {"UXGA", FRAMESIZE_UXGA}};

static const char *fsName(int fs) {
  for (auto &f : kFrameSizes) if (f.fs == fs) return f.name;
  return "?";
}

static bool cameraBegin() {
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
  bool ps = psramFound();
  c.frame_size = ps ? FRAMESIZE_UXGA : FRAMESIZE_QVGA;  // allocate the biggest buffers, shrink below
  c.jpeg_quality = 12;
  c.fb_count = ps ? 3 : 1;  // stream + leg detector + snapshot may each hold one
  c.fb_location = ps ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = ps ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, (framesize_t)prefs.getInt("fs", FRAMESIZE_VGA));
  s->set_quality(s, prefs.getInt("q", 12));
  s->set_vflip(s, prefs.getInt("vflip", 0));
  s->set_hmirror(s, prefs.getInt("hmirror", 0));
  return true;
}

// ======================================================================
// Commands - shared by HTTP (GET /api/x?a=1) and USB serial (line "/api/x?a=1")
// Each command reads a query string and writes a JSON reply into `out`.
// ======================================================================
typedef bool (*CmdFn)(const char *q, char *out, size_t len);

static bool qStr(const char *q, const char *key, char *out, size_t len) {
  return q && *q && httpd_query_key_value(q, key, out, len) == ESP_OK;
}
static bool qInt(const char *q, const char *key, int &v) {
  char b[24];
  if (!qStr(q, key, b, sizeof b)) return false;
  v = atoi(b);
  return true;
}
static bool qColor(const char *q, const char *key, uint32_t &c) {
  char b[12];
  if (!qStr(q, key, b, sizeof b)) return false;
  c = strtoul(b[0] == '#' ? b + 1 : b, nullptr, 16) & 0xFFFFFF;
  return true;
}
static const char kOk[] = "{\"ok\":true}";
static bool ok(char *out, size_t len) { strlcpy(out, kOk, len); return true; }
static bool err(char *out, size_t len, const char *msg) {
  snprintf(out, len, "{\"ok\":false,\"error\":\"%s\"}", msg);
  return false;
}

static bool cStatus(const char *, char *out, size_t len) {
  static uint32_t lastFrames = 0, lastT = 0;
  static float fps = 0;
  static portMUX_TYPE fpsMux = portMUX_INITIALIZER_UNLOCKED;
  uint32_t now = millis();
  portENTER_CRITICAL(&fpsMux);  // called from both the HTTP and the serial task
  if (now - lastT >= 1000) {
    fps = (streamFrames - lastFrames) * 1000.0f / (now - lastT);
    lastFrames = streamFrames;
    lastT = now;
  }
  float f = fps;
  portEXIT_CRITICAL(&fpsMux);

  char px[WS2812_COUNT * 9 + 4], *p = px;
  *p++ = '[';
  for (int i = 0; i < WS2812_COUNT; i++) p += sprintf(p, "%s\"%06X\"", i ? "," : "", ledFrame[i] & 0xFFFFFF);
  *p++ = ']';
  *p = 0;

  int fs = -1, q = 0, vf = 0, hm = 0;
  if (camOk) {
    sensor_t *s = esp_camera_sensor_get();
    fs = s->status.framesize; q = s->status.quality; vf = s->status.vflip; hm = s->status.hmirror;
  }
  char ir[12] = "-";
  if (sIrCount) snprintf(ir, sizeof ir, "%06X", sIrCode & 0xFFFFFF);
  float bat = sBat;
  bool sta = WiFi.status() == WL_CONNECTED;

  snprintf(out, len,
           "{\"bat\":%.2f,\"batPct\":%d,\"batMv\":%d,\"light\":%d,\"dist\":%.1f,\"track\":%d,"
           "\"ir\":\"%s\",\"irCount\":%u,\"irDrive\":%d,\"mode\":\"%s\",\"m\":[%d,%d,%d,%d],"
           "\"servo\":[%d,%d],\"led\":{\"mode\":\"%s\",\"c\":\"%06X\",\"b\":%d},\"px\":%s,"
           "\"speed\":%d,\"minDuty\":%d,\"inv\":%d,\"swap\":%d,"
           "\"cam\":%d,\"fs\":\"%s\",\"q\":%d,\"vflip\":%d,\"hmirror\":%d,\"fps\":%.1f,\"viewers\":%d,"
           "\"siren\":%d,\"pca\":%d,\"up\":%u,\"heap\":%u,\"psram\":%u,\"clients\":%d,\"sta\":\"%s\",\"rssi\":%d}",
           bat, batteryPercent(bat), sBatMv, sLight, sDist, sTrack, ir, sIrCount, irDrive ? 1 : 0,
           kModeNames[mode], sMotor[0], sMotor[1], sMotor[2], sMotor[3], servoTarget[0], servoTarget[1],
           kLedNames[ledMode], ledColor, ledBright, px, cfgSpeed, cfgMinDuty, cfgInvert, cfgSwap ? 1 : 0,
           camOk ? 1 : 0, fsName(fs), q, vf, hm, f, streamClients, sSiren, pcaReady() ? 1 : 0, now / 1000,
           ESP.getFreeHeap(), ESP.getFreePsram(), WiFi.softAPgetStationNum(),
           sta ? WiFi.localIP().toString().c_str() : "", sta ? WiFi.RSSI() : 0);
  return true;
}

static bool cDrive(const char *q, char *out, size_t len) {
  int l = 0, r = 0;
  qInt(q, "l", l);
  qInt(q, "r", r);
  l = constrain(l, -100, 100);
  r = constrain(r, -100, 100);
  if ((l || r) && mode != MODE_MANUAL) { mode = MODE_MANUAL; modeChanged = true; }  // driver override
  driveL = l;
  driveR = r;
  driveStamp = millis();
  return ok(out, len);
}

static bool cMotor(const char *q, char *out, size_t len) {
  int i = -1, v = 0, ms = 1000;
  if (!qInt(q, "i", i) || !qInt(q, "v", v)) return err(out, len, "need i and v");
  qInt(q, "ms", ms);
  v = constrain(v, -4095, 4095);
  ms = constrain(ms, 0, 5000);
  mode = MODE_MANUAL;
  for (int k = 0; k < 4; k++) rawMotor[k] = (i < 0 || i == k) ? v : 0;
  rawUntil = millis() + ms;
  return ok(out, len);
}

static bool cStop(const char *, char *out, size_t len) {
  mode = MODE_MANUAL;
  modeChanged = true;
  driveL = driveR = 0;
  rawUntil = millis();
  irUntil = 0;
  toneHz = 0; toneMs = 0; toneDirty = true;
  return ok(out, len);
}

static bool cServo(const char *q, char *out, size_t len) {
  int a;
  if (qInt(q, "pan", a)) servoTarget[0] = constrain(a, 0, 180);
  if (qInt(q, "tilt", a)) servoTarget[1] = constrain(a, 80, 180);
  servoDirty = true;
  return ok(out, len);
}

static bool cBuzz(const char *q, char *out, size_t len) {
  int hz = 2000, ms = 200, tune = 0;
  if (qInt(q, "tune", tune) && tune) { tuneRequest = tune; return ok(out, len); }
  int siren;
  if (qInt(q, "siren", siren)) { sirenRequest = constrain(siren, 0, 3); return ok(out, len); }
  qInt(q, "hz", hz);
  qInt(q, "ms", ms);
  toneHz = constrain(hz, 0, 10000);
  toneMs = constrain(ms, 0, 3000);
  toneDirty = true;
  return ok(out, len);
}

static bool cLed(const char *q, char *out, size_t len) {
  char m[16];
  if (qStr(q, "mode", m, sizeof m)) {
    for (int i = 0; i < LED_COUNT; i++)
      if (!strcmp(m, kLedNames[i])) ledMode = (LedMode)i;
  }
  uint32_t c;
  if (qColor(q, "c", c)) ledColor = c;
  int b;
  if (qInt(q, "b", b)) ledBright = constrain(b, 0, 255);
  ledDirty = true;
  return ok(out, len);
}

static bool cPixel(const char *q, char *out, size_t len) {
  int i;
  uint32_t c = ledColor;
  if (!qInt(q, "i", i)) return err(out, len, "need i");
  qColor(q, "c", c);
  portENTER_CRITICAL(&ledMux);
  if (ledMode != LED_CUSTOM)  // start the custom pattern from what is visible now
    for (int k = 0; k < WS2812_COUNT; k++) ledCustom[k] = ledFrame[k];
  if (i < 0) for (int k = 0; k < WS2812_COUNT; k++) ledCustom[k] = c;
  else if (i < WS2812_COUNT) ledCustom[i] = c;
  portEXIT_CRITICAL(&ledMux);
  ledMode = LED_CUSTOM;
  ledDirty = true;
  return ok(out, len);
}

static bool cMode(const char *q, char *out, size_t len) {
  char m[16];
  if (!qStr(q, "m", m, sizeof m)) return err(out, len, "need m");
  for (int i = 0; i < MODE_COUNT; i++) {
    if (!strcmp(m, kModeNames[i])) {
      mode = (Mode)i;
      modeChanged = true;
      return ok(out, len);
    }
  }
  return err(out, len, "unknown mode");
}

static bool cIr(const char *q, char *out, size_t len) {
  int d;
  if (qInt(q, "drive", d)) irDrive = d != 0;
  return ok(out, len);
}

static bool cConfig(const char *q, char *out, size_t len) {
  int v;
  if (qInt(q, "speed", v)) { cfgSpeed = constrain(v, 0, 4095);   prefs.putInt("speed", cfgSpeed); }
  if (qInt(q, "min", v))   { cfgMinDuty = constrain(v, 0, 4095); prefs.putInt("min", cfgMinDuty); }
  if (qInt(q, "inv", v))   { cfgInvert = v & 0x0F;               prefs.putInt("inv", cfgInvert); }
  if (qInt(q, "swap", v))  { cfgSwap = v != 0;                   prefs.putBool("swap", cfgSwap); }
  return ok(out, len);
}

static bool cCam(const char *q, char *out, size_t len) {
  if (!camOk) return err(out, len, "camera not available");
  sensor_t *s = esp_camera_sensor_get();
  char b[12];
  int v;
  if (qStr(q, "fs", b, sizeof b)) {
    for (auto &f : kFrameSizes)
      if (!strcmp(b, f.name)) { s->set_framesize(s, f.fs); prefs.putInt("fs", f.fs); }
  }
  if (qInt(q, "q", v))       { v = constrain(v, 4, 63); s->set_quality(s, v); prefs.putInt("q", v); }
  if (qInt(q, "vflip", v))   { s->set_vflip(s, v ? 1 : 0);   prefs.putInt("vflip", v ? 1 : 0); }
  if (qInt(q, "hmirror", v)) { s->set_hmirror(s, v ? 1 : 0); prefs.putInt("hmirror", v ? 1 : 0); }
  if (qInt(q, "bright", v))  s->set_brightness(s, constrain(v, -2, 2));
  return ok(out, len);
}

struct Cmd { const char *path; CmdFn fn; };
static const Cmd kCmds[] = {
    {"/api/status", cStatus}, {"/api/drive", cDrive}, {"/api/motor", cMotor},   {"/api/stop", cStop},
    {"/api/servo", cServo},   {"/api/buzz", cBuzz},   {"/api/led", cLed},       {"/api/pixel", cPixel},
    {"/api/mode", cMode},     {"/api/ir", cIr},       {"/api/config", cConfig}, {"/api/cam", cCam},
    {"/api/vision", cVision},
};

// ======================================================================
// HTTP transport
// ======================================================================
static void cors(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t hApi(httpd_req_t *req) {
  char q[256] = "";
  if (httpd_req_get_url_query_str(req, q, sizeof q) != ESP_OK) q[0] = 0;
  char out[1400];
  bool good = ((CmdFn)req->user_ctx)(q, out, sizeof out);
  if (!good) httpd_resp_set_status(req, "400 Bad Request");
  httpd_resp_set_type(req, "application/json");
  cors(req);
  return httpd_resp_sendstr(req, out);
}

static esp_err_t hIndex(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, index_html_start, strlen(index_html_start));
}

static esp_err_t hCapture(httpd_req_t *req) {
  if (!camOk) { httpd_resp_send_404(req); return ESP_FAIL; }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=car.jpg");
  cors(req);
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

#define PART_BOUNDARY "freenovecarframe"
static esp_err_t hStream(httpd_req_t *req) {
  if (!camOk) { httpd_resp_send_404(req); return ESP_FAIL; }
  static const char *kBoundary = "\r\n--" PART_BOUNDARY "\r\n";
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" PART_BOUNDARY);
  cors(req);
  streamClients++;
  esp_err_t r = ESP_OK;
  char part[80];
  while (r == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { r = ESP_FAIL; break; }
    r = httpd_resp_send_chunk(req, kBoundary, strlen(kBoundary));
    if (r == ESP_OK) {
      int n = snprintf(part, sizeof part, "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
      r = httpd_resp_send_chunk(req, part, n);
    }
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    streamFrames++;
  }
  streamClients--;
  return r;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 20;
  cfg.max_open_sockets = 6;
  cfg.lru_purge_enable = true;
  cfg.stack_size = 8192;
  httpd_handle_t web = nullptr;
  if (httpd_start(&web, &cfg) == ESP_OK) {
    httpd_uri_t u = {};
    u.method = HTTP_GET;
    u.uri = "/";        u.handler = hIndex;   httpd_register_uri_handler(web, &u);
    u.uri = "/capture"; u.handler = hCapture; httpd_register_uri_handler(web, &u);
    u.uri = "/vision/snap.jpg"; u.handler = hVisionSnap; httpd_register_uri_handler(web, &u);
    for (auto &c : kCmds) {
      u.uri = c.path;
      u.handler = hApi;
      u.user_ctx = (void *)c.fn;
      httpd_register_uri_handler(web, &u);
    }
  }

  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port = 32769;
  scfg.max_open_sockets = 3;
  scfg.lru_purge_enable = true;
  httpd_handle_t stream = nullptr;
  if (httpd_start(&stream, &scfg) == ESP_OK) {
    httpd_uri_t u = {};
    u.uri = "/stream";
    u.method = HTTP_GET;
    u.handler = hStream;
    httpd_register_uri_handler(stream, &u);
  }
}

// ======================================================================
// USB serial transport (921600 baud)
//   request : one line, e.g.  /api/drive?l=50&r=50     ("x" alone = emergency stop)
//   reply   : "@<path> <json>"  (plain {"ok":true} replies are not sent, to save bandwidth)
//   camera  : "/capture" -> "@/capture <base64 JPEG>"
// Lines that do not start with '@' are log messages.
// ======================================================================
static void serialJpeg(const char *path, const uint8_t *buf, size_t len) {
  Serial.printf("@%s ", path);
  unsigned char enc[1028];
  size_t olen;
  for (size_t i = 0; i < len; i += 768) {  // 768 = multiple of 3, so chunks concatenate cleanly
    size_t n = min((size_t)768, len - i);
    mbedtls_base64_encode(enc, sizeof enc, &olen, buf + i, n);
    Serial.write(enc, olen);
  }
  Serial.print("\n");
}

static void serialCapture() {
  camera_fb_t *fb = camOk ? esp_camera_fb_get() : nullptr;
  if (!fb) { Serial.print("@/capture -\n"); return; }
  serialJpeg("/capture", fb->buf, fb->len);
  esp_camera_fb_return(fb);
  streamFrames++;
}

static void serialSnap() {  // the leg detector's teaching snapshot
  const uint8_t *buf;
  size_t len;
  if (!visionSnapAcquire(&buf, &len)) { Serial.print("@/vision/snap -\n"); return; }
  serialJpeg("/vision/snap", buf, len);
  visionSnapRelease();
}

static void serialLine(char *line, char *out, size_t len) {
  if (!strcmp(line, "x")) { cStop("", out, len); Serial.print("# stopped\n"); return; }
  char *q = strchr(line, '?');
  if (q) *q++ = 0;
  else q = (char *)"";
  if (!strcmp(line, "/capture")) { serialCapture(); return; }
  if (!strcmp(line, "/vision/snap")) { serialSnap(); return; }
  for (auto &c : kCmds) {
    if (strcmp(line, c.path)) continue;
    bool good = c.fn(q, out, len);
    if (!good || strcmp(out, kOk)) Serial.printf("@%s %s\n", line, out);
    return;
  }
  Serial.printf("@%s {\"ok\":false,\"error\":\"unknown command\"}\n", line);
}

static void serialTask(void *) {
  static char line[300], out[1400];
  size_t n = 0;
  bool staShown = false;
  for (;;) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        if (n) { line[n] = 0; serialLine(line, out, sizeof out); n = 0; }
      } else if (n < sizeof line - 1) {
        line[n++] = c;
      }
    }
    if (!staShown && WiFi.status() == WL_CONNECTED) {
      staShown = true;
      Serial.printf("# Joined %s: http://%s\n", STA_SSID, WiFi.localIP().toString().c_str());
    }
    vTaskDelay(1);
  }
}

// ======================================================================
// Setup / loop
// ======================================================================
// ---- Songs ----
// Each note is {frequency Hz, length ms}; N_REST is silence; {0, 0} ends the song.
enum : uint16_t {
  N_REST = 0,
  N_C3 = 131, N_CS3 = 139, N_D3 = 147, N_DS3 = 156, N_E3 = 165, N_F3 = 175, N_FS3 = 185, N_G3 = 196, N_GS3 = 208, N_A3 = 220, N_AS3 = 233, N_B3 = 247,
  N_C4 = 262, N_CS4 = 277, N_D4 = 294, N_DS4 = 311, N_E4 = 330, N_F4 = 349, N_FS4 = 370, N_G4 = 392, N_GS4 = 415, N_A4 = 440, N_AS4 = 466, N_B4 = 494,
  N_C5 = 523, N_CS5 = 554, N_D5 = 587, N_DS5 = 622, N_E5 = 659, N_F5 = 698, N_FS5 = 740, N_G5 = 784, N_GS5 = 831, N_A5 = 880, N_AS5 = 932, N_B5 = 988,
  N_C6 = 1047, N_CS6 = 1109, N_D6 = 1175, N_DS6 = 1245, N_E6 = 1319, N_F6 = 1397, N_FS6 = 1480, N_G6 = 1568, N_GS6 = 1661, N_A6 = 1760, N_AS6 = 1865, N_B6 = 1976,
  N_C7 = 2093,
};

// Song 1: start-up chime ("Play tune" button)
static const uint16_t kChime[][2] = {{N_C6, 120}, {N_E6, 120}, {N_G6, 120}, {N_C7, 260}, {N_REST, 80}, {N_G6, 120}, {N_C7, 400}, {0, 0}};

// Song 2: "Chess (slowed)" button.
// PLACEHOLDER - replace these notes with the real melody. Write it at normal speed:
// the "slowed" effect comes from CHESS_RATE below.
static const int BEAT = 400;  // one beat (quarter note) in ms at normal speed
static const uint16_t kChess[][2] = {
    {N_A4, BEAT},     {N_C5, BEAT},     {N_E5, BEAT},     {N_A5, BEAT * 2},
    {N_G5, BEAT},     {N_E5, BEAT},     {N_C5, BEAT},     {N_D5, BEAT * 2},
    {N_REST, BEAT / 2},
    {N_F4, BEAT},     {N_A4, BEAT},     {N_C5, BEAT},     {N_E5, BEAT * 2},
    {N_D5, BEAT},     {N_B4, BEAT},     {N_GS4, BEAT},    {N_A4, BEAT * 3},
    {0, 0}};
static const float CHESS_RATE = 0.8f;  // "slowed": 0.8 = 80 % speed and pitch lowered to match

struct Song { const uint16_t (*notes)[2]; float rate; };
static const Song kSongs[] = {{kChime, 1.0f}, {kChess, CHESS_RATE}};
static const int kSongCount = sizeof(kSongs) / sizeof(kSongs[0]);
static const uint32_t kNoteGapMs = 25;  // short silence between notes so repeated notes don't merge

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(921600);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  pcaInit();  // stops every motor first thing
  Serial.println("\n\n# Freenove 4WD Car - WiFi + USB control");

  prefs.begin("car", false);
  cfgSpeed = prefs.getInt("speed", cfgSpeed);
  cfgMinDuty = prefs.getInt("min", cfgMinDuty);
  cfgInvert = prefs.getInt("inv", 0);
  cfgSwap = prefs.getBool("swap", false);

  strip.begin();
  camOk = cameraBegin();
  if (camOk) visionBegin();
  irBegin();
  Serial.printf("# Camera: %s\n", camOk ? "OK" : "FAILED");
  Serial.printf("# PCA9685: %s\n", pcaReady() ? "OK" : "NOT FOUND (motors/servos disabled)");

  uint64_t mac = ESP.getEfuseMac();
  char ssid[32];
  snprintf(ssid, sizeof ssid, "FreenoveCar-%02X%02X", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  bool useSta = strlen(STA_SSID) > 0;
  WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(ssid, AP_PASSWORD);
  WiFi.setSleep(false);
  if (useSta) WiFi.begin(STA_SSID, STA_PASSWORD);
  MDNS.begin("freenove-car");
  MDNS.addService("http", "tcp", 80);

  startServers();
  Serial.printf("# WiFi hotspot: %s   password: %s\n", ssid, AP_PASSWORD);
  Serial.printf("# Open: http://%s   (or http://freenove-car.local)\n", WiFi.softAPIP().toString().c_str());
  Serial.println("# USB: open web/index.html in Chrome/Edge and click 'Connect USB'");
  xTaskCreatePinnedToCore(serialTask, "serial", 8192, nullptr, 1, nullptr, 0);
  tuneRequest = 1;
}

void loop() {
  uint32_t now = millis();
  static uint32_t tTrack = 0, tSonic = 0, tLight = 0, tBat = 0, toneEnd = 0, tuneNext = 0;
  static int tunePos = -1, tuneSong = 0;
  static bool tuneGap = false;
  static int siren = 0;
  static uint32_t sirenStart = 0, sirenNext = 0;

  // ---- IR ----
  uint32_t code;
  IrResult ir = irPoll(code);
  if (ir == IR_CODE) {
    sIrCode = code;
    sIrCount++;
    irDir = irDirFor(code);
    irUntil = now + 250;
  } else if (ir == IR_REPEAT && irDir) {
    irUntil = now + 250;
  }

  // ---- sensors ----
  if (now - tTrack >= 20) { tTrack = now; sTrack = trackerRead(); }
  if (now - tSonic >= (mode == MODE_AVOID ? 60u : 150u)) { tSonic = now; sDist = sonicReadCm(25000); }
  if (now - tLight >= 250) { tLight = now; sLight = readPinMv(PIN_PHOTO, 8); }
  if (now - tBat >= 1000) {
    tBat = now;
    int mv;
    float v = batteryVolts(&mv);
    sBat = (sBat < 0.5f || v < 0.5f) ? v : sBat * 0.7f + v * 0.3f;
    sBatMv = mv;
  }

  // ---- mode changes ----
  if (modeChanged) {
    modeChanged = false;
    avoidState = 0;
    if (mode == MODE_AVOID) { servoTarget[0] = 90; servoDirty = true; }  // ultrasonic looks ahead
  }

  // ---- motors ----
  int target[4];
  computeTargets(now, target);
  for (int i = 0; i < 4; i++) {
    if (target[i] != sMotor[i]) { motorSet(i, target[i]); sMotor[i] = target[i]; }
  }

  // ---- servos ----
  if (servoDirty) {
    servoDirty = false;
    servoSet(SERVO_1_CH, servoTarget[0]);
    servoSet(SERVO_2_CH, servoTarget[1]);
  }

  // ---- buzzer ----
  if (sirenRequest >= 0) {
    siren = sirenRequest;
    sirenRequest = -1;
    tunePos = -1;
    toneHz = 0;
    sirenStart = sirenNext = now;
    if (!siren) buzzerTone(0);
  }
  if (tuneRequest) {
    int s = tuneRequest - 1;
    tuneRequest = 0;
    if (s >= 0 && s < kSongCount) {
      toneHz = 0;  // a song interrupts any beep/horn/siren
      siren = 0;
      tuneSong = s; tunePos = 0; tuneGap = false; tuneNext = now;
    }
  }
  if (toneDirty) {  // beep / horn / stop also end a song or siren
    toneDirty = false;
    tunePos = -1;
    siren = 0;
    buzzerTone(toneHz);
    toneEnd = now + toneMs;
  }
  if (toneHz && (int32_t)(now - toneEnd) >= 0) { toneHz = 0; buzzerTone(0); }
  if (tunePos >= 0 && (int32_t)(now - tuneNext) >= 0) {
    const Song &song = kSongs[tuneSong];
    const uint16_t hz = song.notes[tunePos][0], len = song.notes[tunePos][1];
    if (len == 0) { buzzerTone(0); tunePos = -1; }                      // end of song
    else if (tuneGap) { buzzerTone(0); tuneGap = false; tuneNext = now + kNoteGapMs; tunePos++; }
    else {
      uint32_t ms = (uint32_t)(len / song.rate);
      buzzerTone(hz ? (uint32_t)(hz * song.rate) : 0);
      if (hz && ms > 2 * kNoteGapMs) { tuneGap = true; tuneNext = now + ms - kNoteGapMs; }
      else { tuneNext = now + ms; tunePos++; }
    }
  }

  if (siren && (int32_t)(now - sirenNext) >= 0) {  // police sirens: frequency updated every 10 ms
    const uint32_t t = now - sirenStart;
    float hz = 0;
    if (siren == 1) {         // wail: slow rise and fall, 4 s
      float ph = (t % 4000) / 4000.0f;
      hz = 650 + 850 * (ph < 0.6f ? ph / 0.6f : (1 - ph) / 0.4f);
    } else if (siren == 2) {  // yelp: fast rising sweeps
      hz = 650 + 850 * ((t % 330) / 330.0f);
    } else {                  // hi-lo: two alternating tones
      hz = (t % 1000) < 500 ? 1300 : 950;
    }
    buzzerTone((uint32_t)hz);
    sirenNext = now + 10;
  }
  sSiren = siren;

  // ---- LEDs ----
  updateLeds(now);
  visionSetContext(servoTarget[0], sDist);
  delay(2);
}
