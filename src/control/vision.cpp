// Leg follower, step 1: find a person's legs in the camera image and plan a path to them.
// NOTHING HERE DRIVES THE MOTORS - the planned wheel speeds are only reported to the web page.
//
//   vision task (core 0): camera JPEG -> grayscale 160 px wide (decoded at 1/2..1/8 scale, cheap)
//                         -> HOG + linear SVM sliding window (legs_core.h) -> track one target
//                         -> bearing, rough distance, a curved path and the wheel speeds it would use
//   teaching (web page):  snapshot -> user draws a box around the legs -> samples -> train on the car
//   storage:              samples + model in LittleFS, so they survive reboots and re-flashing.
#include <Arduino.h>
#include <LittleFS.h>
#include "esp_camera.h"
#include "esp_jpg_decode.h"
#include "freertos/semphr.h"
#include "legs_core.h"
#include "vision.h"

using namespace legs;

// ---- tuning ----
static const float HFOV_DEG = 55.0f;  // horizontal field of view of the camera lens (approx.)
static const float LEG_K = 0.9f;      // distance (m) ~= LEG_K / box height (fraction of image). Rough!
static const float FOLLOW_M = 0.7f;   // distance to keep from the person (m)
static const float LAMBDA = 3e-4f;    // SVM regularisation (bigger = simpler model)
static const int MAX_SAMPLES = 3500;
static const int MAX_DETS = 6;
static const uint32_t MIN_PERIOD_MS = 120;  // analyse at most ~8 frames per second
static const int DEC_CAP = 320 * 240;       // largest decoded (down-scaled) JPEG
static const char *SAMPLES_FILE = "/legs_samples.bin";
static const char *MODEL_FILE = "/legs_model.bin";

static SemaphoreHandle_t vLock = nullptr;
static void lock() { xSemaphoreTake(vLock, portMAX_DELAY); }
static void unlock() { xSemaphoreGive(vLock); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// ---- model + training data (under vLock) ----
static volatile bool vOn = false;
static float vThr = 0.0f;
static float W[DIM];
static bool haveModel = false;
static TrainResult lastAcc = {0, 0};
static Sample *samples = nullptr;
static int nSamples = 0, nPos = 0, nNeg = 0;
static bool fsOk = false, ready = false;

// ---- buffers ----
static Work *work = nullptr;        // detection scratch (under vLock)
static uint8_t *decBuf = nullptr;   // vision task: decoded JPEG
static uint8_t *liveGray = nullptr; // vision task: 160 px grayscale
static uint8_t *snapDec = nullptr;  // snapshot: decoded JPEG (under vLock)
static Gray snapGray;               // snapshot grayscale (under vLock)
static uint8_t *snapJpg = nullptr;
static size_t snapLen = 0, snapCap = 0;
static uint32_t snapId = 0;
static bool snapLabeled = false;
static Box snapDets[MAX_DETS];
static int nSnapDets = 0;

// ---- results (under vLock) ----
static Box dets[MAX_DETS];
static int nDets = 0;
struct Track { bool on; Box b; int miss, hits; };
static Track trk = {};
static float fps = 0;
static uint32_t procMs = 0;
static volatile int ctxPan = 90;
static volatile float ctxSonic = -1;
struct Plan {
  bool valid, sonic;
  float bearing, dist;  // deg (+ = person is to the right of the car), metres
  int l, r;             // wheel speeds it WOULD use, -100..100 %
  const char *state;
  float path[10][2];    // normalised image points, car -> feet
};
static Plan plan = {};

// ======================================================================
// JPEG -> 160 px grayscale
// ======================================================================
struct DecCtx { const uint8_t *src; size_t len; uint8_t *out; int w, h; bool ok; };

static size_t jRead(void *arg, size_t index, uint8_t *buf, size_t len) {
  DecCtx *c = (DecCtx *)arg;
  if (index >= c->len) return 0;
  if (len > c->len - index) len = c->len - index;
  if (buf) memcpy(buf, c->src + index, len);
  return len;
}

static bool jWrite(void *arg, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t *data) {
  DecCtx *c = (DecCtx *)arg;
  if (!data) {  // start (x = y = 0, w x h = output size) or end
    if (x == 0 && y == 0) { c->w = w; c->h = h; c->ok = w > 0 && h > 0 && (int)w * h <= DEC_CAP; }
    return c->ok;
  }
  if (!c->ok) return false;
  for (int iy = 0; iy < h && y + iy < c->h; iy++) {
    uint8_t *o = c->out + (y + iy) * c->w;
    const uint8_t *p = data + iy * w * 3;
    for (int ix = 0; ix < w; ix++, p += 3)
      if (x + ix < c->w) o[x + ix] = (uint8_t)((p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8);
  }
  return true;
}

static bool jpegToGray(const uint8_t *jpg, size_t len, int fw, uint8_t *dec, uint8_t *outBuf, Gray &out) {
  int k = 0;  // decode at 1/2^k scale: the decoder skips most of the work
  while (k < 3 && (fw >> (k + 1)) >= BASE_W) k++;
  DecCtx c = {jpg, len, dec, 0, 0, false};
  if (esp_jpg_decode(len, (jpg_scale_t)k, jRead, jWrite, &c) != ESP_OK || !c.ok) return false;
  Gray src;
  src.w = c.w; src.h = c.h; src.p = dec;
  out.p = outBuf;
  out.w = BASE_W;
  out.h = c.h * BASE_W / c.w;
  if (out.h > MAX_BASE_H) out.h = MAX_BASE_H;
  if (out.h < WIN_H) return false;
  resample(src, 0, 0, (float)out.w / src.w, (float)out.h / src.h, false, out);
  return true;
}

// ======================================================================
// Tracking + path
// ======================================================================
static void updateTrack(const Gray &g) {
  if (!trk.on) {
    if (nDets) { trk.on = true; trk.b = dets[0]; trk.miss = 0; trk.hits = 1; }
    return;
  }
  // nearest detection of a similar size continues the track
  const float tcx = (trk.b.x + trk.b.w / 2) * g.w, tcy = (trk.b.y + trk.b.h / 2) * g.h, th = trk.b.h * g.h;
  int best = -1;
  float bestD = 1e9f;
  for (int i = 0; i < nDets; i++) {
    float dx = (dets[i].x + dets[i].w / 2) * g.w - tcx, dy = (dets[i].y + dets[i].h / 2) * g.h - tcy;
    float d = sqrtf(dx * dx + dy * dy) / th, ratio = dets[i].h / trk.b.h;
    if (d < 0.75f && ratio > 0.6f && ratio < 1.6f && d < bestD) { bestD = d; best = i; }
  }
  if (best >= 0) {
    const float a = 0.6f;  // smoothing: weight of the new detection
    const Box &d = dets[best];
    trk.b.x += a * (d.x - trk.b.x); trk.b.y += a * (d.y - trk.b.y);
    trk.b.w += a * (d.w - trk.b.w); trk.b.h += a * (d.h - trk.b.h);
    trk.b.s = d.s;
    trk.miss = 0;
    trk.hits++;
  } else if (++trk.miss > 6) {  // ~1 s without the legs: give up, lock on to the next best
    trk.on = false;
    trk.hits = 0;
  }
}

static void updatePlan(bool mirrored) {
  plan.valid = trk.on && trk.hits >= 2;  // two frames in a row before believing it
  if (!plan.valid) {
    plan.state = !haveModel ? "untrained" : trk.on ? "confirming" : "searching";
    return;
  }
  const Box &b = trk.b;
  const float fx = b.x + b.w / 2, fy = clampf(b.y + b.h, 0, 1);  // feet = bottom centre of the box
  float bi = (fx - 0.5f) * HFOV_DEG;
  if (mirrored) bi = -bi;
  plan.bearing = bi - (ctxPan - 90);  // pan > 90 = head looks left
  float d = LEG_K / fmaxf(b.h, 0.05f);
  float sc = ctxSonic;
  plan.sonic = fabsf(plan.bearing) < 12 && sc > 2 && sc < 300;  // person straight ahead: trust the sonar
  if (plan.sonic) d = sc / 100;
  plan.dist = d;
  float fwd = clampf((d - FOLLOW_M) / 1.0f, 0, 1) * 70;
  float turn = clampf(plan.bearing / 35, -1, 1) * 50;
  plan.l = (int)lrintf(clampf(fwd + turn, -100, 100));
  plan.r = (int)lrintf(clampf(fwd - turn, -100, 100));
  plan.state = d >= FOLLOW_M ? "approach" : fabsf(turn) > 8 ? "turn" : "hold";
  // curved path: leaves the car straight ahead, bends towards the feet (quadratic Bezier)
  const float p0x = 0.5f, p0y = 1.0f, p1x = 0.5f, p1y = (1.0f + fy) / 2, p2x = fx, p2y = fy;
  for (int i = 0; i < 10; i++) {
    float t = i / 9.0f, u = 1 - t;
    plan.path[i][0] = u * u * p0x + 2 * u * t * p1x + t * t * p2x;
    plan.path[i][1] = u * u * p0y + 2 * u * t * p1y + t * t * p2y;
  }
}

static void clearResults() {
  nDets = 0;
  trk = Track{};
  plan = Plan{};
  plan.state = haveModel ? "off" : "untrained";
}

static void visionTask(void *) {
  uint32_t fpsT = millis();
  int fpsN = 0;
  for (;;) {
    if (!vOn) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    const uint32_t t0 = millis();
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    Gray g;
    bool ok = fb->format == PIXFORMAT_JPEG && jpegToGray(fb->buf, fb->len, fb->width, decBuf, liveGray, g);
    esp_camera_fb_return(fb);
    if (ok) {
      const bool mirrored = esp_camera_sensor_get()->status.hmirror;
      lock();
      if (vOn) {
        nDets = haveModel ? detect(g, W, vThr, *work, dets, MAX_DETS) : 0;
        updateTrack(g);
        updatePlan(mirrored);
        procMs = millis() - t0;
      }
      unlock();
      fpsN++;
    }
    const uint32_t now = millis();
    if (now - fpsT >= 1000) { fps = fpsN * 1000.0f / (now - fpsT); fpsN = 0; fpsT = now; }
    const uint32_t el = now - t0;
    vTaskDelay(pdMS_TO_TICKS(el < MIN_PERIOD_MS ? MIN_PERIOD_MS - el : 10));
  }
}

// ======================================================================
// Storage
// ======================================================================
static void saveModel() {
  if (!fsOk) return;
  File f = LittleFS.open(MODEL_FILE, FILE_WRITE);
  if (!f) return;
  f.write((const uint8_t *)W, sizeof W);
  f.write((const uint8_t *)&vThr, sizeof vThr);
  f.write((const uint8_t *)&lastAcc, sizeof lastAcc);
  f.close();
}

static void loadAll() {
  File f = LittleFS.open(MODEL_FILE, FILE_READ);
  if (f) {
    if (f.size() == sizeof W + sizeof vThr + sizeof lastAcc) {
      f.read((uint8_t *)W, sizeof W);
      f.read((uint8_t *)&vThr, sizeof vThr);
      f.read((uint8_t *)&lastAcc, sizeof lastAcc);
      haveModel = true;
    }
    f.close();
  }
  f = LittleFS.open(SAMPLES_FILE, FILE_READ);
  if (f) {
    int n = min((int)(f.size() / sizeof(Sample)), MAX_SAMPLES);
    nSamples = f.read((uint8_t *)samples, n * sizeof(Sample)) / sizeof(Sample);
    f.close();
    for (int i = 0; i < nSamples; i++) (samples[i].y > 0 ? nPos : nNeg)++;
  }
}

static void appendSamples(const Sample *s, int n) {
  if (n > MAX_SAMPLES - nSamples) n = MAX_SAMPLES - nSamples;
  if (n <= 0) return;
  memcpy(samples + nSamples, s, n * sizeof(Sample));
  nSamples += n;
  for (int i = 0; i < n; i++) (s[i].y > 0 ? nPos : nNeg)++;
  if (!fsOk) return;
  File f = LittleFS.open(SAMPLES_FILE, FILE_APPEND);
  if (f) { f.write((const uint8_t *)s, n * sizeof(Sample)); f.close(); }
}

// ======================================================================
// Teaching
// ======================================================================
static uint32_t rngState = 1;
static float frand() {  // 0..1
  rngState ^= rngState << 13; rngState ^= rngState >> 17; rngState ^= rngState << 5;
  return (rngState >> 8) * (1.0f / 16777216.0f);
}

static Box randomWindow(const Gray &g) {  // a window the detector could produce, anywhere in the image
  const float hMin = WIN_H / SCALES[0], hMax = (float)g.h;
  float hp = hMin * powf(hMax / hMin, frand());
  Box b;
  b.h = hp / g.h;
  b.w = hp * WIN_W / WIN_H / g.w;
  b.x = frand() * fmaxf(0, 1 - b.w);
  b.y = frand() * fmaxf(0, 1 - b.h);
  b.s = 0;
  return b;
}

static const int MAX_BATCH = 18 + 30 + MAX_DETS;
static Sample batch[MAX_BATCH];
static float featTmp[FEAT];

static void addBox(const Box &b, bool mirror, int label, int &n) {
  if (n >= MAX_BATCH) return;
  boxFeatures(snapGray, b.x + b.w / 2, b.y + b.h / 2, b.h, mirror, *work, featTmp);
  quantize(featTmp, batch[n++], label);
}

// box = the legs (normalised to the snapshot), or nullptr = "no legs in this picture"
static int labelSnapshot(const Box *box) {
  int n = 0;
  Box legsBox = {0, 0, 0, 0, 0};
  if (box) {
    legsBox = fitWindowAspect(snapGray, *box);
    const float scl[] = {0.9f, 1.0f, 1.1f}, sh[] = {-0.06f, 0.0f, 0.06f};
    for (float s : scl)
      for (float d : sh)
        for (int m = 0; m < 2; m++) {
          Box v = legsBox;
          v.h *= s; v.w *= s;
          v.x = legsBox.x + legsBox.w / 2 + d * legsBox.w - v.w / 2;
          v.y = legsBox.y + legsBox.h / 2 - v.h / 2;
          addBox(v, m, +1, n);
        }
  }
  const int wantNeg = box ? 24 : 30;
  for (int tries = 0, k = 0; k < wantNeg && tries < 300; tries++) {
    Box r = randomWindow(snapGray);
    if (box && (iou(r, legsBox) > 0.2f || overlapMin(r, legsBox) > 0.5f)) continue;
    addBox(r, false, -1, n);
    k++;
  }
  for (int i = 0; i < nSnapDets; i++)  // the model's own mistakes on this picture (hard negatives)
    if (!box || iou(snapDets[i], legsBox) < 0.3f) addBox(snapDets[i], false, -1, n);
  appendSamples(batch, n);
  return n;
}

static bool takeSnapshot() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return false;
  lock();
  bool ok = fb->format == PIXFORMAT_JPEG;
  if (ok && fb->len > snapCap) {
    free(snapJpg);
    snapCap = fb->len + 8192;
    snapJpg = (uint8_t *)ps_malloc(snapCap);
    if (!snapJpg) snapCap = 0;
  }
  ok = ok && snapJpg;
  const int fw = fb->width;
  if (ok) { memcpy(snapJpg, fb->buf, fb->len); snapLen = fb->len; }
  esp_camera_fb_return(fb);
  if (ok) ok = jpegToGray(snapJpg, snapLen, fw, snapDec, snapGray.p, snapGray);
  if (ok) {
    snapId++;
    snapLabeled = false;
    // near-misses count too: anything the SVM is not yet sure about is useful as a hard negative
    nSnapDets = haveModel ? detect(snapGray, W, fminf(vThr, 0.0f) - 0.5f, *work, snapDets, MAX_DETS) : 0;
  } else {
    snapLen = 0;
  }
  unlock();
  return ok;
}

// ======================================================================
// API
// ======================================================================
#define APP(...) do { if (n < (int)len) n += snprintf(out + n, len - n, __VA_ARGS__); } while (0)

static void appendBoxes(char *out, size_t len, int &n, const Box *b, int cnt) {
  APP("[");
  for (int i = 0; i < cnt; i++)
    APP("%s[%d,%d,%d,%d,%d]", i ? "," : "", (int)lrintf(b[i].x * 1000), (int)lrintf(b[i].y * 1000),
        (int)lrintf(b[i].w * 1000), (int)lrintf(b[i].h * 1000), (int)lrintf(b[i].s * 100));
  APP("]");
}

static void statusJson(char *out, size_t len) {  // caller holds vLock
  int n = 0;
  APP("{\"ok\":true,\"on\":%d,\"model\":%d,\"pos\":%d,\"neg\":%d,\"max\":%d,\"acc\":[%d,%d],\"thr\":%d,"
      "\"fps\":%.1f,\"ms\":%u,\"snap\":%u,\"fsOk\":%d,\"det\":",
      vOn ? 1 : 0, haveModel ? 1 : 0, nPos, nNeg, MAX_SAMPLES, lastAcc.accPos, lastAcc.accNeg,
      (int)lrintf(vThr * 100), vOn ? fps : 0.0f, procMs, snapId, fsOk ? 1 : 0);
  appendBoxes(out, len, n, dets, vOn ? nDets : 0);
  if (vOn && trk.on) {
    APP(",\"tgt\":");
    appendBoxes(out, len, n, &trk.b, 1);
  }
  APP(",\"plan\":{\"state\":\"%s\"", vOn ? (plan.state ? plan.state : "searching") : "off");
  if (vOn && plan.valid) {
    APP(",\"bearing\":%.1f,\"dist\":%.2f,\"sonic\":%d,\"l\":%d,\"r\":%d,\"path\":[", plan.bearing, plan.dist,
        plan.sonic ? 1 : 0, plan.l, plan.r);
    for (int i = 0; i < 10; i++)
      APP("%s[%d,%d]", i ? "," : "", (int)lrintf(plan.path[i][0] * 1000), (int)lrintf(plan.path[i][1] * 1000));
    APP("]");
  }
  APP("}}");
}

static bool qv(const char *q, const char *key, char *buf, size_t n) {
  return q && *q && httpd_query_key_value(q, key, buf, n) == ESP_OK;
}
static bool fail(char *out, size_t len, const char *msg) {
  snprintf(out, len, "{\"ok\":false,\"error\":\"%s\"}", msg);
  return false;
}

bool cVision(const char *q, char *out, size_t len) {
  if (!ready) return fail(out, len, "vision not available (camera or memory)");
  char b[48];

  if (qv(q, "snap", b, sizeof b) && !qv(q, "pos", b, sizeof b) && !qv(q, "neg", b, sizeof b)) {
    if (!takeSnapshot()) return fail(out, len, "snapshot failed");
    lock();
    int n = 0;
    APP("{\"ok\":true,\"snap\":%u,\"det\":", snapId);
    appendBoxes(out, len, n, snapDets, nSnapDets);
    APP("}");
    unlock();
    return true;
  }

  const bool isPos = qv(q, "pos", b, sizeof b);
  if (isPos || qv(q, "neg", b, sizeof b)) {
    char sb[16];
    lock();
    if (!snapLen || !qv(q, "snap", sb, sizeof sb) || (uint32_t)atol(sb) != snapId) {
      unlock();
      return fail(out, len, "take a new snapshot first");
    }
    if (snapLabeled) { unlock(); return fail(out, len, "this snapshot is already used - take a new one"); }
    if (nSamples >= MAX_SAMPLES) { unlock(); return fail(out, len, "sample memory full - press Reset data"); }
    Box box;
    if (isPos) {
      int x, y, w, h;
      if (sscanf(b, "%d,%d,%d,%d", &x, &y, &w, &h) != 4 || w < 20 || h < 20) {
        unlock();
        return fail(out, len, "box too small");
      }
      box = {x / 1000.0f, y / 1000.0f, w / 1000.0f, h / 1000.0f, 0};
    }
    rngState ^= esp_random() | 1;
    int added = labelSnapshot(isPos ? &box : nullptr);
    snapLabeled = true;
    snprintf(out, len, "{\"ok\":true,\"added\":%d,\"pos\":%d,\"neg\":%d}", added, nPos, nNeg);
    unlock();
    return true;
  }

  if (qv(q, "train", b, sizeof b)) {
    lock();
    if (!nPos || !nNeg) { unlock(); return fail(out, len, "teach at least one picture with legs first"); }
    const uint32_t t0 = millis();
    const int steps = constrain(nSamples * 40, 20000, 120000);
    lastAcc = train(samples, nSamples, W, LAMBDA, steps, esp_random());
    haveModel = true;
    trk = Track{};
    saveModel();
    snprintf(out, len, "{\"ok\":true,\"ms\":%u,\"acc\":[%d,%d],\"pos\":%d,\"neg\":%d}", millis() - t0,
             lastAcc.accPos, lastAcc.accNeg, nPos, nNeg);
    unlock();
    return true;
  }

  if (qv(q, "reset", b, sizeof b)) {
    lock();
    nSamples = nPos = nNeg = 0;
    haveModel = false;
    lastAcc = {0, 0};
    memset(W, 0, sizeof W);
    if (fsOk) { LittleFS.remove(SAMPLES_FILE); LittleFS.remove(MODEL_FILE); }
    clearResults();
    unlock();
    strlcpy(out, "{\"ok\":true,\"reset\":1}", len);  // not the plain ok reply: USB only echoes others
    return true;
  }

  // settings (can be combined), then the status
  lock();
  if (qv(q, "thr", b, sizeof b)) { vThr = clampf(atoi(b) / 100.0f, -3, 3); saveModel(); }
  if (qv(q, "on", b, sizeof b)) {
    bool on = atoi(b) != 0;
    if (on != vOn) clearResults();
    vOn = on;
  }
  statusJson(out, len);
  unlock();
  return true;
}

esp_err_t hVisionSnap(httpd_req_t *req) {
  if (!ready) { httpd_resp_send_404(req); return ESP_FAIL; }
  lock();
  if (!snapLen) { unlock(); httpd_resp_send_404(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, (const char *)snapJpg, snapLen);
  unlock();
  return r;
}

bool visionSnapAcquire(const uint8_t **buf, size_t *len) {
  if (!ready) return false;
  lock();
  if (!snapLen) { unlock(); return false; }
  *buf = snapJpg;
  *len = snapLen;
  return true;  // still locked
}
void visionSnapRelease() { unlock(); }

void visionSetContext(int panDeg, float sonicCm) {
  ctxPan = panDeg;
  ctxSonic = sonicCm;
}

void visionBegin() {
  vLock = xSemaphoreCreateMutex();
  work = (Work *)ps_malloc(sizeof(Work));
  decBuf = (uint8_t *)ps_malloc(DEC_CAP);
  snapDec = (uint8_t *)ps_malloc(DEC_CAP);
  liveGray = (uint8_t *)ps_malloc(BASE_W * MAX_BASE_H);
  snapGray.p = (uint8_t *)ps_malloc(BASE_W * MAX_BASE_H);
  samples = (Sample *)ps_malloc(sizeof(Sample) * MAX_SAMPLES);
  if (!vLock || !work || !decBuf || !snapDec || !liveGray || !snapGray.p || !samples) {
    Serial.println("# Vision: not enough PSRAM - leg detector disabled");
    return;
  }
  fsOk = LittleFS.begin(true);  // formats the data partition on first use
  if (fsOk) loadAll();
  clearResults();
  ready = true;
  Serial.printf("# Vision: leg detector ready (%s, %d samples)%s\n", haveModel ? "trained" : "not trained",
                nSamples, fsOk ? "" : " - storage unavailable, teaching is lost on reboot");
  xTaskCreatePinnedToCore(visionTask, "vision", 12288, nullptr, 1, nullptr, 0);
}
