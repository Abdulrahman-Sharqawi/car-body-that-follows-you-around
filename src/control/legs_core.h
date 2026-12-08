// Leg detector core: HOG-style features + linear SVM (Pegasos). Plain C++, no ESP32 code.
//
// Pipeline (all on a small grayscale image, BASE_W = 160 px wide):
//   1. resample the image to a few scales (an image pyramid)
//   2. per scale: gradient orientation histograms in 8x8-pixel cells (9 bins, 0..180 deg)
//   3. normalise each cell by the gradient energy of its 3x3 neighbourhood (lighting invariance)
//   4. slide a 4x6-cell window (32x48 px) over every scale: score = w . features + bias
//   5. keep windows that score above the threshold, then non-maximum suppression
//
// The window is 2:3 (portrait), sized for "both legs of one person, floor to about the knees/hips".
// Training is done on the car: a box the user draws becomes positives (with small scale / shift /
// mirror variations) and windows elsewhere in the picture become negatives.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace legs {

constexpr int CELL = 8, BINS = 9;
constexpr int WIN_CW = 4, WIN_CH = 6;                    // window size in cells
constexpr int WIN_W = WIN_CW * CELL, WIN_H = WIN_CH * CELL;  // 32 x 48 px
constexpr int FEAT = WIN_CW * WIN_CH * BINS;              // 216 features
constexpr int DIM = FEAT + 1;                             // + bias term
constexpr int BASE_W = 160;                               // width of the analysed image
constexpr int MAX_BASE_H = 160;
constexpr float NORM_EPS = 40000.0f;  // keeps flat / noisy areas from being blown up by normalisation
constexpr float CLIP = 1.0f;

// Pyramid scales. Window height in base pixels = WIN_H / scale:
// 1.25 -> 38 px (far away, ~1/3 of a 120 px image) ... 0.41 -> 117 px (close, whole image height).
constexpr float SCALES[] = {1.25f, 1.0f, 0.8f, 0.64f, 0.512f, 0.41f};
constexpr int NSCALES = sizeof(SCALES) / sizeof(SCALES[0]);

struct Gray { int w = 0, h = 0; uint8_t *p = nullptr; };
struct Box { float x, y, w, h, s; };  // normalised 0..1 to the base image, s = SVM score
struct Sample { int8_t f[FEAT]; int8_t y; };  // features * 127, label +1 / -1

// Scratch memory, sized for the largest pyramid level (200 x 160 px -> 25 x 20 cells).
struct Work {
  static constexpr int MAXW = (int)(BASE_W * 1.25f) + 1, MAXH = (int)(MAX_BASE_H * 1.25f) + 1;
  static constexpr int MAXCELLS = (MAXW / CELL) * (MAXH / CELL);
  uint8_t img[MAXW * MAXH];
  float hist[MAXCELLS * BINS];
  float feat[MAXCELLS * BINS];
  float energy[MAXCELLS];
};

inline float iou(const Box &a, const Box &b) {
  float x0 = fmaxf(a.x, b.x), y0 = fmaxf(a.y, b.y);
  float x1 = fminf(a.x + a.w, b.x + b.w), y1 = fminf(a.y + a.h, b.y + b.h);
  if (x1 <= x0 || y1 <= y0) return 0;
  float i = (x1 - x0) * (y1 - y0);
  return i / (a.w * a.h + b.w * b.h - i);
}
// overlap relative to the smaller box (catches a small box inside a big one)
inline float overlapMin(const Box &a, const Box &b) {
  float x0 = fmaxf(a.x, b.x), y0 = fmaxf(a.y, b.y);
  float x1 = fminf(a.x + a.w, b.x + b.w), y1 = fminf(a.y + a.h, b.y + b.h);
  if (x1 <= x0 || y1 <= y0) return 0;
  return (x1 - x0) * (y1 - y0) / fminf(a.w * a.h, b.w * b.h);
}

// ---------------------------------------------------------------------------------------------
// Image resampling. dst(x, y) = src at (ox + (x + .5) / sx - .5, oy + (y + .5) / sy - .5), bilinear,
// clamped at the borders. When shrinking a lot, 4 taps are averaged to limit aliasing.
// mirror = flip left/right (used to double the positive training samples).
// ---------------------------------------------------------------------------------------------
inline float bilinear(const Gray &s, float fx, float fy) {
  if (fx < 0) fx = 0;
  if (fy < 0) fy = 0;
  if (fx > s.w - 1) fx = (float)(s.w - 1);
  if (fy > s.h - 1) fy = (float)(s.h - 1);
  int x0 = (int)fx, y0 = (int)fy;
  int x1 = x0 + 1 < s.w ? x0 + 1 : x0, y1 = y0 + 1 < s.h ? y0 + 1 : y0;
  float wx = fx - x0, wy = fy - y0;
  const uint8_t *r0 = s.p + y0 * s.w, *r1 = s.p + y1 * s.w;
  return (r0[x0] * (1 - wx) + r0[x1] * wx) * (1 - wy) + (r1[x0] * (1 - wx) + r1[x1] * wx) * wy;
}

inline void resample(const Gray &src, float ox, float oy, float sx, float sy, bool mirror, Gray &dst) {
  const float ix = 1.0f / sx, iy = 1.0f / sy;
  const bool smooth = sx < 0.75f || sy < 0.75f;
  const float dx = 0.25f * ix, dy = 0.25f * iy;
  for (int y = 0; y < dst.h; y++) {
    float fy = oy + (y + 0.5f) * iy - 0.5f;
    uint8_t *o = dst.p + y * dst.w;
    for (int x = 0; x < dst.w; x++) {
      int xs = mirror ? dst.w - 1 - x : x;
      float fx = ox + (xs + 0.5f) * ix - 0.5f;
      float v = smooth ? 0.25f * (bilinear(src, fx - dx, fy - dy) + bilinear(src, fx + dx, fy - dy) +
                                  bilinear(src, fx - dx, fy + dy) + bilinear(src, fx + dx, fy + dy))
                       : bilinear(src, fx, fy);
      o[x] = (uint8_t)(v + 0.5f);
    }
  }
}

// ---------------------------------------------------------------------------------------------
// HOG-style cell features
// ---------------------------------------------------------------------------------------------
// Unsigned gradient orientation as a bin coordinate in [0, 9). Fast atan2 (error < 0.3 deg).
inline float orientBin(float gx, float gy) {
  if (gy < 0 || (gy == 0 && gx < 0)) { gx = -gx; gy = -gy; }  // fold into 0..180 deg
  float ax = fabsf(gx), ay = gy;
  float mn = fminf(ax, ay), mx = fmaxf(ax, ay);
  float r = mn / (mx + 1e-9f);
  float t = 0.7853982f * r + 0.273f * r * (1.0f - r);  // atan(r), r in 0..1
  if (ay > ax) t = 1.5707963f - t;
  if (gx < 0) t = 3.1415927f - t;
  float b = t * (BINS / 3.1415927f);
  return b >= BINS ? 0 : b;
}

// Builds normalised cell features for an image. Returns cells in x / y through ncx / ncy.
// Layout: feat[(cy * ncx + cx) * BINS + bin]
inline void cellFeatures(const Gray &g, Work &w, int &ncx, int &ncy) {
  ncx = g.w / CELL;
  ncy = g.h / CELL;
  const int nc = ncx * ncy;
  memset(w.hist, 0, sizeof(float) * nc * BINS);
  const int xe = ncx * CELL < g.w - 1 ? ncx * CELL : g.w - 1;
  const int ye = ncy * CELL < g.h - 1 ? ncy * CELL : g.h - 1;
  for (int y = 1; y < ye; y++) {
    const uint8_t *r = g.p + y * g.w;
    float *hrow = w.hist + (y / CELL) * ncx * BINS;
    for (int x = 1; x < xe; x++) {
      float gx = (float)r[x + 1] - r[x - 1];
      float gy = (float)r[x + g.w] - r[x - g.w];
      float mag = sqrtf(gx * gx + gy * gy);
      if (mag < 1) continue;
      float b = orientBin(gx, gy);
      int b0 = (int)b;
      float f = b - b0;
      int b1 = b0 + 1 == BINS ? 0 : b0 + 1;
      float *h = hrow + (x / CELL) * BINS;
      h[b0] += mag * (1 - f);
      h[b1] += mag * f;
    }
  }
  for (int c = 0; c < nc; c++) {
    float e = 0;
    for (int b = 0; b < BINS; b++) e += w.hist[c * BINS + b] * w.hist[c * BINS + b];
    w.energy[c] = e;
  }
  for (int cy = 0; cy < ncy; cy++) {
    for (int cx = 0; cx < ncx; cx++) {
      float e = 0;
      int n = 0;
      for (int yy = cy - 1; yy <= cy + 1; yy++) {
        if (yy < 0 || yy >= ncy) continue;
        for (int xx = cx - 1; xx <= cx + 1; xx++) {
          if (xx < 0 || xx >= ncx) continue;
          e += w.energy[yy * ncx + xx];
          n++;
        }
      }
      float k = 1.0f / sqrtf(e / n + NORM_EPS);
      const float *h = w.hist + (cy * ncx + cx) * BINS;
      float *o = w.feat + (cy * ncx + cx) * BINS;
      for (int b = 0; b < BINS; b++) o[b] = fminf(h[b] * k, CLIP);
    }
  }
}

// Copies the window whose top-left cell is (cx0, cy0) into out[FEAT].
inline void windowFeatures(const Work &w, int ncx, int cx0, int cy0, float *out) {
  for (int r = 0; r < WIN_CH; r++)
    memcpy(out + r * WIN_CW * BINS, w.feat + ((cy0 + r) * ncx + cx0) * BINS, sizeof(float) * WIN_CW * BINS);
}

inline float score(const float *wts, const float *f) {
  float s = wts[FEAT];  // bias
  for (int i = 0; i < FEAT; i++) s += wts[i] * f[i];
  return s;
}

// Features of the window centred on (cx, cy) with height hN (all normalised to `base`).
// Resamples a patch with a one-cell margin, so cell normalisation sees the same neighbourhood
// it would see during detection.
inline void boxFeatures(const Gray &base, float cx, float cy, float hN, bool mirror, Work &w, float *out) {
  const float s = WIN_H / (hN * base.h);  // base px -> window px
  Gray patch;
  patch.w = WIN_W + 2 * CELL;
  patch.h = WIN_H + 2 * CELL;
  patch.p = w.img;
  float ox = cx * base.w - (patch.w * 0.5f) / s;
  float oy = cy * base.h - (patch.h * 0.5f) / s;
  resample(base, ox, oy, s, s, mirror, patch);
  int ncx, ncy;
  cellFeatures(patch, w, ncx, ncy);
  windowFeatures(w, ncx, 1, 1, out);
}

// Normalised box with the window's 2:3 pixel aspect around the user's box (grows, never shrinks).
inline Box fitWindowAspect(const Gray &base, Box b) {
  float wp = b.w * base.w, hp = b.h * base.h;
  float h = fmaxf(hp, wp * WIN_H / WIN_W);
  float cx = b.x + b.w / 2, cy = b.y + b.h / 2;
  Box o;
  o.h = h / base.h;
  o.w = h * WIN_W / WIN_H / base.w;
  o.x = cx - o.w / 2;
  o.y = cy - o.h / 2;
  o.s = 0;
  return o;
}

// ---------------------------------------------------------------------------------------------
// Detection: sliding window over the pyramid + non-maximum suppression. Returns boxes, best first.
// ---------------------------------------------------------------------------------------------
inline int detect(const Gray &base, const float *wts, float thr, Work &w, Box *out, int maxOut) {
  constexpr int MAXC = 96;
  Box cand[MAXC];
  int nc = 0;
  float f[FEAT];
  for (int si = 0; si < NSCALES; si++) {
    Gray lv;
    lv.w = (int)(base.w * SCALES[si] + 0.5f);
    lv.h = (int)(base.h * SCALES[si] + 0.5f);
    if (lv.w < WIN_W || lv.h < WIN_H || lv.w > Work::MAXW || lv.h > Work::MAXH) continue;
    lv.p = w.img;
    const float sx = (float)lv.w / base.w, sy = (float)lv.h / base.h;
    resample(base, 0, 0, sx, sy, false, lv);
    int ncx, ncy;
    cellFeatures(lv, w, ncx, ncy);
    for (int cy = 0; cy + WIN_CH <= ncy; cy++) {
      for (int cx = 0; cx + WIN_CW <= ncx; cx++) {
        windowFeatures(w, ncx, cx, cy, f);
        float s = score(wts, f);
        if (s < thr) continue;
        Box b = {(float)cx * CELL / lv.w, (float)cy * CELL / lv.h, (float)WIN_W / lv.w, (float)WIN_H / lv.h, s};
        if (nc < MAXC) { cand[nc++] = b; continue; }
        int lo = 0;  // full: replace the weakest
        for (int i = 1; i < MAXC; i++) if (cand[i].s < cand[lo].s) lo = i;
        if (s > cand[lo].s) cand[lo] = b;
      }
    }
  }
  // sort by score (insertion sort, nc <= 96)
  for (int i = 1; i < nc; i++) {
    Box t = cand[i];
    int j = i - 1;
    while (j >= 0 && cand[j].s < t.s) { cand[j + 1] = cand[j]; j--; }
    cand[j + 1] = t;
  }
  int n = 0;
  for (int i = 0; i < nc && n < maxOut; i++) {
    bool keep = true;
    for (int k = 0; k < n && keep; k++)
      if (iou(cand[i], out[k]) > 0.3f || overlapMin(cand[i], out[k]) > 0.7f) keep = false;
    if (keep) out[n++] = cand[i];
  }
  return n;
}

// ---------------------------------------------------------------------------------------------
// Linear SVM training: Pegasos (stochastic sub-gradient on the hinge loss), classes sampled 50/50.
// Uses w_t = u / (t - 1) so each step costs one dot product. Result averaged over the second half.
// ---------------------------------------------------------------------------------------------
struct TrainResult { int accPos, accNeg; };  // training accuracy, percent

inline TrainResult train(const Sample *S, int n, float *wts, float lambda, int steps, uint32_t seed) {
  static float u[DIM], avg[DIM], x[DIM];
  memset(u, 0, sizeof u);
  memset(avg, 0, sizeof avg);
  int *pos = (int *)malloc(sizeof(int) * n), *neg = (int *)malloc(sizeof(int) * n);
  int np = 0, nn = 0;
  for (int i = 0; i < n; i++) (S[i].y > 0 ? pos[np++] : neg[nn++]) = i;
  uint32_t r = seed ? seed : 1;
  auto rnd = [&r]() { r ^= r << 13; r ^= r >> 17; r ^= r << 5; return r; };
  int avgN = 0;
  for (int t = 1; t <= steps; t++) {
    bool p = np && (!nn || (rnd() & 1));
    const Sample &s = S[p ? pos[rnd() % np] : neg[rnd() % nn]];
    for (int j = 0; j < FEAT; j++) x[j] = s.f[j] * (1.0f / 127);
    x[FEAT] = 1;
    float y = s.y > 0 ? 1.0f : -1.0f;
    float dot = 0;
    if (t > 1) {
      for (int j = 0; j < DIM; j++) dot += u[j] * x[j];
      dot /= (t - 1);
    }
    if (y * dot < 1) {
      const float k = y / lambda;
      for (int j = 0; j < DIM; j++) u[j] += k * x[j];
    }
    if (t > steps / 2 && (t & 7) == 0) {  // average w_{t+1} = u / t
      const float k = 1.0f / t;
      for (int j = 0; j < DIM; j++) avg[j] += u[j] * k;
      avgN++;
    }
  }
  for (int j = 0; j < DIM; j++) wts[j] = avgN ? avg[j] / avgN : u[j] / steps;

  int okP = 0, okN = 0;
  float f[FEAT];
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < FEAT; j++) f[j] = S[i].f[j] * (1.0f / 127);
    float sc = score(wts, f);
    if (S[i].y > 0 && sc > 0) okP++;
    if (S[i].y < 0 && sc <= 0) okN++;
  }
  TrainResult res = {np ? okP * 100 / np : 0, nn ? okN * 100 / nn : 0};
  free(pos);
  free(neg);
  return res;
}

inline void quantize(const float *f, Sample &s, int label) {
  for (int i = 0; i < FEAT; i++) {
    int q = (int)lrintf(f[i] * 127);
    s.f[i] = (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q);
  }
  s.y = label > 0 ? 1 : -1;
}

}  // namespace legs
