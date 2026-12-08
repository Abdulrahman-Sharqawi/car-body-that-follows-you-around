// Leg detector + target tracking + path planning (no driving yet). See vision.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_http_server.h"

void visionBegin();                                   // after the camera is up
void visionSetContext(int panDeg, float sonicCm);     // called from loop(): head angle + ultrasonic
bool cVision(const char *q, char *out, size_t len);   // GET /api/vision  (status + commands)
esp_err_t hVisionSnap(httpd_req_t *req);              // GET /vision/snap.jpg  (the teaching snapshot)

// Teaching snapshot for the USB transport. Returns false if there is none.
// The buffer stays valid until visionSnapRelease().
bool visionSnapAcquire(const uint8_t **buf, size_t *len);
void visionSnapRelease();
