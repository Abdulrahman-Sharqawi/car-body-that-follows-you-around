#pragma once
// The car always creates its own hotspot:
//   SSID  FreenoveCar-XXXX   (XXXX = end of the MAC address)
//   pass  AP_PASSWORD below
//   page  http://192.168.4.1
#define AP_PASSWORD "freenove"   // 8+ characters

// Optional: ALSO join your home / lab WiFi (leave STA_SSID empty to disable).
// The address it gets is printed on the serial monitor, and http://freenove-car.local works too.
#define STA_SSID     ""
#define STA_PASSWORD ""
