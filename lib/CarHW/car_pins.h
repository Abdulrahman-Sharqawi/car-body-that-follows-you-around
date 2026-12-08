// Freenove 4WD Car Kit for ESP32 (FNK0053) - pin / address map
// Source: github.com/Freenove/Freenove_4WD_Car_Kit_for_ESP32 (master), sketch headers.
#pragma once

// ---------- Shared I2C bus (PCA9685, PCF8574, emotion matrix) ----------
#define PIN_I2C_SDA        13
#define PIN_I2C_SCL        14

#define PCA9685_ADDR       0x5F   // 16-ch PWM: motors + servos
#define PCA9685_ALLCALL    0x70   // PCA9685 power-on "all call" address (also answers scans)
#define PCF8574_ADDR       0x20   // line-tracking sensor (3 bits)
#define MATRIX_ADDR        0x71   // VK16K33 (HT16K33 compatible) LED "emotion" matrix

// ---------- PCA9685 channels ----------
#define SERVO_1_CH         0      // pan
#define SERVO_2_CH         1      // tilt (Freenove limits it to 80..180 deg)
// Motor N: {IN1, IN2}. +speed -> IN1 = PWM, IN2 = 0
#define M1_IN1 15
#define M1_IN2 14
#define M2_IN1 9
#define M2_IN2 8
#define M3_IN1 12
#define M3_IN2 13
#define M4_IN1 10
#define M4_IN2 11

// ---------- Direct GPIOs ----------
#define PIN_BUZZER         2      // passive buzzer, driven by LEDC tone
#define PIN_BATTERY        32     // ADC1, battery divider (x4 in newest Freenove code)
#define PIN_WS2812         32     // 12x WS2812 GRB (Freenove header also says 32 - verified at runtime)
#define WS2812_COUNT       12
#define PIN_PHOTO          33     // photoresistor, ADC1
#define PIN_SONIC_TRIG     12
#define PIN_SONIC_ECHO     15
#define PIN_IR_RECV        0      // IR receiver (NEC), boot strap pin - idle HIGH

// ---------- Camera (OV2640 on ESP32-WROVER) ----------
#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   21
#define CAM_PIN_SIOD   26
#define CAM_PIN_SIOC   27
#define CAM_PIN_D7     35
#define CAM_PIN_D6     34
#define CAM_PIN_D5     39
#define CAM_PIN_D4     36
#define CAM_PIN_D3     19
#define CAM_PIN_D2     18
#define CAM_PIN_D1     5
#define CAM_PIN_D0     4
#define CAM_PIN_VSYNC  25
#define CAM_PIN_HREF   23
#define CAM_PIN_PCLK   22

// ---------- Battery ----------
#define BATTERY_COEFF      4.0f   // V_batt = V_pin * 4  (2x 18650 => 6.0 .. 8.4 V)
