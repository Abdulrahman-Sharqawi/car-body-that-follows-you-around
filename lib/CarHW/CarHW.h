// Low-level drivers for the Freenove 4WD Car Kit for ESP32 (FNK0053).
// No third-party libraries: PCA9685 / PCF8574 / VK16K33 are driven with raw I2C.
#pragma once
#include <Arduino.h>
#include "car_pins.h"

namespace car {

// ---- I2C (call Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL) first) ----
bool i2cPresent(uint8_t addr);
bool i2cWrite(uint8_t addr, const uint8_t *data, size_t n);
int  i2cReadReg(uint8_t addr, uint8_t reg);

// ---- PCA9685: motors + servos ----
bool pcaInit();                 // 50 Hz, all outputs off. true if the chip answered and verified
bool pcaReady();
void pcaSetPWM(uint8_t ch, uint16_t on, uint16_t off);
void pcaDuty(uint8_t ch, int v);  // 0..4095
void motorSet(int i, int speed);  // motor 0..3, speed -4095..4095 (+ = IN1 driven)
void motorsStop();
void servoSet(uint8_t ch, int angle);  // ch 0 pan 0..180, ch 1 tilt 80..180

// ---- Sensors ----
int   trackerRead();                         // bits: 0 = left, 1 = middle, 2 = right. -1 on error
float sonicReadCm(uint32_t timeoutUs = 25000);  // -1 = no echo

struct AdcProbe { int mv, mvMin, mvMax, mvPullUp, mvPullDown; bool driven; };
int      adcAvg(int pin, int n, int *mn = nullptr, int *mx = nullptr);
AdcProbe adcProbe(int pin);          // reading + "is something driving this pin" check
int      readPinMv(int pin, int n);  // detaches the pin from other peripherals, then reads mV
float    batteryVolts(int *pinMv = nullptr);
int      batteryPercent(float volts);  // 2S Li-ion, 6.4 V = 0 %, 8.4 V = 100 %

// ---- Buzzer (LEDC channel 4 / timer 2, camera uses timer 1) ----
void buzzerTone(uint32_t hz);  // 0 = silent

// ---- IR receiver, NEC protocol ----
enum IrResult { IR_NONE, IR_CODE, IR_REPEAT, IR_UNKNOWN };
void     irBegin();
void     irEnd();
IrResult irPoll(uint32_t &code);  // call often; returns a result once a frame has ended

// ---- VK16K33 LED matrix (optional module) ----
bool matrixBegin();
bool matrixShow(const uint8_t rows16[16]);

}  // namespace car
