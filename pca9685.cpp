#include "pca9685.h"
#include <Wire.h>
#include "config.h"

// Registers used on the PCA9685.
static const uint8_t REG_MODE1 = 0x00;
static const uint8_t REG_MODE2 = 0x01;
static const uint8_t REG_LED0_ON_L = 0x06;
static const uint8_t REG_PRESCALE = 0xFE;

void Pca9685::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool Pca9685::begin(uint8_t addr) {
  addr_ = addr;

  // Check that a board answers at this address.
  Wire.beginTransmission(addr_);
  if (Wire.endTransmission() != 0) {
    return false;
  }

  // The board must sleep while we set the PWM rate.
  writeReg(REG_MODE1, 0x10);

  // PWM rate = 25 MHz / (4096 * (prescale + 1)). At 50 Hz, prescale is 121.
  uint32_t denom = 4096UL * PCA_PWM_HZ;
  uint8_t prescale = (uint8_t)((25000000UL + denom / 2) / denom - 1);
  writeReg(REG_PRESCALE, prescale);

  // Use normal push-pull outputs.
  writeReg(REG_MODE2, 0x04);
  // Wake up and turn on register auto-increment.
  writeReg(REG_MODE1, 0x20);
  delay(5);
  // Restart the PWM counter.
  writeReg(REG_MODE1, 0xA0);
  return true;
}

void Pca9685::setPulseUs(uint8_t channel, uint16_t us) {
  if (channel > 15) {
    return;
  }
  if (us < SERVO_MIN_US) {
    us = SERVO_MIN_US;
  }
  if (us > SERVO_MAX_US) {
    us = SERVO_MAX_US;
  }

  // One frame is 20 ms and is split into 4096 counts.
  // Turn the pulse time into counts.
  uint16_t off = (uint16_t)(((uint32_t)us * 4096UL + 10000UL) / 20000UL);

  // The pulse starts at count 0 and ends at count off.
  uint8_t reg = (uint8_t)(REG_LED0_ON_L + 4 * channel);
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)(off >> 8));
  Wire.endTransmission();
}
