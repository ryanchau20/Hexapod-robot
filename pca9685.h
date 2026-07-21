// Small PCA9685 servo driver. It talks over I2C with the Wire library, so no
// extra library is needed.
#pragma once
#include <Arduino.h>

class Pca9685 {
 public:
  // Start the board and set its PWM rate to PCA_PWM_HZ. Returns false if no
  // board answers at that address.
  bool begin(uint8_t addr);

  // Set one channel (0 to 15) to a pulse width in microseconds.
  void setPulseUs(uint8_t channel, uint16_t us);

 private:
  uint8_t addr_ = 0;
  void writeReg(uint8_t reg, uint8_t value);
};
