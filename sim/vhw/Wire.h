// Virtual I2C (TwoWire) - transactions go to the device models on the virtual bus.
#pragma once
#include "Arduino.h"

class TwoWire {
 public:
  bool begin(int sda = -1, int scl = -1, uint32_t frequency = 0);
  void setClock(uint32_t frequency);
  void beginTransmission(uint8_t address);
  void beginTransmission(int address) { beginTransmission((uint8_t)address); }
  size_t write(uint8_t data);
  size_t write(const uint8_t* data, size_t n);
  uint8_t endTransmission(bool sendStop = true);
  uint8_t requestFrom(uint8_t address, uint8_t quantity, bool sendStop = true);
  uint8_t requestFrom(int address, int quantity) { return requestFrom((uint8_t)address, (uint8_t)quantity, true); }
  int available();
  int read();
  void setTimeOut(uint16_t) {}

 private:
  uint8_t tx_addr_ = 0;
  uint8_t tx_buf_[64];
  size_t tx_len_ = 0;
  uint8_t rx_buf_[64];
  size_t rx_len_ = 0, rx_pos_ = 0;
};
extern TwoWire Wire;
