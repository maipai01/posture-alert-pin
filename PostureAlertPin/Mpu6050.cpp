#include "Mpu6050.h"

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_WHO_AM_I = 0x75;

constexpr float ACCEL_LSB_PER_G = 16384.0f;  // ±2 g
constexpr float GYRO_LSB_PER_DPS = 131.0f;   // ±250 °/s
constexpr float DEG2RAD = 0.01745329252f;
}  // namespace

bool Mpu6050::writeReg(uint8_t reg, uint8_t val) {
  _wire->beginTransmission(_addr);
  _wire->write(reg);
  _wire->write(val);
  return _wire->endTransmission() == 0;
}

uint8_t Mpu6050::whoAmI() {
  _wire->beginTransmission(_addr);
  _wire->write(REG_WHO_AM_I);
  if (_wire->endTransmission(false) != 0) return 0;
  if (_wire->requestFrom(_addr, (uint8_t)1) != 1) return 0;
  return _wire->read();
}

bool Mpu6050::begin(TwoWire &wire, uint8_t addr) {
  _wire = &wire;
  _addr = addr;
  if (!writeReg(REG_PWR_MGMT_1, 0x80)) return false;  // reset
  delay(100);
  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;  // ตื่น, ใช้ clock จาก gyro X
  delay(10);
  writeReg(REG_CONFIG, 0x03);        // DLPF ~44 Hz
  writeReg(REG_SMPLRT_DIV, 19);      // 1 kHz / (1+19) = 50 Hz
  writeReg(REG_GYRO_CONFIG, 0x00);   // ±250 °/s
  writeReg(REG_ACCEL_CONFIG, 0x00);  // ±2 g
  return true;
}

bool Mpu6050::read(Vec3 &accel, Vec3 &gyro) {
  _wire->beginTransmission(_addr);
  _wire->write(REG_ACCEL_XOUT_H);
  if (_wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(_addr, (uint8_t)14) != 14) return false;

  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    raw[i] = (int16_t)((_wire->read() << 8) | _wire->read());
  }
  accel = {raw[0] / ACCEL_LSB_PER_G, raw[1] / ACCEL_LSB_PER_G, raw[2] / ACCEL_LSB_PER_G};
  // raw[3] = อุณหภูมิ (ไม่ได้ใช้)
  gyro = {raw[4] / GYRO_LSB_PER_DPS * DEG2RAD, raw[5] / GYRO_LSB_PER_DPS * DEG2RAD,
          raw[6] / GYRO_LSB_PER_DPS * DEG2RAD};
  return true;
}
