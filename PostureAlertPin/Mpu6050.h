// Minimal MPU6050 driver (ไม่ต้องติดตั้ง library เพิ่ม)
#pragma once
#include <Arduino.h>
#include <Wire.h>

struct Vec3 {
  float x, y, z;
};

class Mpu6050 {
 public:
  // คืนค่า true ถ้าพบเซนเซอร์บน I2C
  bool begin(TwoWire &wire, uint8_t addr = 0x68);
  // อ่านค่า accel (หน่วย g) และ gyro (หน่วย rad/s)
  bool read(Vec3 &accel, Vec3 &gyro);
  uint8_t whoAmI();

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  TwoWire *_wire = nullptr;
  uint8_t _addr = 0x68;
};
