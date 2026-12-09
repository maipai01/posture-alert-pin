// =====================================================================
//  เที่ยงตรง Posture Alert Pin — การตั้งค่าฮาร์ดแวร์และค่าเริ่มต้น
// =====================================================================
#pragma once

// ---------------- ขา (ESP32-C3 Super Mini) ----------------
// หลีกเลี่ยง GPIO2/8/9 (strapping pins) สำหรับอุปกรณ์ภายนอก
#define PIN_I2C_SDA      6     // MPU6050 SDA
#define PIN_I2C_SCL      7     // MPU6050 SCL
#define PIN_MOTOR        4     // Vibration motor module: ขา IN
#define PIN_BUTTON       9     // ปุ่ม BOOT บนบอร์ด (active LOW)
#define PIN_LED          8     // LED สีฟ้าบนบอร์ด (active LOW)
#define LED_ACTIVE_LOW   1

// ---------------- ค่าเริ่มต้น (แก้ไขผ่าน BLE/Serial ได้ และถูกบันทึกลงหน่วยความจำ) ----------------
#define DEFAULT_THRESHOLD_DEG   15.0f   // มุมเอียงที่ถือว่า "เอียง" (องศา)
#define DEFAULT_HOLD_SEC        30      // ต้องเอียงค้างนานกี่วินาทีจึงสั่นเตือน
#define DEFAULT_MODE            0       // 0 = เอียงซ้าย-ขวาเท่านั้น, 1 = ทุกทิศทาง
// แกนของ MPU ที่ชี้ไปด้านข้างลำตัวผู้ใช้: 0=X, 1=Y, 2=Z
// ในกล่องจริง GY-521 ถูกติดให้แกน X ชี้ออกหน้าอก (ก้ม-เงย) จึงใช้ Y
// ถ้า Y บังเอิญเป็นแนวดิ่ง (ขนานกับ up) โค้ดจะเลื่อนไปใช้ Z ให้เอง
#define DEFAULT_SIDE_AXIS       1

#define HYSTERESIS_DEG          3.0f    // ต้องกลับมาน้อยกว่า threshold - ค่านี้ จึงถือว่ากลับมาตรง
#define CORRECT_CONFIRM_MS      1500    // ต้องตรงต่อเนื่องนานเท่านี้ก่อนหยุดเตือน (กันสั่นๆ หยุดๆ)

// ---------------- จังหวะการสั่น ----------------
// ขา IN ถูกสั่ง HIGH เต็มที่อยู่แล้ว ความแรงจริงขึ้นกับแรงดันที่ VCC ของโมดูลมอเตอร์
// สั่นนานขึ้นต่อจังหวะ (มอเตอร์หมุนถึงรอบเต็ม) เพื่อให้รู้สึกชัดขึ้น
#define ALERT_ON_MS             800
#define ALERT_OFF_MS            300

// ---------------- ปุ่ม ----------------
#define LONG_PRESS_MS           2000    // กดค้าง = calibrate ท่าตรง
#define PAUSE_MINUTES           10      // กดสั้น = หยุดเตือนชั่วคราว (เช่น ตอนนอนพัก)

// ---------------- เซนเซอร์ / ฟิลเตอร์ ----------------
#define SAMPLE_HZ               50
#define ACCEL_BLEND             0.02f   // complementary filter: น้ำหนักของ accelerometer ต่อรอบ
#define CALIBRATE_MS            2000    // เวลาเก็บค่าตอน calibrate (ต้องอยู่นิ่ง)

// ---------------- BLE ----------------
#define BLE_DEVICE_NAME         "PosturePin"
#define BLE_SERVICE_UUID        "6e400001-7a1e-4b8e-9c3a-5054504e0001"
#define BLE_STATUS_UUID         "6e400002-7a1e-4b8e-9c3a-5054504e0001"  // read/notify "lat,fwd,state,sec"
#define BLE_COMMAND_UUID        "6e400003-7a1e-4b8e-9c3a-5054504e0001"  // write (ข้อความคำสั่ง)
#define BLE_CONFIG_UUID         "6e400004-7a1e-4b8e-9c3a-5054504e0001"  // read (JSON การตั้งค่า)
#define STATUS_PERIOD_MS        500
