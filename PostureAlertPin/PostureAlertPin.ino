// =====================================================================
//  เที่ยงตรง POSTURE ALERT PIN
//  อุปกรณ์ช่วยเพิ่ม postural awareness สำหรับผู้ป่วย stroke ที่มีอาการ lateropulsion
//
//  การทำงาน:
//    1. MPU6050 วัดทิศของแรงโน้มถ่วงเทียบกับ "ท่าตรง" ที่ calibrate ไว้ของผู้ใช้แต่ละคน
//    2. ถ้าเอียงซ้าย/ขวาเกินมุมที่ตั้งไว้ ต่อเนื่องนานกว่า HOLD วินาที -> สั่นเตือน
//    3. เมื่อผู้ใช้ปรับกลับมาตรง -> หยุดสั่น
//
//  ฮาร์ดแวร์: ESP32-C3 Super Mini, MPU6050 (GY-521), Vibration motor module,
//             โมดูลชาร์จแบต + ถ่าน 18650
//
//  ปุ่ม BOOT (บนบอร์ด):
//    - กดค้าง 2 วินาที  = calibrate ท่าตรง (ให้ผู้ใช้นั่ง/ยืนตรงนิ่งๆ)
//    - กดสั้น           = หยุดเตือนชั่วคราว 10 นาที / กดอีกครั้งเพื่อกลับมาเตือน
//
//  คำสั่ง (ผ่าน Serial 115200 หรือ BLE): ดู README.md
// =====================================================================

#include <Arduino.h>

// เช็กเวอร์ชันก่อน include BLE.h (BLE.h มีเฉพาะใน core 4.x)
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 4
#error "ต้องใช้ ESP32 Arduino core เวอร์ชัน 4.0 ขึ้นไป (Tools > Board > Boards Manager > esp32 > Update)"
#endif

#include <Wire.h>
#include <Preferences.h>
#include <BLE.h>
#include <math.h>

#include "config.h"
#include "Mpu6050.h"

// ---------------------------------------------------------------------
// Types & globals
// ---------------------------------------------------------------------
enum State : uint8_t { ST_UPRIGHT = 0, ST_LEANING = 1, ST_ALERT = 2, ST_PAUSED = 3, ST_NOCAL = 4 };
static const char *STATE_NAMES[] = {"upright", "leaning", "alert", "paused", "not_calibrated"};

struct Settings {
  float thresholdDeg;
  uint16_t holdSec;
  uint8_t mode;      // 0 = lateral only, 1 = any direction
  uint8_t sideAxis;  // 0=X 1=Y 2=Z
  bool calibrated;
  Vec3 up;           // gravity direction (unit) when user is upright
  Vec3 gyroBias;     // rad/s
};

static Settings cfg;
static Preferences prefs;
static Mpu6050 imu;
static bool imuOk = false;

static Vec3 gEst = {0, 0, 1};  // estimated gravity direction (unit, sensor frame)
static Vec3 sideAx, fwdAx;     // body axes derived from cfg.up and cfg.sideAxis

static float latDeg = 0, fwdDeg = 0, tiltDeg = 0;
static State state = ST_NOCAL;
static uint32_t leanStartMs = 0;
static uint32_t correctStartMs = 0;
static uint32_t pauseUntilMs = 0;
static uint32_t alertCount = 0;
static bool serialLog = true;

// BLE
static BLECharacteristic chLive;
static BLECharacteristic chConfig;
static bool bleReady = false;
static QueueHandle_t cmdQueue;
struct CmdMsg { char text[64]; };

// ---------------------------------------------------------------------
// Vector helpers
// ---------------------------------------------------------------------
static inline float dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline Vec3 scale(const Vec3 &a, float s) { return {a.x * s, a.y * s, a.z * s}; }
static inline Vec3 add(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline float norm(const Vec3 &a) { return sqrtf(dot(a, a)); }
static inline Vec3 normalize(const Vec3 &a) {
  float n = norm(a);
  return n > 1e-6f ? scale(a, 1.0f / n) : Vec3{0, 0, 1};
}
static Vec3 unitAxis(uint8_t i) {
  return i == 0 ? Vec3{1, 0, 0} : (i == 1 ? Vec3{0, 1, 0} : Vec3{0, 0, 1});
}
static const float RAD2DEG = 57.2957795f;

// ---------------------------------------------------------------------
// Motor & LED
// ---------------------------------------------------------------------
static void motor(bool on) { digitalWrite(PIN_MOTOR, on ? HIGH : LOW); }
static void led(bool on) { digitalWrite(PIN_LED, (on ^ LED_ACTIVE_LOW) ? HIGH : LOW); }

// สั่นสั้นๆ n ครั้ง (ใช้เป็นสัญญาณตอบรับ, blocking)
static void buzz(int times, int onMs = 120, int offMs = 120) {
  for (int i = 0; i < times; i++) {
    motor(true);
    led(true);
    delay(onMs);
    motor(false);
    led(false);
    if (i < times - 1) delay(offMs);
  }
}

// ---------------------------------------------------------------------
// Settings storage (NVS)
// ---------------------------------------------------------------------
static void loadDefaults() {
  cfg.thresholdDeg = DEFAULT_THRESHOLD_DEG;
  cfg.holdSec = DEFAULT_HOLD_SEC;
  cfg.mode = DEFAULT_MODE;
  cfg.sideAxis = DEFAULT_SIDE_AXIS;
  cfg.calibrated = false;
  cfg.up = {0, 0, 1};
  cfg.gyroBias = {0, 0, 0};
}

static void saveSettings() {
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
}

static void loadSettings() {
  loadDefaults();
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) {
    prefs.getBytes("cfg", &cfg, sizeof(cfg));
  }
  // เครื่องที่เคยบันทึกค่าไว้ก่อนเปลี่ยนแกนเริ่มต้น: ย้ายไปใช้แกนใหม่ครั้งเดียว (ค่า calibrate ยังอยู่)
  if (prefs.getUChar("axisv", 0) < 1) {
    cfg.sideAxis = DEFAULT_SIDE_AXIS;
    prefs.putUChar("axisv", 1);
    saveSettings();
  }
}

// สร้างแกน "ด้านข้าง" และ "ด้านหน้า" ของลำตัวจากทิศ up ที่ calibrate ไว้
static void updateBodyAxes() {
  Vec3 up = cfg.up;
  for (uint8_t k = 0; k < 3; k++) {
    Vec3 a = unitAxis((cfg.sideAxis + k) % 3);
    Vec3 s = add(a, scale(up, -dot(a, up)));  // ตัดส่วนที่ขนานกับ up ออก
    if (norm(s) > 0.5f) {                     // แกนที่เลือกต้องไม่ขนานกับแนวดิ่ง
      sideAx = normalize(s);
      fwdAx = cross(up, sideAx);
      return;
    }
  }
}

// ---------------------------------------------------------------------
// Status reporting
// ---------------------------------------------------------------------
static uint32_t leanSeconds() {
  if (state == ST_LEANING || state == ST_ALERT) return (millis() - leanStartMs) / 1000;
  return 0;
}

static uint32_t pauseSecondsLeft() {
  if (state != ST_PAUSED) return 0;
  return (int32_t)(pauseUntilMs - millis()) > 0 ? (pauseUntilMs - millis()) / 1000 : 0;
}

static String configJson() {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"th\":%.1f,\"hold\":%u,\"mode\":\"%s\",\"axis\":\"%c\",\"cal\":%d,\"alerts\":%lu,\"imu\":%d}",
           cfg.thresholdDeg, cfg.holdSec, cfg.mode ? "all" : "lat", "xyz"[cfg.sideAxis],
           cfg.calibrated ? 1 : 0, (unsigned long)alertCount, imuOk ? 1 : 0);
  return String(buf);
}

// ข้อความสั้น (<20 byte) สำหรับ BLE notify: "lat,fwd,state,leanSec"
static String liveCsv() {
  char buf[32];
  snprintf(buf, sizeof(buf), "%d,%d,%d,%lu", (int)lroundf(latDeg), (int)lroundf(fwdDeg), (int)state,
           (unsigned long)(state == ST_PAUSED ? pauseSecondsLeft() : leanSeconds()));
  return String(buf);
}

static void publishConfig() {
  if (bleReady) chConfig.setValue(configJson());
}

static void printStatus() {
  Serial.printf("lat=%6.1f fwd=%6.1f tilt=%5.1f state=%-14s lean=%lus th=%.1f hold=%u alerts=%lu\n",
                latDeg, fwdDeg, tiltDeg, STATE_NAMES[state], (unsigned long)leanSeconds(),
                cfg.thresholdDeg, cfg.holdSec, (unsigned long)alertCount);
}

// ---------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------
// ผู้ใช้ต้องอยู่ในท่าตรงและนิ่ง ระหว่างเก็บค่า CALIBRATE_MS
static bool calibrate() {
  if (!imuOk) {
    Serial.println("[cal] IMU not found");
    buzz(3, 400, 200);
    return false;
  }
  Serial.println("[cal] keep still in upright posture...");
  buzz(1, 300);
  delay(500);

  Vec3 aSum = {0, 0, 0}, gSum = {0, 0, 0};
  float gyroAbsMax = 0;
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < CALIBRATE_MS) {
    Vec3 a, g;
    if (imu.read(a, g)) {
      aSum = add(aSum, a);
      gSum = add(gSum, g);
      gyroAbsMax = max(gyroAbsMax, norm(g));
      n++;
    }
    led((millis() / 100) % 2);
    delay(1000 / SAMPLE_HZ);
  }
  led(false);

  if (n < 10) {
    Serial.println("[cal] failed: no samples");
    buzz(3, 400, 200);
    return false;
  }
  Vec3 aMean = scale(aSum, 1.0f / n);
  float aMag = norm(aMean);
  // gyro ไม่ควรหมุนเกิน ~15°/s ระหว่าง calibrate และ |a| ควรใกล้ 1 g
  if (gyroAbsMax > 0.26f || aMag < 0.8f || aMag > 1.2f) {
    Serial.printf("[cal] failed: moving too much (gyroMax=%.2f rad/s, |a|=%.2f g)\n", gyroAbsMax, aMag);
    buzz(3, 400, 200);
    return false;
  }

  cfg.up = normalize(aMean);
  cfg.gyroBias = scale(gSum, 1.0f / n);
  cfg.calibrated = true;
  saveSettings();
  updateBodyAxes();
  gEst = cfg.up;
  state = ST_UPRIGHT;
  motor(false);
  publishConfig();
  Serial.printf("[cal] OK up=(%.3f, %.3f, %.3f)\n", cfg.up.x, cfg.up.y, cfg.up.z);
  buzz(2);
  return true;
}

// ---------------------------------------------------------------------
// Pause
// ---------------------------------------------------------------------
static void setPause(uint32_t minutes) {
  motor(false);
  if (minutes == 0) {
    pauseUntilMs = 0;
    state = cfg.calibrated ? ST_UPRIGHT : ST_NOCAL;
    Serial.println("[pause] resumed");
    buzz(2);
  } else {
    pauseUntilMs = millis() + minutes * 60000UL;
    state = ST_PAUSED;
    Serial.printf("[pause] paused for %lu min\n", (unsigned long)minutes);
    buzz(1, 600);
  }
}

// ---------------------------------------------------------------------
// Commands (Serial & BLE)
// ---------------------------------------------------------------------
static void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.isEmpty()) return;

  String key = cmd, val = "";
  int eq = cmd.indexOf('=');
  if (eq >= 0) {
    key = cmd.substring(0, eq);
    val = cmd.substring(eq + 1);
    key.trim();
    val.trim();
  }

  bool changed = false;
  if (key == "cal") {
    calibrate();
  } else if (key == "th" && val.length()) {
    cfg.thresholdDeg = constrain(val.toFloat(), 1.0f, 99.0f);
    changed = true;
  } else if (key == "hold" && val.length()) {
    cfg.holdSec = constrain(val.toInt(), 1, 600);
    changed = true;
  } else if (key == "mode") {
    cfg.mode = (val == "all" || val == "1") ? 1 : 0;
    changed = true;
  } else if (key == "axis" && val.length()) {
    char c = val[0];
    cfg.sideAxis = (c == 'y' || c == '1') ? 1 : (c == 'z' || c == '2') ? 2 : 0;
    updateBodyAxes();
    changed = true;
  } else if (key == "pause") {
    setPause(val.length() ? val.toInt() : PAUSE_MINUTES);
  } else if (key == "resume") {
    setPause(0);
  } else if (key == "test") {
    buzz(1, 1000);
  } else if (key == "log") {
    serialLog = (val != "0");
  } else if (key == "status") {
    printStatus();
    Serial.println(configJson());
  } else if (key == "clearalerts") {
    alertCount = 0;
    publishConfig();
    Serial.println(configJson());
  } else if (key == "reset") {
    loadDefaults();
    changed = true;
    state = ST_NOCAL;
    motor(false);
  } else {
    Serial.println("commands: cal | th=<deg> | hold=<sec> | mode=lat|all | axis=x|y|z | "
                   "pause[=<min>] | resume | test | log=0|1 | status | clearalerts | reset");
    return;
  }

  if (changed) {
    saveSettings();
    publishConfig();
    Serial.println(configJson());
  }
}

static void setupBle() {
  BTStatus st = BLE.begin(BLE_DEVICE_NAME);
  if (!st) {
    Serial.printf("BLE init failed (%s)\n", st.toString());
    return;
  }
  BLEServer server = BLE.createServer();
  server.onDisconnect([](BLEServer, const BLEConnInfo &, uint8_t) { BLE.startAdvertising(); });

  const BLEUUID svcUuid(BLE_SERVICE_UUID);
  BLEService svc = server.createService(svcUuid);

  chLive = svc.createCharacteristic(BLEUUID(BLE_STATUS_UUID), BLEProperty::Read | BLEProperty::Notify,
                                    BLEPermission::ReadOpen);
  chConfig = svc.createCharacteristic(BLEUUID(BLE_CONFIG_UUID), BLEProperty::Read, BLEPermission::ReadOpen);

  BLECharacteristic chCmd = svc.createCharacteristic(
      BLEUUID(BLE_COMMAND_UUID), BLEProperty::Write | BLEProperty::WriteNR, BLEPermission::WriteOpen);
  chCmd.onWrite([](BLECharacteristic &c, const BLEConnInfo &) {
    CmdMsg msg = {};
    strncpy(msg.text, c.getStringValue().c_str(), sizeof(msg.text) - 1);
    xQueueSend(cmdQueue, &msg, 0);  // ประมวลผลใน loop() เพื่อไม่ block BLE stack
  });

  st = server.start();
  if (!st) {
    Serial.printf("BLE server start failed (%s)\n", st.toString());
    return;
  }
  BLEAdvertising adv = BLE.getAdvertising();
  adv.addServiceUUID(svcUuid);
  adv.start();
  bleReady = true;
  publishConfig();
  Serial.println("BLE advertising as " BLE_DEVICE_NAME);
}

// ---------------------------------------------------------------------
// Button
// ---------------------------------------------------------------------
static void pollButton() {
  static bool wasDown = false;
  static bool longFired = false;
  static uint32_t downMs = 0;
  bool down = digitalRead(PIN_BUTTON) == LOW;
  uint32_t now = millis();

  if (down && !wasDown) {
    downMs = now;
    longFired = false;
  } else if (down && !longFired && now - downMs >= LONG_PRESS_MS) {
    longFired = true;
    calibrate();
  } else if (!down && wasDown && !longFired && now - downMs > 50) {
    setPause(state == ST_PAUSED ? 0 : PAUSE_MINUTES);
  }
  wasDown = down;
}

// ---------------------------------------------------------------------
// Sensor fusion + posture logic
// ---------------------------------------------------------------------
static void updateOrientation(const Vec3 &a, const Vec3 &gRaw, float dt) {
  Vec3 w = add(gRaw, scale(cfg.gyroBias, -1));
  // gyro: เวกเตอร์คงที่ในโลกจะหมุนสวนทางกับตัวเครื่อง  dg/dt = g x w
  gEst = normalize(add(gEst, scale(cross(gEst, w), dt)));
  // accelerometer: ใช้แก้ drift เฉพาะตอนไม่มีการเร่งมาก (|a| ใกล้ 1 g)
  float aMag = norm(a);
  if (aMag > 0.7f && aMag < 1.3f) {
    gEst = normalize(add(scale(gEst, 1.0f - ACCEL_BLEND), scale(a, ACCEL_BLEND / aMag)));
  }

  float u = dot(gEst, cfg.up);
  float s = dot(gEst, sideAx);
  float f = dot(gEst, fwdAx);
  // มุมเอียงข้างวัดเทียบกับระนาบ up-fwd (ไม่ใช่เทียบกับ up อย่างเดียว)
  // เดิมใช้ atan2(s, u): ตอนก้ม/เงยมาก u เข้าใกล้ 0 มุมข้างเลยพุ่งสูงทั้งที่ตัวไม่ได้เอียง
  latDeg = atan2f(s, sqrtf(u * u + f * f)) * RAD2DEG;
  fwdDeg = atan2f(f, sqrtf(u * u + s * s)) * RAD2DEG;
  tiltDeg = acosf(constrain(u, -1.0f, 1.0f)) * RAD2DEG;
}

static void updatePosture() {
  uint32_t now = millis();

  if (state == ST_PAUSED) {
    if ((int32_t)(pauseUntilMs - now) <= 0) setPause(0);
    return;
  }
  if (!cfg.calibrated) {
    state = ST_NOCAL;
    return;
  }

  float metric = cfg.mode ? tiltDeg : fabsf(latDeg);
  bool over = metric >= cfg.thresholdDeg;
  // threshold ต่ำ (1–5°) ใช้ hysteresis ครึ่งหนึ่งของ threshold ไม่งั้นค่ากลับมาตรงจะติดลบและเตือนไม่หยุด
  bool clearlyBack = metric < cfg.thresholdDeg - min(HYSTERESIS_DEG, cfg.thresholdDeg * 0.5f);

  switch (state) {
    case ST_NOCAL:
    case ST_UPRIGHT:
      state = ST_UPRIGHT;
      if (over) {
        state = ST_LEANING;
        leanStartMs = now;
      }
      break;

    case ST_LEANING:
      if (clearlyBack) {
        state = ST_UPRIGHT;
      } else if (now - leanStartMs >= cfg.holdSec * 1000UL) {
        state = ST_ALERT;
        correctStartMs = 0;
        alertCount++;
        publishConfig();
        Serial.println("[alert] leaning too long -> vibrate");
      }
      break;

    case ST_ALERT:
      if (clearlyBack) {
        if (correctStartMs == 0) correctStartMs = now;
        if (now - correctStartMs >= CORRECT_CONFIRM_MS) {
          state = ST_UPRIGHT;
          motor(false);
          led(false);
          Serial.println("[alert] posture corrected -> stop");
        }
      } else {
        correctStartMs = 0;
      }
      break;

    default:
      break;
  }

  // จังหวะการสั่นเตือน (non-blocking)
  if (state == ST_ALERT) {
    bool on = ((now - leanStartMs) % (ALERT_ON_MS + ALERT_OFF_MS)) < ALERT_ON_MS;
    motor(on && correctStartMs == 0);
    led(on);
  } else {
    motor(false);
    // LED: กะพริบสั้นๆ ทุก 3 วินาทีเมื่อทำงานปกติ, ติดค้างเมื่อยังไม่ได้ calibrate
    led(state == ST_NOCAL ? true : (now % 3000) < 30);
  }
}

// ---------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------
void setup() {
  pinMode(PIN_MOTOR, OUTPUT);
  motor(false);
  pinMode(PIN_LED, OUTPUT);
  led(false);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Thiang Trong Posture Alert Pin ===");

  cmdQueue = xQueueCreate(4, sizeof(CmdMsg));
  prefs.begin("posture", false);
  loadSettings();
  updateBodyAxes();
  gEst = cfg.up;

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  imuOk = imu.begin(Wire);
  if (imuOk) {
    Serial.printf("MPU6050 OK (WHO_AM_I=0x%02X)\n", imu.whoAmI());
  } else {
    Serial.println("MPU6050 NOT FOUND - check SDA/SCL wiring");
  }

  setupBle();
  Serial.println(configJson());

  if (!imuOk) {
    buzz(3, 400, 200);
  } else if (!cfg.calibrated) {
    // ครั้งแรกที่ใช้งาน: รอ 3 วินาทีให้ผู้ใช้อยู่ในท่าตรง แล้ว calibrate อัตโนมัติ
    Serial.println("No calibration saved: auto-calibrating in 3 s, sit/stand upright");
    buzz(1);
    delay(3000);
    calibrate();
  } else {
    state = ST_UPRIGHT;
    buzz(1);
  }
}

void loop() {
  static uint32_t lastSampleUs = micros();
  static uint32_t lastStatusMs = 0;

  // คำสั่งจาก Serial
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));
  // คำสั่งจาก BLE
  CmdMsg msg;
  while (xQueueReceive(cmdQueue, &msg, 0) == pdTRUE) handleCommand(String(msg.text));

  pollButton();

  uint32_t nowUs = micros();
  if (nowUs - lastSampleUs >= 1000000UL / SAMPLE_HZ) {
    float dt = (nowUs - lastSampleUs) * 1e-6f;
    lastSampleUs = nowUs;
    Vec3 a, g;
    if (imuOk && imu.read(a, g)) {
      updateOrientation(a, g, dt);
    }
    updatePosture();
  }

  uint32_t now = millis();
  if (now - lastStatusMs >= STATUS_PERIOD_MS) {
    lastStatusMs = now;
    if (serialLog) printStatus();
    if (bleReady) {
      chLive.setValue(liveCsv());
      if (chLive.getSubscribedCount() > 0) chLive.notify();
    }
  }

  delay(1);
}
