/*
  ==========================================================
   DIGITAL INCLINOMETER  v2
   ESP32 DevKit + GY-87 (MPU6050 + BMP180) + 1.3" I2C OLED
  ==========================================================
  Libraries to install (Library Manager):
    1. U8g2                    (by olikraus)
    2. Adafruit BMP085 Library (by Adafruit)  -> click "Install all" for the extras
  Wire.h is already built into the ESP32 board package.

  BUTTONS (one leg to the GPIO pin, other leg to GND)
    GPIO25  MODE   -> changes screen
    GPIO26  RECAL  -> sets angles, yaw, speed and altitude to 0
                      (keep the device still while it calibrates, ~2 seconds)

  SCREENS
    1  Roll, Yaw, Pitch
    2  Ball (bubble) level
    3  Bar levels (horizontal bar = roll, vertical bar = pitch)
    4  Speed and altitude

  FILTERS (Kalman)
    - Roll and pitch : gyro predicts, accelerometer corrects, gyro drift is learned
    - Speed          : acceleration is integrated, speed is forced to 0 when the sensor is still
    - Altitude       : smooths the noisy pressure reading from the BMP180
*/

#include <Wire.h>
#include <U8g2lib.h>
#include <Adafruit_BMP085.h>   // also works for the BMP180

// ---------------- PINS ----------------
#define SDA_PIN    21
#define SCL_PIN    22
#define BTN_MODE   25
#define BTN_RECAL  26
#define MPU_ADDR   0x68

// ---------------- OLED ----------------
// Most 1.3 inch OLEDs use the SH1106 chip.
// If the picture is shifted, use the SSD1306 line instead.
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

Adafruit_BMP085 bmp;
bool bmpOk = false;

// =========================================================
//                  KALMAN FILTER CLASSES
// =========================================================

// Angle filter: 2 states (angle and gyro bias)
class AngleKalman {
  public:
    float Q_angle = 0.001;   // trust in the gyro angle (smaller = smoother)
    float Q_bias = 0.003;    // how fast the gyro drift can change
    float R_measure = 0.1;   // noise of the accelerometer (bigger = smoother)
    float angle = 0, bias = 0;
    float P00 = 0, P01 = 0, P10 = 0, P11 = 0;

    void setAngle(float a) {
      angle = a;
      bias = 0;
      P00 = 0; P01 = 0; P10 = 0; P11 = 0;
    }

    float update(float measuredAngle, float gyroRate, float dt) {
      // 1. predict using the gyro
      float rate = gyroRate - bias;
      angle += dt * rate;
      P00 += dt * (dt * P11 - P01 - P10 + Q_angle);
      P01 -= dt * P11;
      P10 -= dt * P11;
      P11 += Q_bias * dt;

      // 2. correct using the accelerometer angle
      float S = P00 + R_measure;
      float K0 = P00 / S;
      float K1 = P10 / S;
      float y = measuredAngle - angle;
      angle += K0 * y;
      bias  += K1 * y;

      float p00 = P00;
      float p01 = P01;
      P00 -= K0 * p00;
      P01 -= K0 * p01;
      P10 -= K1 * p00;
      P11 -= K1 * p01;
      return angle;
    }
};

// Simple 1-value filter (used for speed and altitude)
class SimpleKalman {
  public:
    float x = 0;      // estimate
    float P = 1;      // uncertainty
    float Q = 0.01;   // process noise (how much the real value can change per step)
    float R = 0.5;    // measurement noise (bigger = smoother)

    void predict(float change) {
      x += change;
      P += Q;
    }
    float update(float measurement) {
      float K = P / (P + R);
      x += K * (measurement - x);
      P *= (1.0 - K);
      return x;
    }
};

AngleKalman kRoll, kPitch;
SimpleKalman kVx, kVy, kAlt;

// ---------------- VARIABLES ----------------
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float rollNow = 0, pitchNow = 0;       // filtered angles (before zeroing)
float zeroRoll = 0, zeroPitch = 0;     // set by RECAL
float yaw = 0;

float shownRoll = 0, shownPitch = 0, shownYaw = 0;   // values drawn on screen

float speedMS = 0;                     // speed in m/s
bool  still = false;
unsigned long stillSince = 0;

float refPressure = 101325;            // pressure at RECAL = 0 m
float altitude = 0;                    // metres relative to RECAL
float tempC = 0;

int mode = 0;                          // 0..3

unsigned long lastImuMicros = 0;
unsigned long lastBaroMs = 0;
unsigned long lastTempMs = 0;
unsigned long lastScreenMs = 0;

const int btnPins[2] = {BTN_MODE, BTN_RECAL};
bool btnLast[2] = {HIGH, HIGH};
unsigned long btnTime[2] = {0, 0};

// =========================================================
//                     MPU6050 FUNCTIONS
// =========================================================
void mpuWrite(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool mpuBegin() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;

  mpuWrite(0x6B, 0x01);   // wake up, use gyro clock (more stable than the internal one)
  mpuWrite(0x6A, 0x00);   // MPU I2C master OFF
  mpuWrite(0x37, 0x02);   // BYPASS ON: lets the ESP32 talk directly to the BMP180
  mpuWrite(0x1A, 0x04);   // hardware low-pass filter 21 Hz (removes vibration noise)
  mpuWrite(0x1B, 0x00);   // gyro  +-250 deg/s
  mpuWrite(0x1C, 0x00);   // accel +-2 g
  delay(100);
  return true;
}

// accel in g, gyro in deg/s
bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  Wire.requestFrom(MPU_ADDR, 14);
  if (Wire.available() < 14) return false;

  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    byte high = Wire.read();
    byte low  = Wire.read();
    raw[i] = (int16_t)((high << 8) | low);
  }
  ax = raw[0] / 16384.0;
  ay = raw[1] / 16384.0;
  az = raw[2] / 16384.0;
  gx = raw[4] / 131.0;
  gy = raw[5] / 131.0;
  gz = raw[6] / 131.0;
  return true;
}

float accelRoll(float ay, float az) {
  return atan2(ay, az) * RAD_TO_DEG;
}
float accelPitch(float ax, float ay, float az) {
  return atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
}

// =========================================================
//                     HELPER FUNCTIONS
// =========================================================
void showMessage(const char *line1, const char *line2) {
  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB10_tf);
  oled.drawStr(0, 25, line1);
  oled.drawStr(0, 50, line2);
  oled.sendBuffer();
}

// Only change the shown value if it moved more than "band".
// This stops the last digit from flickering when the sensor is still.
float steady(float newValue, float oldValue, float band) {
  if (fabs(newValue - oldValue) < band) return oldValue;
  return newValue;
}

void formatDeg(float v, char *text) {
  sprintf(text, "%.1f\xC2\xB0", v);
}

// Keep the device still. Sets everything to zero.
void calibrate() {
  showMessage("Calibrating...", "Keep still");
  delay(500);

  float sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  int n = 0;
  float ax, ay, az, gx, gy, gz;

  for (int i = 0; i < 400; i++) {
    if (mpuRead(ax, ay, az, gx, gy, gz)) {
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      n++;
    }
    delay(3);
  }
  if (n == 0) return;   // sensor did not answer, keep old values

  gyroBiasX = sgx / n;
  gyroBiasY = sgy / n;
  gyroBiasZ = sgz / n;

  float r = accelRoll(say / n, saz / n);
  float p = accelPitch(sax / n, say / n, saz / n);
  kRoll.setAngle(r);
  kPitch.setAngle(p);
  rollNow = r;
  pitchNow = p;
  zeroRoll = r;       // this position becomes 0 degrees
  zeroPitch = p;
  yaw = 0;
  shownRoll = 0; shownPitch = 0; shownYaw = 0;

  // speed back to zero
  kVx.x = 0; kVx.P = 0.01;
  kVy.x = 0; kVy.P = 0.01;
  speedMS = 0;
  still = false;

  // altitude: this place becomes 0 m
  if (bmpOk) {
    float sum = 0;
    int count = 0;
    for (int i = 0; i < 10; i++) {
      long p2 = bmp.readPressure();
      if (p2 > 30000) { sum += p2; count++; }
    }
    if (count > 0) refPressure = sum / count;
  }
  kAlt.x = 0;
  kAlt.P = 1;
  altitude = 0;

  lastImuMicros = micros();
}

bool buttonPressed(int i) {
  bool state = digitalRead(btnPins[i]);
  if (state != btnLast[i] && millis() - btnTime[i] > 50) {   // 50 ms debounce
    btnTime[i] = millis();
    btnLast[i] = state;
    if (state == LOW) return true;
  }
  return false;
}

// =========================================================
//                     SENSOR UPDATES
// =========================================================
void updateIMU(float dt) {
  float ax, ay, az, gx, gy, gz;
  if (!mpuRead(ax, ay, az, gx, gy, gz)) return;   // bad read: skip this sample

  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;

  // ----- roll and pitch with Kalman filter -----
  rollNow  = kRoll.update(accelRoll(ay, az), gx, dt);
  pitchNow = kPitch.update(accelPitch(ax, ay, az), gy, dt);

  // ----- yaw: gyro only (no compass), so it drifts slowly -----
  if (fabs(gz) > 0.2) {          // ignore tiny noise
    yaw += gz * dt;
    if (yaw > 180) yaw -= 360;
    if (yaw < -180) yaw += 360;
  }

  // ----- linear acceleration (gravity removed), in m/s2 -----
  float rollRad  = rollNow * DEG_TO_RAD;
  float pitchRad = pitchNow * DEG_TO_RAD;
  float linAx = (ax + sin(pitchRad)) * 9.80665;
  float linAy = (ay - sin(rollRad) * cos(pitchRad)) * 9.80665;
  if (fabs(linAx) < 0.12) linAx = 0;   // noise gate (about 0.012 g)
  if (fabs(linAy) < 0.12) linAy = 0;

  // ----- is the sensor sitting still? -----
  float aMag = sqrt(ax * ax + ay * ay + az * az);
  float gMag = sqrt(gx * gx + gy * gy + gz * gz);
  bool quiet = (fabs(aMag - 1.0) < 0.03) && (gMag < 2.0);
  if (quiet) {
    if (!still) { still = true; stillSince = millis(); }
  } else {
    still = false;
  }
  bool zeroSpeedNow = still && (millis() - stillSince > 300);

  // ----- speed Kalman filter -----
  kVx.predict(linAx * dt);
  kVy.predict(linAy * dt);
  if (zeroSpeedNow) {          // "we are not moving" correction
    kVx.update(0);
    kVy.update(0);
  }
  speedMS = sqrt(kVx.x * kVx.x + kVy.x * kVy.x);
}

void updateBaro() {
  if (!bmpOk) return;
  long p = bmp.readPressure();           // in Pascal
  if (p < 30000 || p > 110000) return;   // ignore nonsense readings

  float altRaw = 44330.0 * (1.0 - pow((float)p / refPressure, 0.1903));
  kAlt.predict(0);
  altitude = kAlt.update(altRaw);
}

// =========================================================
//                        SCREENS
// =========================================================
void drawStatusBar(const char *title, bool level) {
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 8, title);
  if (level) oled.drawStr(62, 8, "LEVEL");
  char m[8];
  sprintf(m, "%d/4", mode + 1);
  oled.drawStr(104, 8, m);
  oled.drawHLine(0, 11, 128);
}

void drawScreen() {
  char text[20];
  float r = shownRoll;
  float p = shownPitch;
  bool isLevel = (fabs(r) < 0.5) && (fabs(p) < 0.5);

  oled.clearBuffer();

  if (mode == 0) {                                   // ----- roll, yaw, pitch -----
    drawStatusBar("ANGLES", false);
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 27, "ROLL");
    oled.drawStr(0, 43, "YAW");
    oled.drawStr(0, 59, "PITCH");
    oled.setFont(u8g2_font_helvB10_tf);
    formatDeg(r, text);          oled.drawUTF8(48, 28, text);
    formatDeg(shownYaw, text);   oled.drawUTF8(48, 44, text);
    formatDeg(p, text);          oled.drawUTF8(48, 60, text);
  }
  else if (mode == 1) {                              // ----- ball level -----
    drawStatusBar("BALL", isLevel);
    int cx = 32, cy = 38, radius = 25;
    oled.drawCircle(cx, cy, radius);
    oled.drawCircle(cx, cy, 6);
    oled.drawHLine(cx - radius, cy, radius * 2);
    oled.drawVLine(cx, cy - radius, radius * 2);
    // ball moves up to 20 degrees, then stays at the edge
    // (if it moves the wrong way for you, change the + / - below)
    int bx = (int)(constrain(r, -20, 20) / 20.0 * (radius - 5));
    int by = (int)(constrain(p, -20, 20) / 20.0 * (radius - 5));
    oled.drawDisc(cx + bx, cy - by, 4);

    oled.setFont(u8g2_font_helvB10_tf);
    oled.drawStr(66, 30, "R");
    oled.drawStr(66, 54, "P");
    formatDeg(r, text);  oled.drawUTF8(78, 30, text);
    formatDeg(p, text);  oled.drawUTF8(78, 54, text);
  }
  else if (mode == 2) {                              // ----- bar levels -----
    drawStatusBar("BARS", isLevel);
    // horizontal bar = roll
    oled.drawRFrame(6, 50, 84, 12, 5);
    oled.drawVLine(43, 52, 8);
    oled.drawVLine(53, 52, 8);
    int bx = 48 + (int)(constrain(r, -15, 15) / 15.0 * 36);
    oled.drawDisc(bx, 56, 4);
    // vertical bar = pitch
    oled.drawRFrame(104, 16, 12, 46, 5);
    oled.drawHLine(106, 34, 8);
    oled.drawHLine(106, 44, 8);
    int by = 39 - (int)(constrain(p, -15, 15) / 15.0 * 18);
    oled.drawDisc(110, by, 4);

    oled.setFont(u8g2_font_helvB10_tf);
    sprintf(text, "R %.1f\xC2\xB0", r);  oled.drawUTF8(6, 28, text);
    sprintf(text, "P %.1f\xC2\xB0", p);  oled.drawUTF8(6, 44, text);
  }
  else {                                             // ----- speed and altitude -----
    drawStatusBar("SPEED/ALT", false);
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 34, "SPD");
    oled.drawStr(0, 58, "ALT");
    oled.setFont(u8g2_font_helvB14_tf);
    sprintf(text, "%.1f km/h", speedMS * 3.6);
    oled.drawStr(26, 35, text);
    if (bmpOk) sprintf(text, "%+.1f m", altitude);
    else       sprintf(text, "no BMP180");
    oled.drawStr(26, 59, text);
  }

  oled.sendBuffer();
}

// =========================================================
//                          SETUP
// =========================================================
void setup() {
  Serial.begin(115200);

  pinMode(BTN_MODE, INPUT_PULLUP);
  pinMode(BTN_RECAL, INPUT_PULLUP);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  oled.begin();

  if (!mpuBegin()) {
    showMessage("MPU6050 not", "found! Check wires");
    Serial.println("MPU6050 not found. Check SDA/SCL/VCC/GND.");
    while (true) delay(100);
  }

  bmpOk = bmp.begin(BMP085_HIGHRES);     // needs bypass mode (done in mpuBegin)
  Wire.setClock(400000);
  if (!bmpOk) Serial.println("BMP180 not found. Altitude will not work.");

  // Filter tuning (see notes if the values still move too much)
  kRoll.R_measure = 0.1;
  kPitch.R_measure = 0.1;
  kVx.Q = 0.001; kVx.R = 0.01;
  kVy.Q = 0.001; kVy.R = 0.01;
  kAlt.Q = 0.01; kAlt.R = 0.5;

  calibrate();
}

// =========================================================
//                          LOOP
// =========================================================
void loop() {
  // ----- 1. IMU at up to 200 times per second -----
  unsigned long nowUs = micros();
  if (nowUs - lastImuMicros >= 5000) {
    float dt = (nowUs - lastImuMicros) / 1000000.0;
    lastImuMicros = nowUs;
    if (dt > 0.1) dt = 0.1;              // safety after a long pause
    updateIMU(dt);
  }

  // ----- 2. barometer 10 times per second -----
  if (millis() - lastBaroMs >= 100) {
    lastBaroMs = millis();
    updateBaro();
  }
  if (bmpOk && millis() - lastTempMs >= 2000) {
    lastTempMs = millis();
    tempC = bmp.readTemperature();
  }

  // ----- 3. buttons -----
  if (buttonPressed(0)) {                // MODE
    mode = (mode + 1) % 4;
  }
  if (buttonPressed(1)) {                // RECAL
    calibrate();
  }

  // ----- 4. screen 10 times per second -----
  if (millis() - lastScreenMs >= 100) {
    lastScreenMs = millis();

    shownRoll  = steady(rollNow - zeroRoll, shownRoll, 0.05);
    shownPitch = steady(pitchNow - zeroPitch, shownPitch, 0.05);
    shownYaw   = steady(yaw, shownYaw, 0.1);

    drawScreen();

    // Open Tools > Serial Plotter to see these as graphs
    Serial.print("Roll:");  Serial.print(shownRoll, 1);
    Serial.print(",Pitch:"); Serial.print(shownPitch, 1);
    Serial.print(",Yaw:");   Serial.print(shownYaw, 1);
    Serial.print(",Speed_kmh:"); Serial.print(speedMS * 3.6, 1);
    Serial.print(",Alt_m:");     Serial.println(altitude, 2);
  }
}
