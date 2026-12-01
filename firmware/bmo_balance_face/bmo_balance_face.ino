// BMO self-balancing robot + 2.8" ILI9341 display.
//
// START-UP (follow the words on the screen):
//   1. "HOLD ME UP"     -> hold him upright and still (10 s)
//   2. "TILT ME BACK"   -> slowly tip him onto his back. He learns which way is back.
//   3. "HOLD ME AT BALANCE" -> hold him at his balance point, still (6 s)
//   4. Face appears     -> let go gently. He balances.
// It works out how the sensor is mounted by itself. No axis settings needed.
//
// Tune in Serial Monitor (115200), type and press Enter:
//   p60 = Kp   d2 = Kd   i40 = Ki   s1.5 = setpoint (degrees, + = leaning back)
//   ?   = show all current values
// At "GO!" it prints all the values it is using.

#include <Wire.h>
#include "I2Cdev.h"
#include <PID_v1.h>
#include "MPU6050_6Axis_MotionApps20.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

enum Mood { CALM, NERVOUS };
enum Step { HOLD_UP, TILT_BACK, BALANCE_POINT, RUN };

// ---------------- display ----------------
Adafruit_ILI9341 tft = Adafruit_ILI9341(7, 8, 4);   // CS, DC, RESET
uint16_t BG_COLOUR;
uint16_t FACE_COLOUR;
const int FACE_X = 40, FACE_Y = 40, FACE_W = 240, FACE_H = 160;

// ================= FACES =================
void thickLine(int x0, int y0, int x1, int y1, uint16_t c) {
  for (int d = -1; d <= 1; d++) {
    tft.drawLine(x0, y0 + d, x1, y1 + d, c);
    tft.drawLine(x0 + d, y0, x1 + d, y1, c);
  }
}

void drawCalmFace() {
  uint16_t white = tft.color565(255, 255, 255);
  uint16_t pink  = tft.color565(255, 150, 170);
  tft.fillRoundRect(105, 80, 36, 52, 18, FACE_COLOUR);
  tft.fillRoundRect(179, 80, 36, 52, 18, FACE_COLOUR);
  tft.fillCircle(116, 94, 6, white);  tft.fillCircle(127, 109, 3, white);
  tft.fillCircle(190, 94, 6, white);  tft.fillCircle(201, 109, 3, white);
  tft.fillRoundRect(76, 140, 30, 12, 6, pink);
  tft.fillRoundRect(214, 140, 30, 12, 6, pink);
  thickLine(146, 150, 153, 158, FACE_COLOUR);
  thickLine(153, 158, 160, 150, FACE_COLOUR);
  thickLine(160, 150, 167, 158, FACE_COLOUR);
  thickLine(167, 158, 174, 150, FACE_COLOUR);
}

void drawNervousFace() {
  uint16_t sweat = tft.color565(90, 170, 255);
  tft.fillRoundRect(105, 92, 36, 34, 14, FACE_COLOUR);
  tft.fillRoundRect(179, 92, 36, 34, 14, FACE_COLOUR);
  for (int x = 135; x < 185; x += 10)
    thickLine(x, (x / 10) % 2 ? 166 : 172, x + 10, (x / 10) % 2 ? 172 : 166, FACE_COLOUR);
  tft.fillTriangle(243, 96, 257, 96, 250, 78, sweat);
  tft.fillCircle(250, 100, 8, sweat);
}
// =========================================

void showMsg(const char* line1, const char* line2) {
  tft.fillRect(FACE_X, FACE_Y, FACE_W, FACE_H, BG_COLOUR);
  tft.setTextColor(FACE_COLOUR);
  tft.setTextSize(3);
  tft.setCursor(FACE_X + 12, FACE_Y + 45);  tft.print(line1);
  tft.setCursor(FACE_X + 12, FACE_Y + 90);  tft.print(line2);
  Serial.print(F(">>> ")); Serial.print(line1); Serial.print(' '); Serial.println(line2);
}

// ---------------- MPU / PID ----------------
MPU6050 mpu;
bool dmpReady = false;
uint8_t devStatus;
uint16_t packetSize;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;

double setpoint = 0;     // learned at start-up (degrees)
double Kp = 50;
double Kd = 3.5;
double Ki = 20;
double input, output;
// Tilt back = positive. If the wheels push him over instead of catching him, change DIRECT to REVERSE.
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

Step step = HOLD_UP;
float g0x = 0, g0y = 0, g0z = 1;   // gravity when upright
float axX = 1, axY = 0, axZ = 0;   // wheel axle direction (learned)
unsigned long balanceStart = 0;
unsigned long lastGood = 0;        // time of the last good sensor reading
int tiltCount = 0;

// forward/back tilt in degrees (0 = upright, + = back), works for any sensor mounting
float tiltAngle() {
  float cx = g0y * gravity.z - g0z * gravity.y;
  float cy = g0z * gravity.x - g0x * gravity.z;
  float cz = g0x * gravity.y - g0y * gravity.x;
  float s = axX * cx + axY * cy + axZ * cz;
  float c = g0x * gravity.x + g0y * gravity.y + g0z * gravity.z;
  return atan2(s, c) * 57.2958;
}

// ---------------- mood ----------------
const float NERVOUS_AT = 8.0;
const float CALM_AT    = 4.0;
const unsigned long MIN_FACE_TIME = 600;
Mood mood = CALM;
unsigned long lastFaceChange = 0;

void showMood(Mood m) {
  tft.fillRect(FACE_X, FACE_Y, FACE_W, FACE_H, BG_COLOUR);
  if (m == CALM) drawCalmFace(); else drawNervousFace();
  mood = m;
  lastFaceChange = millis();
}

void updateMood() {
  if (millis() - lastFaceChange < MIN_FACE_TIME) return;
  float tilt = abs(input - setpoint);
  if (mood == CALM && tilt > NERVOUS_AT) showMood(NERVOUS);
  else if (mood == NERVOUS && tilt < CALM_AT) showMood(CALM);
}

// ---------------- motors (second motor reversed in code) ----------------
const int MIN_PWM = 70;   // shaky? 50, too slow? 90
int pwm(double o) { int v = abs(o); return v < 2 ? 0 : constrain(v + MIN_PWM, 0, 255); }
void Forward() { int v = pwm(output); analogWrite(6, v); analogWrite(9, 0); analogWrite(10, 0); analogWrite(5, v); }
void Reverse() { int v = pwm(output); analogWrite(6, 0); analogWrite(9, v); analogWrite(10, v); analogWrite(5, 0); }
void Stop()    { analogWrite(6, 0); analogWrite(9, 0); analogWrite(10, 0); analogWrite(5, 0); }

// ---------------- tuning over Serial ----------------
void printValues() {
  Serial.println(F("------------------------------"));
  Serial.print(F("Kp = "));       Serial.println(Kp);
  Serial.print(F("Ki = "));       Serial.println(Ki);
  Serial.print(F("Kd = "));       Serial.println(Kd);
  Serial.print(F("setpoint = ")); Serial.println(setpoint);
  Serial.print(F("MIN_PWM = "));  Serial.println(MIN_PWM);
  Serial.println(F("------------------------------"));
}

void checkSerialTuning() {
  if (!Serial.available()) return;
  char c = Serial.read();
  float v = Serial.parseFloat();
  while (Serial.available()) Serial.read();
  if (c == '?') { printValues(); return; }
  if (c == 'p') Kp = v;
  else if (c == 'i') Ki = v;
  else if (c == 'd') Kd = v;
  else if (c == 's') setpoint = v;
  else return;
  pid.SetTunings(Kp, Ki, Kd);
  printValues();
}

// ---------------- start-up steps ----------------
void runSteps() {
  if (step == HOLD_UP) {
    g0x = gravity.x; g0y = gravity.y; g0z = gravity.z;   // keep learning "upright"
    if (millis() > 10000) {
      step = TILT_BACK;
      showMsg("TILT ME", "BACK SLOWLY");
    }
  }
  else if (step == TILT_BACK) {
    float c = g0x * gravity.x + g0y * gravity.y + g0z * gravity.z;
    float nx = g0y * gravity.z - g0z * gravity.y;        // axle = upright x tilted
    float ny = g0z * gravity.x - g0x * gravity.z;
    float nz = g0x * gravity.y - g0y * gravity.x;
    float len = sqrt(nx * nx + ny * ny + nz * nz);
    if (c < 0.9 && len > 0.3) tiltCount++;               // tilted about 25 degrees
    else tiltCount = 0;
    if (tiltCount >= 10) {                               // must stay tilted for a moment
      axX = nx / len; axY = ny / len; axZ = nz / len;
      step = BALANCE_POINT;
      balanceStart = 0;
      showMsg("HOLD ME AT", "BALANCE");
    }
  }
  else if (step == BALANCE_POINT) {
    if (abs(input) < 40) {
      if (balanceStart == 0) balanceStart = millis();
      setpoint = input;                                  // keep learning the balance point
      if (millis() - balanceStart > 6000) {
        step = RUN;
        pid.SetMode(MANUAL); output = 0; pid.SetMode(AUTOMATIC);   // start fresh
        Serial.println(F(">>> GO!"));
        printValues();
        showMood(CALM);
      }
    } else {
      balanceStart = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  pinMode(6, OUTPUT); pinMode(9, OUTPUT); pinMode(10, OUTPUT); pinMode(5, OUTPUT);
  Stop();

  tft.begin();
  tft.setRotation(1);
  BG_COLOUR   = tft.color565(150, 230, 200);
  FACE_COLOUR = tft.color565(0, 0, 0);
  tft.fillScreen(BG_COLOUR);

  // unstick the sensor if it froze during a restart
  pinMode(A5, OUTPUT);
  for (int i = 0; i < 16; i++) {
    digitalWrite(A5, LOW);  delayMicroseconds(5);
    digitalWrite(A5, HIGH); delayMicroseconds(5);
  }
  pinMode(A5, INPUT);

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);

  mpu.initialize();
  Serial.println(mpu.testConnection() ? F("MPU6050 OK") : F("MPU6050 FAILED"));

  for (int t = 0; t < 5; t++) {
    devStatus = mpu.dmpInitialize();
    if (devStatus == 0) break;
    Serial.println(F("retrying sensor..."));
    mpu.reset();
    delay(500);
    mpu.initialize();
  }

  mpu.setXGyroOffset(-479);
  mpu.setYGyroOffset(84);
  mpu.setZGyroOffset(15);
  mpu.setZAccelOffset(1638);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
    showMsg("HOLD ME UP", "AND STILL");
  } else {
    showMsg("SENSOR", "FAILED");
    Serial.print(F("DMP init failed, code ")); Serial.println(devStatus);
  }
}

// read the newest packet from the sensor, staying in step even after glitches
bool readLatest() {
  uint16_t n = mpu.getFIFOCount();
  if (n < packetSize) return false;                    // nothing new yet
  if (n % packetSize != 0 || n >= 900) {               // out of step or too full
    mpu.resetFIFO();                                   // start clean
    return false;
  }
  while (n >= packetSize) {                            // keep only the newest packet
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    n -= packetSize;
  }
  return true;
}

void loop() {
  if (!dmpReady) return;

  if (readLatest()) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    float mag = sqrt(gravity.x * gravity.x + gravity.y * gravity.y + gravity.z * gravity.z);
    if (!isnan(mag) && mag > 0.8 && mag < 1.2) {       // ignore bad readings
      lastGood = millis();
      input = tiltAngle();
      runSteps();
    }
  }

  // no good reading for a while? clear the sensor's buffer and start clean
  static unsigned long lastReset = 0;
  if (millis() - lastGood > 200 && millis() - lastReset > 200) {
    mpu.resetFIFO();
    lastReset = millis();
  }

  pid.Compute();
  if (isnan(output)) { pid.SetMode(MANUAL); output = 0; pid.SetMode(AUTOMATIC); }
  bool fresh = millis() - lastGood < 100;              // sensor still talking?

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print(input); Serial.print(F(" =>")); Serial.print(output);
    if (!fresh) Serial.print(F("   NO SENSOR DATA"));
    Serial.println();
  }

  if (step == RUN && fresh && input > setpoint - 30 && input < setpoint + 30) {
    if (output > 0) Forward();
    else if (output < 0) Reverse();
  } else {
    Stop();
  }

  // updateMood();   // OFF for now: redrawing the face freezes the wheels
  checkSerialTuning();
}
