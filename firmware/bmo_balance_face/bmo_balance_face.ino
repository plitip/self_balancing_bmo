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
// Your face drawings (drawn at 2x size), stored as coloured lines
const uint16_t FACE_PAL[] PROGMEM = {0x0000, 0x11C5, 0x0922, 0x5CCB, 0x8E50, 0xC718};
const uint8_t CALM_RUNS[] PROGMEM = {
  0,9,129,0,138,2,128,140,1,0,13,129,129,136,1,1,137,5,129,142,1,130,135,1,2,136,7,130,15,129,131,6,
  129,3,135,8,131,143,1,131,112,129,3,113,130,131,115,129,132,134,1,4,135,9,132,16,129,132,239,1,4,240,5,132,
  117,129,133,134,1,5,135,9,133,16,129,133,238,1,5,239,7,133,118,129,6,134,10,6,16,129,134,109,129,6,238,8,
  134,246,1,135,5,129,7,134,10,7,16,129,135,237,1,7,238,9,135,119,129,136,5,129,8,134,10,8,16,129,8,237,
  10,136,247,1,9,134,10,9,16,129,137,108,129,9,237,10,137,247,1,138,5,129,10,134,10,138,16,129,10,108,129,10,
  237,11,139,2,129,139,131,1,11,132,12,139,16,129,11,108,129,11,237,11,140,129,1,12,130,3,140,133,2,12,7,132,
  140,139,1,12,140,4,140,144,1,140,17,129,140,236,1,12,237,11,13,128,3,141,131,1,141,4,129,141,13,129,141,142,
  1,13,143,3,141,18,129,13,108,129,13,237,11,142,128,2,142,2,129,142,15,129,142,144,1,14,145,2,14,19,129,142,
  106,129,14,107,129,14,236,12,15,17,129,15,146,2,15,20,129,15,105,129,15,234,4,143,238,1,15,111,132,143,243,2,
  15,245,3,143,248,1,143,121,129,16,18,129,16,147,2,144,21,129,144,104,129,16,233,2,144,235,1,144,108,129,144,117,
  129,16,118,129,16,247,3,144,250,1,145,147,1,17,148,1,145,149,1,145,233,1,17,106,129,17,120,129,17,249,2,145,
  251,1,18,20,129,146,21,129,146,121,129,18,250,2,146,252,1,147,53,129,19,54,129,147,183,3,19,58,129,147,59,129,
  147,122,129,19,251,2,148,179,1,20,180,8,148,188,1,148,61,129,21,49,129,21,178,3,149,181,6,21,187,3,149,190,
  1,149,78,131,22,48,129,22,177,2,150,179,7,22,58,130,150,188,1,22,189,3,150,64,129,22,74,129,150,203,1,22,
  204,6,150,210,1,150,83,129,151,47,129,23,176,2,151,178,11,23,61,129,151,190,1,23,191,2,151,65,129,23,72,129,
  23,201,5,151,206,2,23,208,4,151,212,1,24,175,2,152,177,13,24,62,129,152,191,1,24,192,2,152,70,129,24,199,
  3,152,202,9,24,211,2,152,213,1,25,46,129,25,175,1,153,176,15,25,63,129,153,192,1,25,193,1,153,194,1,25,
  69,129,25,198,2,153,200,12,25,212,2,153,214,1,26,174,2,154,176,16,26,64,129,26,193,2,26,67,130,26,197,2,
  154,199,14,26,213,2,154,87,129,155,45,129,27,174,2,155,176,18,27,194,4,155,198,16,27,214,1,155,215,1,156,45,
  129,28,174,1,156,175,20,28,195,2,156,197,17,28,214,2,29,45,129,29,174,1,157,175,39,29,214,2,157,88,129,158,
  173,1,30,174,1,158,175,40,30,215,1,158,88,129,159,173,1,31,174,1,159,175,40,31,215,1,31,88,129,160,173,1,
  32,174,1,160,175,40,32,215,1,32,88,129,161,173,1,33,174,1,161,175,40,33,215,1,33,88,129,34,45,129,34,174,
  1,162,175,40,34,215,1,34,88,129,35,45,129,35,174,1,163,175,39,35,214,2,163,88,129,164,45,129,36,174,1,164,
  175,39,36,214,2,164,88,129,165,45,129,37,174,2,165,176,38,37,214,2,38,174,2,166,176,38,38,214,1,166,215,1,
  167,174,1,39,175,1,167,176,37,39,213,2,167,87,129,40,46,129,40,175,1,168,176,37,40,213,1,168,214,1,169,46,
  129,41,175,2,169,177,35,41,212,2,169,86,129,170,175,1,42,176,1,170,177,34,42,211,2,170,213,1,43,47,129,43,
  176,2,171,178,8,43,58,131,171,61,135,43,68,133,171,201,10,43,211,2,44,176,2,172,178,4,44,54,130,172,56,130,
  44,58,138,172,196,3,44,71,131,172,74,130,44,76,129,172,205,5,44,210,2,172,84,129,45,48,129,45,177,2,173,179,
  1,45,52,129,173,53,129,45,54,144,173,198,11,45,209,2,173,83,129,174,177,1,46,178,1,174,179,1,46,52,129,174,
  181,2,46,55,146,174,201,7,46,208,2,174,82,129,47,178,2,175,180,1,47,53,150,175,203,3,47,206,3,175,81,129,
  176,50,129,48,179,2,176,181,1,48,54,150,176,204,1,48,205,3,176,80,129,177,51,129,49,180,2,177,182,1,49,55,
  148,177,203,1,49,204,2,177,206,1,178,52,129,50,181,2,178,183,1,50,56,145,178,201,1,50,202,3,178,77,129,179,
  182,1,51,183,2,179,185,1,51,58,141,179,199,1,51,200,3,51,75,129,180,55,129,52,184,3,180,187,2,52,61,135,
  180,196,1,52,197,4,52,73,129,53,57,129,181,186,1,53,187,11,181,198,1,181,71,129,182,59,129,54,60,129,182,189,
  1,54,190,5,182,195,1,54,68,129,
};
const uint8_t NERVOUS_RUNS[] PROGMEM = {
  128,80,2,129,80,3,130,80,4,131,81,4,132,17,2,132,82,5,133,16,3,133,83,5,134,15,4,134,85,5,135,14,
  4,135,86,8,136,14,3,136,88,12,137,13,3,137,90,11,138,12,3,138,94,7,139,10,5,140,9,5,141,8,4,142,
  6,5,143,4,6,144,1,7,145,0,7,146,0,4,155,88,4,156,9,1,156,87,7,157,6,7,157,86,9,158,5,9,
  158,86,9,159,5,10,159,86,10,160,4,12,160,85,11,161,4,12,161,85,12,162,4,12,162,85,12,163,3,13,163,85,
  12,164,3,13,164,85,12,165,3,13,165,86,12,166,3,13,166,86,12,167,3,13,167,87,11,168,3,13,168,87,10,169,
  2,14,169,88,9,170,2,13,170,90,6,171,2,13,172,3,11,173,3,10,174,4,8,175,6,3,191,68,5,192,54,1,
  192,65,10,193,51,9,193,62,15,194,34,6,194,49,30,195,32,11,195,47,19,195,74,6,196,30,22,196,58,6,196,76,
  6,197,29,7,197,38,13,197,77,6,198,28,5,198,42,7,198,79,4,199,27,5,199,80,3,200,26,5,200,81,1,201,
  25,5,202,24,5,203,23,5,204,23,4,205,24,2,208,53,5,209,51,9,210,51,10,211,58,3,212,59,2,
};
const int CALM_W = 250, CALM_H = 110, NERVOUS_W = 202, NERVOUS_H = 170;

// A face is drawn a few lines at a time (see stepFace), so it never freezes the wheels.
struct Face { const uint8_t* runs; uint16_t n; int16_t x0, y0; };
Face calmFace    = { CALM_RUNS,    sizeof(CALM_RUNS) / 3,    (320 - CALM_W) / 2,    (240 - CALM_H) / 2 };
Face nervousFace = { NERVOUS_RUNS, sizeof(NERVOUS_RUNS) / 3, (320 - NERVOUS_W) / 2, (240 - NERVOUS_H) / 2 };

Face* shownFace = NULL;
Face* eraseF = NULL;  uint16_t eraseI = 0;
Face* drawF  = NULL;  uint16_t drawI  = 0;

void drawRun(Face* f, uint16_t i, bool erase) {
  const uint8_t* p = f->runs + i * 3;
  uint8_t a = pgm_read_byte(p), b = pgm_read_byte(p + 1), d = pgm_read_byte(p + 2);
  uint8_t y = a & 127, x = b & 127, len = d & 127;
  uint8_t c = (a >> 7) | ((b >> 7) << 1) | ((d >> 7) << 2);
  tft.fillRect(f->x0 + x * 2, f->y0 + y * 2, len * 2, 2, erase ? BG_COLOUR : pgm_read_word(&FACE_PAL[c]));
}

void startFace(Face* f) {      // rub out the old face, then draw the new one
  eraseF = shownFace; eraseI = 0;
  drawF = f;          drawI = 0;
  shownFace = f;
}

bool faceBusy() {
  return (eraseF && eraseI < eraseF->n) || (drawF && drawI < drawF->n);
}

void stepFace(uint8_t maxLines) {
  while (maxLines--) {
    if (eraseF && eraseI < eraseF->n)    drawRun(eraseF, eraseI++, true);
    else if (drawF && drawI < drawF->n)  drawRun(drawF, drawI++, false);
    else return;
  }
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
  startFace(m == CALM ? &calmFace : &nervousFace);
  mood = m;
  lastFaceChange = millis();
}

void updateMood() {
  if (faceBusy() || millis() - lastFaceChange < MIN_FACE_TIME) return;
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
        tft.fillRect(FACE_X, FACE_Y, FACE_W, FACE_H, BG_COLOUR);   // clear the message
        shownFace = NULL;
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

  if (step == RUN) updateMood();   // pick calm / nervous face
  stepFace(4);                     // draw a few lines of the face each loop
  checkSerialTuning();
}
