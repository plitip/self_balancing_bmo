// Self-balancing robot + 2.8" ILI9341 display that switches between a CALM and a NERVOUS face.
// Libraries (Arduino IDE > Tools > Manage Libraries): "Adafruit ILI9341" and "Adafruit GFX".
//
// WIRING CHANGES FROM YOUR OLD CODE
//   Motor wire that was on pin 11 -> pin 5 (pin 11 is now the display's MOSI).
//   Display (through a level shifter): CS 7, DC 8, RESET 4, MOSI 11, SCK 13, VCC 5V, GND, LED 5V.
//   MPU-6050 unchanged: SDA A4, SCL A5, INT pin 2.

#include "I2Cdev.h"
#include <PID_v1.h>
#include "MPU6050_6Axis_MotionApps20.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// ---------------- display ----------------
#define TFT_CS   7
#define TFT_DC   8
#define TFT_RST  4
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

// Screen is 320 wide x 240 tall in landscape. (0,0) is the top-left corner.
// Colours: pick any with tft.color565(red, green, blue), each 0-255.
uint16_t BG_COLOUR;      // background, set in setup(). Match your printed screen colour.
uint16_t FACE_COLOUR;    // colour for eyes / mouth, set in setup()

// Area that gets wiped before each face is drawn. Smaller = faster redraw.
// Keep your whole face inside this box.
const int FACE_X = 40, FACE_Y = 40, FACE_W = 240, FACE_H = 160;

// ================= DRAW YOUR FACES HERE =================
// Useful drawing commands (x, y = position, r = radius, w/h = width/height):
//   tft.fillCircle(x, y, r, FACE_COLOUR);              solid dot
//   tft.fillRect(x, y, w, h, FACE_COLOUR);              solid rectangle
//   tft.fillRoundRect(x, y, w, h, corner, FACE_COLOUR); rounded rectangle
//   tft.drawLine(x1, y1, x2, y2, FACE_COLOUR);          thin line (repeat 1 px lower for thicker)
//   tft.fillTriangle(x1, y1, x2, y2, x3, y3, FACE_COLOUR);
//   tft.drawCircleHelper / fillCircleHelper             quarter circles, handy for curves
// Tip: sketch your face on graph paper 320 squares wide x 240 tall and read off the numbers.

// 3-pixel-thick line
void thickLine(int x0, int y0, int x1, int y1, uint16_t c) {
  for (int d = -1; d <= 1; d++) {
    tft.drawLine(x0, y0 + d, x1, y1 + d, c);
    tft.drawLine(x0 + d, y0, x1 + d, y1, c);
  }
}

void drawCalmFace() {
  uint16_t white = tft.color565(255, 255, 255);
  uint16_t pink  = tft.color565(255, 150, 170);
  // tall rounded eyes with shine
  tft.fillRoundRect(105, 80, 36, 52, 18, FACE_COLOUR);
  tft.fillRoundRect(179, 80, 36, 52, 18, FACE_COLOUR);
  tft.fillCircle(116, 94, 6, white);  tft.fillCircle(127, 109, 3, white);
  tft.fillCircle(190, 94, 6, white);  tft.fillCircle(201, 109, 3, white);
  // blush
  tft.fillRoundRect(76, 140, 30, 12, 6, pink);
  tft.fillRoundRect(214, 140, 30, 12, 6, pink);
  // little "w" mouth
  thickLine(146, 150, 153, 158, FACE_COLOUR);
  thickLine(153, 158, 160, 150, FACE_COLOUR);
  thickLine(160, 150, 167, 158, FACE_COLOUR);
  thickLine(167, 158, 174, 150, FACE_COLOUR);
}

void drawNervousFace() {
  uint16_t white = tft.color565(255, 255, 255);
  uint16_t sweat = tft.color565(90, 170, 255);
  // squashed shiny eyes (same style as calm)
  tft.fillRoundRect(105, 92, 36, 34, 14, FACE_COLOUR);
  tft.fillRoundRect(179, 92, 36, 34, 14, FACE_COLOUR);
  tft.fillCircle(116, 102, 5, white);  tft.fillCircle(190, 102, 5, white);
  // wobbly mouth
  for (int x = 135; x < 185; x += 10) thickLine(x, (x / 10) % 2 ? 166 : 172, x + 10, (x / 10) % 2 ? 172 : 166, FACE_COLOUR);
  // sweat drop
  tft.fillTriangle(243, 96, 257, 96, 250, 78, sweat);
  tft.fillCircle(250, 100, 8, sweat);
}
// ========================================================

// ---------------- MPU / PID (from your code) ----------------
MPU6050 mpu;
bool dmpReady = false;
uint8_t mpuIntStatus, devStatus;
uint16_t packetSize, fifoCount;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];

double setpoint = 182;   // re-measure: hold BMO balanced and read the serial monitor
double Kp = 15;
double Kd = 0.9;
double Ki = 140;
double input, output;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

volatile bool mpuInterrupt = false;
void dmpDataReady() { mpuInterrupt = true; }

// ---------------- mood ----------------
const float NERVOUS_AT = 8.0;   // degrees of tilt that make it nervous
const float CALM_AT    = 4.0;   // must get back under this to calm down (stops flicker)
const unsigned long MIN_FACE_TIME = 600;  // ms a face stays up before it can change
enum Mood { CALM, NERVOUS };
Mood mood = CALM;
unsigned long lastFaceChange = 0;

void showMood(Mood m) {
  tft.fillRect(FACE_X, FACE_Y, FACE_W, FACE_H, BG_COLOUR);  // wipe only the face area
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

// ---------------- motors (pin 11 moved to pin 5) ----------------
void Forward() { analogWrite(6, output); analogWrite(9, 0);  analogWrite(10, output); analogWrite(5, 0); }
void Reverse() { analogWrite(6, 0); analogWrite(9, -output); analogWrite(10, 0); analogWrite(5, -output); }
void Stop()    { analogWrite(6, 0); analogWrite(9, 0);  analogWrite(10, 0); analogWrite(5, 0); }

void setup() {
  Serial.begin(115200);

  pinMode(6, OUTPUT); pinMode(9, OUTPUT); pinMode(10, OUTPUT); pinMode(5, OUTPUT);
  Stop();

  tft.begin();
  tft.setRotation(1);                       // landscape. Try 3 if the picture is upside down.
  BG_COLOUR   = tft.color565(150, 230, 200); // change to match your screen print
  FACE_COLOUR = tft.color565(0, 0, 0);
  tft.fillScreen(BG_COLOUR);
  showMood(CALM);

  mpu.initialize();
  Serial.println(mpu.testConnection() ? F("MPU6050 OK") : F("MPU6050 FAILED"));
  devStatus = mpu.dmpInitialize();
  mpu.setXGyroOffset(-479);
  mpu.setYGyroOffset(84);
  mpu.setZGyroOffset(15);
  mpu.setZAccelOffset(1638);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    attachInterrupt(0, dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
  } else {
    Serial.print(F("DMP init failed, code ")); Serial.println(devStatus);
  }
}

void loop() {
  if (!dmpReady) return;

  while (!mpuInterrupt && fifoCount < packetSize) {
    pid.Compute();
    Serial.print(input); Serial.print(" =>"); Serial.println(output);

    // motor cut-off window now follows your setpoint
    if (input > setpoint - 30 && input < setpoint + 30) {
      if (output > 0) Forward();
      else if (output < 0) Reverse();
    } else {
      Stop();
    }

    updateMood();   // only redraws when the mood actually changes
  }

  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();

  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow!"));
  } else if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    input = ypr[1] * 180 / M_PI + 180;
  }
}
