/*
  ORIENTATION FINDER for the drone IMU.

  Your IMU board can be mounted in any direction (flat, upside down, turned sideways).
  This sketch works out how it is mounted by feeling gravity, then prints 3 lines that you
  paste into the drone code. You do not need to know anything about the chip axes.

  HOW TO USE
    1. Decide which end of the drone is the FRONT (the red-arm end). Remember it.
    2. Upload this sketch (it must be alone in its own folder named orientation_finder).
    3. Open the Serial Monitor at 115200 and follow the messages:
         STEP 1: put the drone FLAT on the table and let go.
         STEP 2: lift the FRONT end about 45 degrees, like a plane taking off, and HOLD STEADY.
    4. Copy the 3 lines it prints into the drone code, replacing the same 3 lines near the top.

  Wiring as used by the drone: SDA = D23, SCL = D22.
*/
#include <Arduino.h>
#include <Wire.h>

const int PIN_SDA = 23, PIN_SCL = 22;
uint8_t mpuAddr = 0x68;
const char AXN[3] = { 'X', 'Y', 'Z' };

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool imuStart() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  const uint8_t addrs[2] = { 0x68, 0x69 };
  bool found = false;
  for (int k = 0; k < 2; k++) {
    Wire.beginTransmission(addrs[k]);
    if (Wire.endTransmission() == 0) { mpuAddr = addrs[k]; found = true; break; }
  }
  if (!found) return false;
  mpuWrite(0x6B, 0x80);   // reset
  delay(100);
  mpuWrite(0x6B, 0x01);   // wake up
  delay(100);
  mpuWrite(0x1A, 0x03);   // low-pass filter
  mpuWrite(0x1C, 0x08);   // accelerometer +-4 g (8192 LSB per g)
  delay(50);
  return true;
}

bool readAccel(float a[3]) {
  Wire.beginTransmission(mpuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, 6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read(); uint8_t lo = Wire.read();
    a[i] = (int16_t)((hi << 8) | lo) / 8192.0f;
  }
  return true;
}

// Average the accelerometer for ms milliseconds. Returns false if the drone moved or the IMU failed.
bool averageAccel(float out[3], int ms) {
  float sum[3] = { 0, 0, 0 }, lo[3] = { 9, 9, 9 }, hi[3] = { -9, -9, -9 };
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) {
    float a[3];
    if (readAccel(a)) {
      for (int i = 0; i < 3; i++) {
        sum[i] += a[i];
        if (a[i] < lo[i]) lo[i] = a[i];
        if (a[i] > hi[i]) hi[i] = a[i];
      }
      n++;
    }
    delay(5);
  }
  if (n < 20) return false;
  for (int i = 0; i < 3; i++) {
    out[i] = sum[i] / n;
    if (hi[i] - lo[i] > 0.2f) return false;       // it was moving
  }
  return true;
}

void countdown(const char* msg, int secs) {
  Serial.println();
  Serial.println(msg);
  for (int s = secs; s > 0; s--) { Serial.printf("  %d...\n", s); delay(1000); }
}

bool runOnce() {
  float a[3], b[3];

  countdown("STEP 1 of 2: put the drone FLAT on the table and LET GO. Hands off until I say so.", 6);
  Serial.println("Measuring, keep still...");
  if (!averageAccel(a, 2000)) { Serial.println("It moved, or the IMU failed."); return false; }

  int u = 0;                                       // the chip axis that points UP
  for (int i = 1; i < 3; i++) if (fabsf(a[i]) > fabsf(a[u])) u = i;
  if (fabsf(a[u]) < 0.8f) { Serial.println("The drone is not flat enough. Put it flat on the table."); return false; }
  int sU = (a[u] > 0) ? 1 : -1;

  countdown("STEP 2 of 2: LIFT THE FRONT END of the drone about 45 degrees, like a plane taking off. "
            "Do not twist it. HOLD STEADY.", 8);
  Serial.println("Measuring, HOLD STEADY...");
  if (!averageAccel(b, 2000)) { Serial.println("It moved too much, or the IMU failed."); return false; }

  // Lifting the nose changes gravity mainly along the chip axis that points to the front.
  float d[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
  int f = -1;
  for (int i = 0; i < 3; i++) {
    if (i == u) continue;
    if (f < 0 || fabsf(d[i]) > fabsf(d[f])) f = i;
  }
  int l = 3 - u - f;                               // the remaining axis is LEFT
  if (fabsf(d[f]) < 0.25f || fabsf(d[f]) < 2.0f * fabsf(d[l])) {
    Serial.println("I could not tell which way is front. Lift the FRONT end higher, straight up, without twisting.");
    return false;
  }
  int sF = (d[f] > 0) ? 1 : -1;
  bool cyc = (f == (u + 1) % 3);                   // LEFT = UP x FRONT
  int sL = sU * sF * (cyc ? 1 : -1);

  Serial.println();
  Serial.println("================ RESULT ================");
  Serial.println("Copy these 3 lines into the drone code, replacing the same 3 lines near the top:");
  Serial.println();
  Serial.printf("const int FRONT_AXIS = %d;  const int FRONT_SIGN = %d;   // chip %c%c points to the drone's front\n", f, sF, sF > 0 ? '+' : '-', AXN[f]);
  Serial.printf("const int LEFT_AXIS  = %d;  const int LEFT_SIGN  = %d;   // chip %c%c points to the drone's left\n",  l, sL, sL > 0 ? '+' : '-', AXN[l]);
  Serial.printf("const int UP_AXIS    = %d;  const int UP_SIGN    = %d;   // chip %c%c points up\n",                   u, sU, sU > 0 ? '+' : '-', AXN[u]);
  Serial.println();
  if (f == 0 && sF == 1 && l == 1 && sL == 1 && u == 2 && sU == 1)
    Serial.println("Your IMU is mounted the normal way. The default values are already correct.");
  else
    Serial.println("Your IMU is NOT mounted the default way, so these lines matter.");
  Serial.println("To measure again, press the EN button.");
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  while (!imuStart()) { Serial.println("IMU not found. Check the wires. Retrying..."); delay(1000); }
  Serial.println("IMU found. ORIENTATION FINDER starting.");
  while (!runOnce()) Serial.println("Let's try again.");
}

void loop() { delay(1000); }
