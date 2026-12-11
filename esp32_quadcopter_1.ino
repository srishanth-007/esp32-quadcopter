/*
  ESP32 Quadcopter: flight controller + phone controller (WiFi, no app needed)

  HOW IT WORKS
    ESP32 creates a WiFi network "ESP-DRONE". Connect your phone to it, open
    http://192.168.4.1 in the browser (landscape) -> two touch joysticks appear.
    Phone -> ESP32 over WebSocket (30 packets/s). Link lost > 400 ms -> motors cut.

  HARDWARE ASSUMED
    IMU   : MPU6050 (GY-521) on I2C. SDA=GPIO23 (D23), SCL=GPIO22 (D22)
    Motors: ESC signal wires -> FL=GPIO25, FR=GPIO26, RL=GPIO32, RR=GPIO33
    LED   : GPIO27 -> 220 ohm -> LED anode, LED cathode -> GND
    Default assumption: IMU flat, components up, chip X axis to the FRONT, chip Y to the LEFT.
    Mounted any other way (upside down, turned sideways)? Run the orientation_finder sketch
    and paste the 3 lines it prints into the "IMU MOUNTING" block below.

  PROP / MOTOR LAYOUT (top view, front = up)
        FL (CW)    FR (CCW)
              \  /
              /  \
        RL (CCW)   RR (CW)

  STATUS LED
    solid at power-up = booting / calibrating   slow blink = disarmed, safe
    solid after ARM   = armed, motors live      fast flicker = IMU not found

  LIBRARIES (Arduino IDE -> Library Manager)
    "WebSockets" by Markus Sattler (links2004), version 2.6.1 or newer.
  BOARD: ESP32 Arduino core 3.x (2.x also works). Board: "ESP32 Dev Module".

  ESC CALIBRATION (optional, do once, PROPS OFF)
    1. Unplug the ESC 5 V wire from VIN. Power the ESP32 from USB only.
    2. Set ESC_CALIBRATE to 1, flash, open the serial monitor.
    3. Plug in the battery DURING the 15 second countdown.
    4. Wait for the ESCs to finish beeping, unplug battery and USB.
    5. Set ESC_CALIBRATE back to 0, flash again.

  !!! TAKE THE PROPELLERS OFF FOR EVERY BENCH TEST !!!
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// ======================= CONFIG =======================
#define ESC_CALIBRATE 0          // 1 = run ESC calibration instead of flying (see above)
#define DEBUG_SERIAL  1

const char* AP_SSID = "ESP-DRONE";
const char* AP_PASS = "drone12345";          // min 8 chars

const int PIN_FL = 25, PIN_FR = 26, PIN_RL = 32, PIN_RR = 33;
const int PIN_SDA = 23, PIN_SCL = 22;        // IMU SDA -> D23, SCL -> D22
const int MOTOR_PIN[4] = { PIN_FL, PIN_FR, PIN_RL, PIN_RR };
const int PIN_LED = 27;                      // GPIO -> 220 ohm -> LED long leg, LED short leg -> GND

// I2C speed. 100 kHz works with the ESP32's weak internal pull-ups. Only raise this to 400000
// after adding 4.7k pull-up resistors from SDA to 3V3 and from SCL to 3V3.
const uint32_t I2C_HZ = 100000;

const int   ESC_FREQ     = 250;      // Hz. If your ESCs misbehave, try 50 (but flight will be sluggish)
const int   PWM_BITS     = 12;
const int   LOOP_HZ      = 250;
const float MAX_ANGLE    = 25.0f;    // deg, full stick tilt
const float MAX_YAW_RATE = 120.0f;   // deg/s, full stick yaw
const float MAX_RATE     = 200.0f;   // deg/s, cap on the angle loop output
const int   THR_MAX_US   = 1900;     // top of throttle range (leaves headroom for the mixer)
const int   FAILSAFE_MS  = 400;

// Flip to -1 if a motion is reversed (verify in the bench test)
const float ROLL_SIGN = 1.0f, PITCH_SIGN = 1.0f, YAW_SIGN = 1.0f;

// ---- IMU MOUNTING ----
// Which chip axis (0 = X, 1 = Y, 2 = Z) points to the drone's FRONT, LEFT and UP, and with which sign.
// These defaults mean: flat, components up, chip X to the front, chip Y to the left.
// If your board is mounted any other way, run the orientation_finder sketch and replace these 3 lines.
const int FRONT_AXIS = 0;  const int FRONT_SIGN = 1;
const int LEFT_AXIS  = 1;  const int LEFT_SIGN  = 1;
const int UP_AXIS    = 2;  const int UP_SIGN    = 1;
static_assert(FRONT_AXIS >= 0 && FRONT_AXIS <= 2 && LEFT_AXIS >= 0 && LEFT_AXIS <= 2 && UP_AXIS >= 0 && UP_AXIS <= 2,
              "each axis must be 0, 1 or 2");
static_assert(FRONT_AXIS != LEFT_AXIS && FRONT_AXIS != UP_AXIS && LEFT_AXIS != UP_AXIS,
              "FRONT, LEFT and UP must use three different chip axes");
static_assert(FRONT_SIGN * LEFT_SIGN * ((LEFT_AXIS == (FRONT_AXIS + 1) % 3) ? 1 : -1) == UP_SIGN,
              "FRONT x LEFT must equal UP (right-handed). Re-run orientation_finder and paste all 3 lines.");

// Gains, tunable live from the phone. Conservative starting values.
// 0 rate P | 1 rate I | 2 rate D | 3 angle P | 4 yaw P
float G[5] = { 0.9f, 4.0f, 0.03f, 4.0f, 2.0f };
const float GMAX[5] = { 3.0f, 15.0f, 0.2f, 10.0f, 6.0f };   // upper limits accepted from the phone

// ======================= SHARED STATE =======================
volatile int      cmdThr = 0, cmdRoll = 0, cmdPitch = 0, cmdYaw = 0;  // thr 0..1000, others -500..500
volatile uint32_t lastPktMs = 0;
volatile bool     armReq = false, disarmReq = false, armed = false;
volatile float    angRoll = 0, anglePitchDeg = 0;
// Why the drone last went to DISARMED (shown on the phone page and in the serial monitor):
// 0 none | 1 KILL pressed or page closed | 2 link lost | 3 tilted over 70 deg | 4 IMU failed | 5 ARM refused
volatile uint8_t  disarmWhy = 0;
const char* const WHY_TXT[6] = { "", "KILL or page closed", "LINK LOST", "TILT over 70 deg", "IMU FAILED", "ARM REFUSED (throttle up, not level, or no link)" };

// ======================= TYPES =======================
// These MUST stay above every function. The Arduino IDE auto-generates function prototypes
// before the first function, and they fail to compile if these types are defined later.
struct Imu { float ax, ay, az, gx, gy, gz; };
struct Att { float accRoll, accPitch, rRate, pRate, yRate; };
struct PID { float i = 0, prev = 0, d = 0; };

// ======================= WEB PAGE =======================
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Drone</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;overflow:hidden;touch-action:none;user-select:none;-webkit-user-select:none}
#bar{position:absolute;top:0;left:0;right:0;height:52px;display:flex;gap:8px;align-items:center;justify-content:center}
button{font-size:16px;padding:8px 14px;border:0;border-radius:8px;color:#fff;background:#445}
#arm{background:#287}#kill{background:#b33}
#st{font-size:14px;min-width:190px;text-align:center}
#pads{position:absolute;top:52px;bottom:0;left:0;right:0;display:flex}
canvas{width:50%;height:100%}
#tune{display:none;position:absolute;top:56px;left:15%;right:15%;background:#222;border:1px solid #555;border-radius:8px;padding:8px;z-index:5;font-size:13px}
#tune div{display:flex;align-items:center;gap:6px}#tune input{flex:1}#tune span{width:80px}#tune b{width:48px}
</style></head><body>
<div id="bar"><button id="arm">ARM</button><button id="kill">KILL</button><div id="st">connecting...</div><button id="tb">Tune</button></div>
<div id="tune"></div>
<div id="pads"><canvas id="L"></canvas><canvas id="R"></canvas></div>
<script>
const $=i=>document.getElementById(i);
addEventListener('contextmenu',e=>e.preventDefault());
const names=['Rate P','Rate I','Rate D','Angle P','Yaw P'];
const rng=[[0,3,.01],[0,15,.1],[0,.2,.001],[0,10,.1],[0,6,.1]];
let ws,link=false;
const tune=$('tune');
function send(s){if(ws&&ws.readyState==1)ws.send(s)}
names.forEach((n,i)=>{
  const d=document.createElement('div');
  d.innerHTML=`<span>${n}</span><input type=range min=${rng[i][0]} max=${rng[i][1]} step=${rng[i][2]} id=g${i}><b id=v${i}></b>`;
  tune.appendChild(d);
  d.querySelector('input').oninput=e=>{$('v'+i).textContent=e.target.value;send('T,'+i+','+e.target.value)};
});
function connect(){
  ws=new WebSocket('ws://'+location.hostname+':81/');
  ws.onopen=()=>{link=true};
  ws.onclose=()=>{link=false;$('st').textContent='NO LINK';setTimeout(connect,500)};
  ws.onmessage=e=>{
    const p=e.data.split(',');
    if(p[0]=='S'){
      const W=['','KILL or page closed','LINK LOST','TILT over 70','IMU FAILED','ARM REFUSED'];
      $('st').textContent=(p[1]=='1'?'ARMED':'DISARMED'+(+p[4]?' ('+W[+p[4]]+')':''))+'   R '+(+p[2]).toFixed(1)+'   P '+(+p[3]).toFixed(1);
      $('arm').style.opacity=p[1]=='1'?.4:1;
    }
    if(p[0]=='G'){for(let i=0;i<5;i++){$('g'+i).value=p[i+1];$('v'+i).textContent=(+p[i+1])}}
  };
}
connect();
function Stick(cv,hold){
  const c=cv.getContext('2d'),s={x:0,y:hold?-1:0};
  let id=null,sx=0,sy=0,y0=0;
  const fit=()=>{cv.width=cv.clientWidth;cv.height=cv.clientHeight};fit();addEventListener('resize',fit);
  const R=()=>Math.min(cv.width,cv.height)*.35,cl=v=>Math.max(-1,Math.min(1,v));
  cv.onpointerdown=e=>{if(id!==null)return;id=e.pointerId;cv.setPointerCapture(id);sx=e.clientX;sy=e.clientY;y0=s.y};
  cv.onpointermove=e=>{if(e.pointerId!==id)return;s.x=cl((e.clientX-sx)/R());s.y=cl(y0-(e.clientY-sy)/R())};
  const up=e=>{if(e.pointerId!==id)return;id=null;s.x=0;if(!hold)s.y=0};
  cv.onpointerup=up;cv.onpointercancel=up;
  s.draw=()=>{
    const w=cv.width,h=cv.height,r=R();
    c.clearRect(0,0,w,h);c.strokeStyle='#666';c.lineWidth=3;
    c.beginPath();c.arc(w/2,h/2,r,0,7);c.stroke();
    c.fillStyle='#4af';c.beginPath();c.arc(w/2+s.x*r,h/2-s.y*r,r*.28,0,7);c.fill();
  };
  return s;
}
// Left: throttle (up/down, holds position) + yaw (left/right).  Right: pitch/roll.
const L=Stick($('L'),true),Rg=Stick($('R'),false);
(function f(){L.draw();Rg.draw();requestAnimationFrame(f)})();
setInterval(()=>send(`C,${Math.round((L.y+1)*500)},${Math.round(Rg.x*500)},${Math.round(Rg.y*500)},${Math.round(L.x*500)}`),33);
$('arm').onclick=()=>{if(L.y>-.95){alert('Pull throttle fully down first');return}send('A,1')};
$('kill').onclick=()=>{L.y=-1;send('A,0')};
$('tb').onclick=()=>{tune.style.display=tune.style.display=='block'?'none':'block'};
</script></body></html>
)rawliteral";

// ======================= MOTOR OUTPUT =======================
void pwmSetup() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PIN[i], ESC_FREQ, PWM_BITS);
#else
    ledcSetup(i, ESC_FREQ, PWM_BITS);
    ledcAttachPin(MOTOR_PIN[i], i);
#endif
  }
}

void motorWrite(int i, float us) {
  us = constrain(us, 1000.0f, 2000.0f);
  uint32_t duty = (uint32_t)(us * ESC_FREQ * (float)(1 << PWM_BITS) / 1e6f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

void allMotors(float us) { for (int i = 0; i < 4; i++) motorWrite(i, us); }

// ======================= IMU (MPU6050) =======================
uint8_t mpuAddr = 0x68;                // auto-detected: 0x68 (AD0 low) or 0x69 (AD0 high)
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

uint8_t mpuWhoAmI() {
  Wire.beginTransmission(mpuAddr); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((int)mpuAddr, 1) != 1) return 0xFF;
  return Wire.read();
}

bool mpuInit() {
  Wire.end();                          // clean restart, so this function can be retried
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
#if ESP_ARDUINO_VERSION_MAJOR >= 2
  Wire.setTimeOut(10);                 // ms; never let a hung bus stall the flight loop
#endif
  const uint8_t addrs[2] = { 0x68, 0x69 };
  bool found = false;
  for (int k = 0; k < 2; k++) {
    Wire.beginTransmission(addrs[k]);
    if (Wire.endTransmission() == 0) { mpuAddr = addrs[k]; found = true; break; }
  }
  if (!found) return false;
  mpuWrite(0x6B, 0x80);   // device reset
  delay(100);
  mpuWrite(0x6B, 0x01);   // wake up, gyro PLL clock
  delay(100);
  mpuWrite(0x1A, 0x03);   // digital low-pass ~42 Hz (helps with motor vibration)
  mpuWrite(0x1B, 0x08);   // gyro  +-500 deg/s  (65.5 LSB per deg/s)
  mpuWrite(0x1C, 0x08);   // accel +-4 g        (8192 LSB per g)
  delay(50);
  return true;
}

bool mpuRead(Imu& d) {
  Wire.beginTransmission(mpuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { uint8_t hi = Wire.read(); uint8_t lo = Wire.read(); v[i] = (int16_t)((hi << 8) | lo); }
  d.ax = v[0] / 8192.0f; d.ay = v[1] / 8192.0f; d.az = v[2] / 8192.0f;
  d.gx = v[4] / 65.5f;   d.gy = v[5] / 65.5f;   d.gz = v[6] / 65.5f;
  return true;
}

// Bring an angle into -180..+180 so the filter never swings the long way round.
float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Convert chip axes -> body convention:
//   roll  + = right side down, pitch + = nose up, yaw rate + = clockwise from above
Att convert(const Imu& d) {
  const float acc[3] = { d.ax, d.ay, d.az };
  const float gyr[3] = { d.gx, d.gy, d.gz };
  // chip axes -> drone axes (front, left, up), using the IMU MOUNTING block at the top
  float aF = FRONT_SIGN * acc[FRONT_AXIS];     // gravity along the drone's front
  float aL = LEFT_SIGN  * acc[LEFT_AXIS];      // ... left
  float aU = UP_SIGN    * acc[UP_AXIS];        // ... up
  float wF = FRONT_SIGN * gyr[FRONT_AXIS];     // rotation rate about the front axis
  float wL = LEFT_SIGN  * gyr[LEFT_AXIS];      // ... left axis
  float wU = UP_SIGN    * gyr[UP_AXIS];        // ... up axis
  Att a;
  a.accRoll  = ROLL_SIGN  * atan2f(aL, aU) * RAD_TO_DEG;
  a.accPitch = PITCH_SIGN * atan2f(aF, sqrtf(aL * aL + aU * aU)) * RAD_TO_DEG;
  a.rRate = ROLL_SIGN  * wF;
  a.pRate = PITCH_SIGN * -wL;
  a.yRate = YAW_SIGN   * -wU;
  return a;
}

// ======================= PID =======================
PID pidR, pidP, pidY;

float runPID(PID& p, float sp, float meas, float kp, float ki, float kd, float dt, float lim) {
  float err = sp - meas;
  p.i += ki * err * dt;
  p.i = constrain(p.i, -lim, lim);
  float dRaw = -(meas - p.prev) / dt;       // derivative on measurement (no kick on stick moves)
  p.prev = meas;
  p.d += 0.25f * (dRaw - p.d);              // light low-pass
  return kp * err + p.i + kd * p.d;
}
void resetPID() { pidR = PID(); pidP = PID(); pidY = PID(); }

// ======================= NETWORK (runs on core 0) =======================
WebServer webServer(80);
WebSocketsServer webSocket(81);

void onWs(uint8_t num, WStype_t type, uint8_t* p, size_t len) {
  if (type == WStype_TEXT) {
    char b[64] = {0};
    size_t n = len < sizeof(b) - 1 ? len : sizeof(b) - 1;
    memcpy(b, p, n); b[n] = 0;
    if (n >= 3 && b[0] == 'C') {
      int t, r, pit, y;
      if (sscanf(b, "C,%d,%d,%d,%d", &t, &r, &pit, &y) == 4) {
        cmdThr = constrain(t, 0, 1000);
        cmdRoll = constrain(r, -500, 500);
        cmdPitch = constrain(pit, -500, 500);
        cmdYaw = constrain(y, -500, 500);
        lastPktMs = millis();
      }
    } else if (n >= 3 && b[0] == 'A') {
      if (b[2] == '1') armReq = true; else disarmReq = true;
      lastPktMs = millis();
    } else if (n >= 3 && b[0] == 'T') {
      int i; float v;
      // the range test also rejects NaN
      if (sscanf(b, "T,%d,%f", &i, &v) == 2 && i >= 0 && i < 5 && v >= 0.0f && v <= GMAX[i]) G[i] = v;
    }
  } else if (type == WStype_DISCONNECTED) {
    disarmReq = true;
    cmdThr = 0; cmdRoll = 0; cmdPitch = 0; cmdYaw = 0;
  } else if (type == WStype_CONNECTED) {
    char b[96];
    snprintf(b, sizeof(b), "G,%.3f,%.3f,%.3f,%.3f,%.3f", G[0], G[1], G[2], G[3], G[4]);
    webSocket.sendTXT(num, b);
    lastPktMs = millis();
  }
}

void netTask(void*) {
  uint32_t t = 0;
  for (;;) {
    webServer.handleClient();
    webSocket.loop();
    if (millis() - t > 100) {
      t = millis();
      char b[64];
      snprintf(b, sizeof(b), "S,%d,%.1f,%.1f,%d", armed ? 1 : 0, (float)angRoll, (float)anglePitchDeg, (int)disarmWhy);
      webSocket.broadcastTXT(b);
    }
    vTaskDelay(1);
  }
}

// ======================= SETUP =======================
uint32_t lastUs;
int imuFails = 0;
float roll = 0, pitch = 0;
float gyroBias[3] = {0, 0, 0}, accOff[2] = {0, 0};

// Averages 400 samples with the drone level and still. Fails if it moved.
bool calibrateImu() {
  const int N = 400;
  float sg[3] = {0, 0, 0}, sa[2] = {0, 0};
  float gmin[3] = {1e9f, 1e9f, 1e9f}, gmax[3] = {-1e9f, -1e9f, -1e9f};
  int got = 0, tries = 0;
  while (got < N && tries < 2000) {
    tries++;
    Imu d;
    if (!mpuRead(d)) { delay(3); continue; }
    Att a = convert(d);
    float g[3] = { a.rRate, a.pRate, a.yRate };
    for (int k = 0; k < 3; k++) {
      sg[k] += g[k];
      if (g[k] < gmin[k]) gmin[k] = g[k];
      if (g[k] > gmax[k]) gmax[k] = g[k];
    }
    sa[0] += a.accRoll; sa[1] += a.accPitch;
    got++;
    delay(3);
  }
  if (got < N) return false;
  for (int k = 0; k < 3; k++) if (gmax[k] - gmin[k] > 12.0f) return false;   // it moved
  if (fabsf(sa[0] / N) > 25.0f || fabsf(sa[1] / N) > 25.0f) return false;    // not roughly level
  for (int k = 0; k < 3; k++) gyroBias[k] = sg[k] / N;
  accOff[0] = sa[0] / N; accOff[1] = sa[1] / N;
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);           // solid while booting / calibrating
  pwmSetup();

#if ESC_CALIBRATE
  allMotors(2000);
  Serial.println("ESC CALIBRATION, PROPS OFF! ESP32 must be on USB only (ESC 5V wire unplugged from VIN).");
  Serial.println("Plug in the BATTERY now. 15 s countdown...");
  delay(15000);
  allMotors(1000);
  Serial.println("Min throttle sent. Wait for the ESC confirmation beeps, unplug everything,");
  Serial.println("then set ESC_CALIBRATE 0 and reflash.");
  while (true) delay(1000);
#endif

  allMotors(1000);                       // ESCs need a stable min-throttle signal to arm
  delay(300);                            // give the IMU time to power up
  while (!mpuInit()) {                   // keep retrying: one failed attempt at boot is not fatal
    Serial.println("IMU NOT FOUND - check SDA=D23, SCL=D22, VCC=3V3, GND. Retrying...");
    for (int k = 0; k < 10; k++) { digitalWrite(PIN_LED, k & 1); delay(100); }   // fast blink = IMU fault
  }
  Serial.printf("IMU found at 0x%02X, WHO_AM_I = 0x%02X (0x68 = genuine MPU6050)\n", mpuAddr, mpuWhoAmI());
  delay(2000);                           // ESC arming time

  Serial.println("Calibrating IMU, keep drone LEVEL and STILL...");
  while (!calibrateImu()) {
    Serial.println("Calibration failed: drone moved, is tilted more than 25 degrees, or IMU error. Put it FLAT and STILL.");
    Serial.println("If it is already flat, your IMU is probably mounted upside down or sideways: run the orientation_finder sketch. Retrying...");
    for (int k = 0; k < 6; k++) { digitalWrite(PIN_LED, k & 1); delay(100); }
    digitalWrite(PIN_LED, HIGH);
  }
  Serial.println("IMU ready.");

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 1)) Serial.println("WiFi AP failed to start!");   // channel 1, visible, max 1 client
  WiFi.setSleep(false);
  webServer.on("/", []() { webServer.send_P(200, "text/html", PAGE); });
  webServer.begin();
  webSocket.begin();
  webSocket.onEvent(onWs);
  Serial.print("Connect phone to WiFi '"); Serial.print(AP_SSID);
  Serial.print("' then open http://"); Serial.println(WiFi.softAPIP());

  xTaskCreatePinnedToCore(netTask, "net", 8192, NULL, 1, NULL, 0);
  lastUs = micros();
}

// ======================= FLIGHT LOOP (core 1) =======================
void loop() {
  uint32_t now = micros();
  if (now - lastUs < (1000000UL / LOOP_HZ)) return;
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.02f) dt = 0.02f;            // never let one long stall blow up the D term

  Imu d;
  if (!mpuRead(d)) {
    armReq = false;
    if (++imuFails > 5) { if (armed) disarmWhy = 4; armed = false; allMotors(1000); }   // tolerate a few glitches, then cut
    return;
  }
  imuFails = 0;

  Att a = convert(d);
  float rRate = a.rRate - gyroBias[0];
  float pRate = a.pRate - gyroBias[1];
  float yRate = a.yRate - gyroBias[2];

  // Complementary filter: gyro for speed, accelerometer to cancel drift.
  // The accelerometer is ignored while it is being shaken (magnitude far from 1 g).
  float am = sqrtf(d.ax * d.ax + d.ay * d.ay + d.az * d.az);
  float k = (am > 0.85f && am < 1.15f) ? 0.01f : 0.0f;
  roll  = wrap180(roll  + rRate * dt);
  pitch = wrap180(pitch + pRate * dt);
  roll  = wrap180(roll  + k * wrap180((a.accRoll  - accOff[0]) - roll));
  pitch = wrap180(pitch + k * wrap180((a.accPitch - accOff[1]) - pitch));
  angRoll = roll; anglePitchDeg = pitch;

  // ----- arming / safety -----
  // signed difference: a packet that lands a hair after millis() was read must not look like a timeout
  int32_t pktAge = (int32_t)(millis() - lastPktMs);
  bool linkOk = pktAge < FAILSAFE_MS;
  if (armReq) {
    armReq = false;
    if (!armed && linkOk && cmdThr < 50 && fabsf(roll) < 15 && fabsf(pitch) < 15) { armed = true; disarmWhy = 0; resetPID(); }
    else if (!armed) disarmWhy = 5;
  }
  if (disarmReq) { disarmReq = false; if (armed) disarmWhy = 1; armed = false; }   // processed last: KILL always wins
  if (armed && !linkOk) { armed = false; disarmWhy = 2; }                          // link lost
  if (armed && (fabsf(roll) > 70 || fabsf(pitch) > 70)) { armed = false; disarmWhy = 3; }   // flipped / crashed

  // ----- control -----
  int thr = cmdThr, cr = cmdRoll, cp = cmdPitch, cy = cmdYaw;
  float m[4] = {1000, 1000, 1000, 1000};

  if (!armed || thr <= 30) {
    resetPID();
    pidR.prev = rRate; pidP.prev = pRate; pidY.prev = yRate;   // no derivative spike on lift-off
  } else {
    // Stick up = fly forward = nose DOWN, hence the minus on pitch.
    float rollSp  = constrain(G[3] * (cr / 500.0f * MAX_ANGLE - roll),   -MAX_RATE, MAX_RATE);
    float pitchSp = constrain(G[3] * (-cp / 500.0f * MAX_ANGLE - pitch), -MAX_RATE, MAX_RATE);
    float yawSp   = cy / 500.0f * MAX_YAW_RATE;

    float kiOn = (thr > 150) ? 1.0f : 0.0f;   // integral only builds once in the air, not while sitting on the ground
    float oR = runPID(pidR, rollSp,  rRate, G[0], G[1] * kiOn, G[2], dt, 100);
    float oP = runPID(pidP, pitchSp, pRate, G[0], G[1] * kiOn, G[2], dt, 100);
    float oY = runPID(pidY, yawSp,   yRate, G[4], 2.0f * kiOn, 0.0f, dt, 60);
    oR = constrain(oR, -300.0f, 300.0f);
    oP = constrain(oP, -300.0f, 300.0f);
    oY = constrain(oY, -150.0f, 150.0f);

    float base = 1100 + (thr - 30) * (THR_MAX_US - 1100) / 970.0f;

    //          throttle  roll   pitch  yaw
    m[0] = base + oR   + oP   - oY;   // FL (CW)
    m[1] = base - oR   + oP   + oY;   // FR (CCW)
    m[2] = base + oR   - oP   + oY;   // RL (CCW)
    m[3] = base - oR   - oP   - oY;   // RR (CW)

    // If the top motor would exceed full throttle, shift all four down so the differences
    // between motors (the actual control) are preserved instead of being clipped away.
    float mx = fmaxf(fmaxf(m[0], m[1]), fmaxf(m[2], m[3]));
    if (mx > 2000.0f) { float sh = mx - 2000.0f; for (int i = 0; i < 4; i++) m[i] -= sh; }
    for (int i = 0; i < 4; i++) m[i] = constrain(m[i], 1100.0f, 2000.0f);
  }
  for (int i = 0; i < 4; i++) motorWrite(i, m[i]);

  // Status LED: solid = ARMED (motors live), slow blink = disarmed and safe
  digitalWrite(PIN_LED, armed ? HIGH : ((millis() / 500) & 1));

#if DEBUG_SERIAL
  static uint8_t lastWhy = 0;
  if (disarmWhy != lastWhy) {
    lastWhy = disarmWhy;
    if (lastWhy < 6 && lastWhy != 0) { Serial.print("DISARMED because: "); Serial.println(WHY_TXT[lastWhy]); }
  }
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("%s roll %6.1f pitch %6.1f | thr %4d | M %4.0f %4.0f %4.0f %4.0f\n",
                  armed ? "ARM" : "dis", roll, pitch, thr, m[0], m[1], m[2], m[3]);
  }
#endif
}
