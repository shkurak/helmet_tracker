// Helmet head: ESP32-C3, pan servo FT6335M (GPIO1) + tilt servo DS3218MG (GPIO0), BMI160 on the platform.
// Pan (14 Nov 2026): the FT6335M replaced the TMC2209 + 17HS4401. The motion code still counts virtual "steps"
// (17.78/deg) with the same ramps; each step now rewrites the pan pulse: 1500 us = pan 0, 2000/360 us per deg.
// Serial commands (115200, newline-terminated), used to find the safe pan range:
//   e0 / e1      pan servo pulses off (limp) / on: on goes straight to the current pan angle (0 after boot) at full speed
//   z            not used with the servo: pan 0 is always the servo centre (1500 us)
//   j <deg>      jog relative, e.g. j 10, j -5
//   g <deg>      go to an absolute angle
//   l <lo> <hi>  soft limits in deg (default -180 180); moves outside them are refused
//   v <deg/s>    max speed (default 180), a <deg/s2> acceleration (default 1000)
//   s            stop (decelerates)
//   ?            status
//   t <deg>      tilt, 0 = platform horizontal; limited to the measured range (-30..+50)
//   p <us>       raw servo pulse, only inside the limits below; p 0 = no pulses (servo limp)
//   f <Hz>       tilt servo frame rate, 50..333 (default 200)
//   q <Hz>       pan servo frame rate, 50..333 (default 50: the FT6335M was bench-tested at 50 only)
//   i            BMI160 once: chip id, accel (g), gyro (deg/s), tilt angles; I toggles a 5 Hz stream
//   h 0/1/2      stabiliser: 0 off, 1 hold tilt, 2 hold tilt + pan heading. Keep the head still for 0.5 s
//                when switching on: it measures the gyro offset. Needs the driver on (e1) for pan.
//   H <deg>      in h 2: move the held heading by deg (+ = same way as + pan); the Pi's lock loop uses it
//   T <deg>      platform tilt to hold, from horizontal (default 0)
//   k <1/s>      tilt loop gain (default 4)
//   P <0..1>     pan gain in position mode (F 0): fraction of the heading error corrected per 5 ms cycle (default 0.15)
//   F <1/s>      pan speed mode: motor speed = -(measured base turn rate) - F * heading error; F 0 = old position mode
//                (default 0 = position mode; 5 was used in the first tests)
//   W <ms>       pan speed mode: low-pass time constant on the measured base rate (default 50)
//   D            20 Hz debug stream: platform pitch, servo tilt command, heading, pan steps
//   m            MT6701 angle once; M toggles a 5 Hz stream of step angle vs encoder angle
//   U            motors off and print the Wi-Fi state (OTA uploads are always accepted while Wi-Fi is up)
//   B            reboot into the ROM bootloader on UART0 (GPIO20/21; not wired to the Pi since the SPI link)
// The same commands work from the Pi over SPI (see "SPI link" below) and over Wi-Fi (see "Wi-Fi link");
// replies go to the port the command came from.
// MT6701 HW-994 board (I2C only, 2.2k pull-ups on board, M pad open): SDA GPIO8, SCL GPIO9, VDD 3V3, addr 0x06.
// Angle: reg 0x03 = bits 13..6, reg 0x04 bits 7..2 = bits 5..0.
// BMI160 (I2C, same bus as the MT6701): addr 0x68 (SAO to GND), CS to 3V3. Accel +-2 g, gyro +-2000 deg/s.
// Servo DS3218MG: signal GPIO0, power from a separate 5 V source, common GND.
// Servo FT6335M (pan): signal GPIO1, power from the servo buck, common GND. 500..2500 us = 0..360 deg, positional.
#include <Wire.h>
#include "soc/rtc_cntl_reg.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WiFiUdp.h>
#include "esp_ota_ops.h"
#include "driver/spi_slave.h"
#include "soc/gpio_reg.h"
#include "wifi_secrets.h"   // WIFI_SSID, WIFI_PASS, OTA_PASS; not in git, see wifi_secrets.example.h
// Replies and text streams go to the port the last command came from: USB (Serial) or the Pi SPI link (spiOut).
// SPI link (14 Nov 2026), C3 = SPI2 slave, mode 0: MOSI GPIO7, MISO GPIO5, SCLK GPIO6, CS GPIO10, RDY GPIO20 (out).
// Every 10 ms the C3 queues one 64-byte transfer and raises RDY; the Pi clocks it out and RDY drops.
//   C3 -> Pi: [0..27) state frame (below) | [27] n text bytes (0..36) | [28..28+n) reply text
//   Pi -> C3: [0] 0xC3 | [1] n (0..62) | [2..2+n) command text, lines end with a newline
// Text the Pi hasn't fetched yet waits in a 2 kB ring; more is dropped.
class SpiOut : public Print {
 public:
  static const int N = 2048;
  uint8_t buf[N]; volatile int head = 0, tail = 0;
  size_t write(uint8_t c) override {
    int h = (head + 1) % N;
    if (h == tail) return 0;   // full: drop
    buf[head] = c; head = h; return 1;
  }
  size_t write(const uint8_t *b, size_t n) override { size_t k = 0; while (k < n && write(b[k])) k++; return k; }
  int peek(uint8_t *dst, int max) {   // copy up to max bytes without removing them
    int n = 0, t = tail;
    while (n < max && t != head) { dst[n++] = buf[t]; t = (t + 1) % N; }
    return n;
  }
  void drop(int n) { tail = (tail + n) % N; }
} spiOut;
SpiOut udpOut;   // reply text for the Pi over Wi-Fi, sent with the state packets
Print *con = &Serial;
const int PIN_SERVO = 0;   // tilt
const int PIN_PAN = 1;     // pan FT6335M
int panHz = 50, panUs = 0;
const float PAN_US_PER_DEG = 2000.0 / 360.0;   // 5.56
const int PAN_SIGN = -1;   // 14 Nov 2026: with +1 the FT6335M turned the head the opposite way to the stepper (yaw = -pan), and h 2 ran away
int servoUs = 0, servoHz = 200;
// Measured on the assembled head, 7 Nov 2026: 180 deg over 500..2500 us (11.1 us/deg).
// Servo -5 deg (1444 us) = platform horizontal; end stops at servo -35 deg and +45 deg.
const float SERVO_US_PER_DEG = 2000.0 / 180.0;
// 21 Nov 2026, calibration table: platform level by a phone level at 1734 us (old stand, 14 Nov: 1693 us).
const float TILT_ZERO_US = 1734;
// 15 Nov 2026 (user): lower limit -20 deg platform, after the tilt hold drove the platform far below the safe angle.
// 14 Nov: 1693 us = level, 1383 us = -30.5 deg -> 10.16 us per platform deg -> -20 deg = 1490 us.
// 21 Nov 2026, calibration table (user): lower limit = platform -30 deg. The tilt linkage has play (can't be tightened),
// so the point was searched from level downwards: 1330 us = -30.4..-30.6 deg coming down, -31.3 coming up (IMU, 3 runs).
const int SERVO_MIN_US = 1330;
const int SERVO_MAX_US = 2275;   // 14 Nov 2026, stand reassembled: platform +55 deg (2263 us = +53.9 deg measured)
const int SERVO_BITS = 14;
const int PIN_SDA = 8, PIN_SCL = 9, ENC_ADDR = 0x06;
const int PIN_MOSI = 7, PIN_MISO = 5, PIN_SCLK = 6, PIN_CS = 10, PIN_RDY = 20;   // SPI to the Pi (pins 19/21/23/24, RDY -> 22)
const int SPI_LEN = 64, FRAME_LEN = 27, TEXT_MAX = SPI_LEN - FRAME_LEN - 1;
const float STEPS_PER_DEG = 200.0 * 32 / 360.0;  // 17.78

long pos = 0, target = 0;        // steps
float vmax = 180, acc = 1000;    // deg/s, deg/s^2 (pan hold tests 7 Nov 2026: 2000 shook, 1000 + 1 deg deadband fine)
float lo = -180, hi = 180;       // deg
float v = 0;                     // current speed, deg/s, always >= 0
bool enabled = false;
unsigned long lastStep = 0, lastUpd = 0;
String line;   // command line from USB
bool stream = false, imuStream = false;
bool imuOk = false;
// Until 18 Nov 2026 Wi-Fi was on only in the U update mode (worry: the Wi-Fi stack interrupting the step loop and the
// 200 Hz stabiliser); now it is always on, see "Wi-Fi link" below.
// 18 Nov 2026 (user): the Pi and the C3 are separated (fixed antennas on the helmet, the C3 turns the calibration
// table), so Wi-Fi is now always on: home network first, then the hotspot, alternating every HOME_WAIT_MS until one
// connects. The control loop tolerates the Wi-Fi stack's pauses (dt is clamped; the servos are hardware PWM).
// Wi-Fi link (UDP): the Pi sends "#<n> <command>" to port UDP_PORT; any packet from it (also its 1 Hz keepalive "@")
// makes it the Pi. A command runs once per number n (the Pi resends until acked). Every 20 ms the C3 sends the Pi:
//   'C' '3' | ack u16 (last command number) | k u8 frames | k x 27-byte state frames (as on SPI) | text n u16 | text
// It broadcasts "C3HELLO" to port UDP_PORT + 1 once a second so a Pi program can find it.
const unsigned long HOME_WAIT_MS = 15000;
const uint16_t UDP_PORT = 4210;
WiFiUDP udp;
bool netUp = false, otaUp = false, piKnown = false;
const char *netSsid = WIFI_SSID;
unsigned long netStart = 0, lastHello = 0;
IPAddress piIp; uint16_t piPort = 0;
uint16_t lastCmdN = 0;
// Rollback: a new image is marked good only after it has run 10 s; if it crashes before that, the bootloader goes
// back to the previous one.
bool verifyRollbackLater() { return true; }
// stabiliser
int hold = 0;
float pitch = 0, yaw = 0;            // platform pitch from horizontal (+ up), heading (+ counter-clockwise from above)
float gbias[3] = {0, 0, 0};
float tiltTarget = 0, tiltCmd = 0;   // deg, same units as 't'
float headTarget = 0;
float ki = 4;
float kp = 0.15f;                    // pan: 0.3 suited the stepper (7 Nov) but made the FT6335M hunt +-3-5 deg; 0.15 quiet (14 Nov 2026), lags more on fast turns
float kf = 0;                        // pan speed mode heading gain, 1/s; 0 = position mode (default: speed mode is not
                                     // tuned yet, rang 1.5-2 s after flicks with W 50; F 5 to try it)
float ffTau = 0.05f;                 // s: low-pass on the base-rate estimate; unfiltered, the platform wobble on the motor
                                     // fed back and shook at rest (bench 7 Nov 2026)
float baseRate = 0;                  // filtered base turn rate, deg/s
float vel = 0, vcmd = 0;             // pan speed mode: current and wanted signed speed, deg/s (+ = + steps)
const float PAN_DB = 1.0f;           // deg: no pan correction inside this heading error, stops ringing after knocks
const float TILT_DB = 0.5f;          // deg: no tilt correction inside this error, stops servo hunting at rest
bool dbg = false;
unsigned long lastCtl = 0, lastDbg = 0;
int IMU_ADDR = 0x68;   // 0x68 with SAO low, 0x69 with SAO high; imuInit tries both
unsigned long lastStream = 0;

uint8_t imuRead8(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(IMU_ADDR, 1) != 1) return 0xFF;
  return Wire.read();
}
void imuWrite8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}
bool imuInit() {
  IMU_ADDR = 0x68;
  if (imuRead8(0x00) != 0xD1) { IMU_ADDR = 0x69; if (imuRead8(0x00) != 0xD1) return false; }   // CHIP_ID
  imuWrite8(0x7E, 0xB6); delay(100);           // soft reset
  imuRead8(0x7F);                              // dummy read keeps I2C mode after reset
  imuWrite8(0x7E, 0x11); delay(10);            // accel normal mode
  imuWrite8(0x7E, 0x15); delay(100);           // gyro normal mode
  imuWrite8(0x40, 0x28);                       // accel 100 Hz, normal filter
  imuWrite8(0x41, 0x03);                       // accel +-2 g
  imuWrite8(0x42, 0x28);                       // gyro 100 Hz
  imuWrite8(0x43, 0x00);                       // gyro +-2000 deg/s
  return imuRead8(0x03) == 0x14;               // PMU_STATUS: accel normal, gyro normal
}
// gyro deg/s and accel g; returns false if the bus fails
bool imuRead(float g[3], float a[3]) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, 12) != 12) return false;
  int16_t r[6];
  for (int i = 0; i < 6; i++) { uint8_t lo = Wire.read(), hi = Wire.read(); r[i] = (int16_t)(lo | hi << 8); }
  for (int i = 0; i < 3; i++) { g[i] = r[i] / 16.4f; a[i] = r[i + 3] / 16384.0f; }
  return true;
}
void imuPrint() {
  float g[3], a[3];
  if (!imuRead(g, a)) { con->println("imu: no answer"); return; }
  // tilt of the board: angle of gravity in the x-z and y-z planes
  float aboutY = atan2f(a[0], a[2]) * 57.2958f, aboutX = atan2f(a[1], a[2]) * 57.2958f;
  con->printf("acc %+.3f %+.3f %+.3f g  |a| %.3f  gyro %+7.2f %+7.2f %+7.2f dps  x-z %+6.1f  y-z %+6.1f deg  servo %d us\n",
                a[0], a[1], a[2], sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]), g[0], g[1], g[2], aboutY, aboutX, servoUs);
}

// Mounting since the stand was reassembled (14 Nov 2026): the module lies flat, Z up when the platform is level, tilt
// axis along Y; tilting up turns gravity towards +X, so pitch = atan2(ax, az), and the pitch rate is -gyro Y.
// (7 Nov 2026 it stood on its edge: X down, tilt axis Z, pitch = atan2(ay, -ax), rate +gyro Z.)
// 15 Nov 2026: the IMU read +6.8 deg (mean of 50, 6.2..7.3) with the platform set level by the user (it had moved
// since 14 Nov, when 1690 us read -0.3). Subtracted here so pitch, hold and logs are from true level; `i` still
// prints the raw x-z angle.
// 21 Nov 2026, calibration table: the tilt axis is the module's X, and tilting up turns gravity towards -Y
// (t +3 -> y-z angle -3.5), so pitch = -atan2(ay, az) and the pitch rate is -gyro X. At level (phone level) the
// re-strapped module read y-z -0.9, subtracted here. Its x-z reads -9.9 at level: the module is rolled on its strap
// (not used by pitch; heading uses the whole gravity vector, so the roll does not matter there).
const float PITCH_ZERO = 0.9f;
float accPitch(const float a[3]) { return -atan2f(a[1], a[2]) * 57.2958f - PITCH_ZERO; }
float pitchRate(const float g[3]) { return -g[0]; }

void gyroCal() {
  float sum[3] = {0, 0, 0}, g[3], a[3]; int n = 0;
  for (int i = 0; i < 200; i++) {
    if (imuRead(g, a)) { for (int k = 0; k < 3; k++) sum[k] += g[k]; n++; }
    delay(2);
  }
  if (n) for (int k = 0; k < 3; k++) gbias[k] = sum[k] / n;
  if (imuRead(g, a)) pitch = accPitch(a);
  yaw = 0;
  con->printf("gyro offset %+.2f %+.2f %+.2f dps (%d samples), pitch %.1f\n", gbias[0], gbias[1], gbias[2], n, pitch);
}

void servoTilt(float t) {
  float tmin = (SERVO_MIN_US - TILT_ZERO_US) / SERVO_US_PER_DEG, tmax = (SERVO_MAX_US - TILT_ZERO_US) / SERVO_US_PER_DEG;
  tiltCmd = fminf(fmaxf(t, tmin), tmax);
  servoWrite(lroundf(TILT_ZERO_US + tiltCmd * SERVO_US_PER_DEG));
}

// Pan speed mode: ramp the signed speed to vcmd at acc, brake before the soft limits, step at that speed.
void velStep(unsigned long now) {
  float dt = (now - lastUpd) * 1e-6f; lastUpd = now;
  if (dt > 0.01f) dt = 0.01f;
  float want = fminf(fmaxf(vcmd, -vmax), vmax);
  if (want > 0) want = fminf(want, sqrtf(2 * acc * fmaxf(hi - deg(pos), 0)));
  if (want < 0) want = fmaxf(want, -sqrtf(2 * acc * fmaxf(deg(pos) - lo, 0)));
  float dv = acc * dt;
  vel += fminf(fmaxf(want - vel, -dv), dv);
  if (fabsf(vel) < 0.5f) return;
  unsigned long period = (unsigned long)(1e6f / (fabsf(vel) * STEPS_PER_DEG));
  if (now - lastStep < period) return;
  long dir = vel > 0 ? 1 : -1;
  if (deg(pos + dir) > hi || deg(pos + dir) < lo) { vel = 0; return; }
  lastStep = now;
  pos += dir;
  panWrite();
}

// IMU safety (field 8 Nov 2026: a floating SAO pin made the BMI160 drop off the bus or read all zeros; zero gravity
// gives pitch +-180 and the tilt hold drove the servo to its end stop). A reading counts only if the bus answered and
// gravity is 0.5-1.6 g. Bad readings are skipped (pan speed set to 0); after IMU_LOST_N in a row (0.2 s) the hold is
// dropped (servo and pan stay where they are) and imuOk goes false. loop() then retries imuInit() (both addresses)
// once a second while the pan is still; when it answers again the hold stays off until the next h command.
const int IMU_LOST_N = 40;
int imuBad = 0;
unsigned long lastImuTry = 0;

void imuLost() {
  imuOk = false; imuBad = 0;
  vcmd = 0;                 // leaving hold 2 also stops a speed-mode pan (mode switch in loop)
  con->printf("IMU lost: hold %d -> 0, servo and pan stay\n", hold);
  hold = 0;
}

void imuRetry(unsigned long nowMs) {
  if (nowMs - lastImuTry < 1000 || pos != target || fabsf(vel) > 0.5f) return;   // init blocks ~0.2 s
  lastImuTry = nowMs;
  if (!imuInit()) return;
  float g[3], a[3];
  if (imuRead(g, a)) pitch = accPitch(a);
  imuOk = true; imuBad = 0;
  con->printf("IMU back at 0x%02X, pitch %.1f; hold off until h\n", IMU_ADDR, pitch);
}

// 200 Hz: attitude estimate always; servo and stepper corrections when hold is on
void control(unsigned long now) {
  float g[3], a[3];
  bool ok = imuRead(g, a);
  float an = ok ? sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]) : 0;
  if (!ok || an < 0.5f || an > 1.6f) {
    lastCtl = now;            // keep the 200 Hz pace while the IMU is bad
    vcmd = 0;                 // pan speed mode must not keep turning on a stale command
    if (++imuBad >= IMU_LOST_N) imuLost();
    return;
  }
  imuBad = 0;
  float dt = (now - lastCtl) * 1e-6f; lastCtl = now;
  if (dt > 0.05f) dt = 0.05f;
  for (int k = 0; k < 3; k++) g[k] -= gbias[k];
  // complementary filter: gyro for fast changes, gravity to stop the drift (time constant ~0.5 s)
  pitch = 0.99f * (pitch + pitchRate(g) * dt) + 0.01f * accPitch(a);
  // heading: rotation rate about the measured vertical (the accelerometer vector points up)
  float rate = (g[0]*a[0] + g[1]*a[1] + g[2]*a[2]) / an;   // platform turn rate, deg/s
  yaw += rate * dt;

  if (hold >= 1) {
    float e = tiltTarget - pitch;
    if (fabsf(e) > TILT_DB) servoTilt(tiltCmd + ki * e * dt);
  }
  if (hold >= 2 && enabled) {
    // bench 7 Nov 2026: + steps made the measured yaw go up, so the error is fed back with a minus sign
    // (with + it ran away to the limit at once)
    float e = yaw - headTarget;
    if (kf > 0) {
      // speed mode: platform rate = base rate + pan speed, so the base rate is (rate - vel).
      // Turn the pan at minus the base rate (feed-forward) plus a slow pull of the heading error back to 1 deg.
      float ec = fabsf(e) > PAN_DB ? e - copysignf(PAN_DB, e) : 0;
      baseRate += (rate - vel - baseRate) * dt / (ffTau + dt);
      float vc = -baseRate - kf * ec;
      if (ec == 0 && fabsf(vc) < 2.0f) vc = 0;   // still: don't chase gyro noise
      vcmd = vc;
    } else if (fabsf(e) > PAN_DB) {
      float d = fminf(fmaxf(deg(pos) - kp * e, lo), hi);
      target = lround(d * STEPS_PER_DEG);
    }
  }
}

// MT6701 I2C read: angle in deg, or -1 if the sensor doesn't answer.
float readEnc() {
  Wire.beginTransmission(ENC_ADDR);
  Wire.write(0x03);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(ENC_ADDR, 2) != 2) return -1;
  uint16_t hi = Wire.read(), lo = Wire.read();
  return (((hi << 6) | (lo >> 2)) & 0x3FFF) * 360.0 / 16384.0;
}

float deg(long s) { return s / STEPS_PER_DEG; }

void servoWrite(int us) {
  servoUs = us;
  uint32_t duty = us == 0 ? 0 : (uint32_t)((uint64_t)us * servoHz * (1 << SERVO_BITS) / 1000000);
  ledcWrite(PIN_SERVO, duty);
}

void panWrite() {
  if (!enabled) { panUs = 0; ledcWrite(PIN_PAN, 0); return; }
  panUs = lroundf(1500 + PAN_SIGN * deg(pos) * PAN_US_PER_DEG);
  panUs = constrain(panUs, 500, 2500);
  ledcWrite(PIN_PAN, (uint32_t)((uint64_t)panUs * panHz * (1 << SERVO_BITS) / 1000000));
}

void setEnable(bool on) {
  enabled = on;
  if (!on) { target = pos; v = 0; }
  panWrite();
}

void status() {
  con->printf("pan %.2f deg  target %.2f  limits [%.0f, %.0f]  v %.0f a %.0f  pan %s %d us @ %d Hz  tilt %d us @ %d Hz\n",
                deg(pos), deg(target), lo, hi, vmax, acc, enabled ? "ON" : "off", panUs, panHz, servoUs, servoHz);
}

void moveTo(float d) {
  if (!enabled) { con->println("pan off: e1 first"); return; }
  if (d < lo || d > hi) { con->printf("refused: %.1f outside [%.0f, %.0f]\n", d, lo, hi); return; }
  target = lround(d * STEPS_PER_DEG);
  con->printf("go %.2f\n", d);
}

void handle(String c) {
  c.trim();
  if (c.isEmpty()) return;
  char k = c[0];
  String rest = c.substring(1); rest.trim();
  float x = rest.toFloat();
  switch (k) {
    case 'e': setEnable(x != 0); status(); break;
    case 'z': con->println("z: pan servo is absolute, 0 = 1500 us"); break;
    case 'j': if (hold > 1) hold = 1; moveTo(deg(target) + x); break;
    case 'g': if (hold > 1) hold = 1; moveTo(x); break;
    case 'l': { int sp = rest.indexOf(' ');
                if (sp < 0) { con->println("l <lo> <hi>"); break; }
                lo = rest.substring(0, sp).toFloat(); hi = rest.substring(sp + 1).toFloat(); status(); break; }
    case 'v': if (x > 0 && x <= 180) vmax = x; status(); break;
    case 'a': if (x > 0 && x <= 2000) acc = x; status(); break;
    case 's': { // stop: new target = current position + braking distance
                float brake = v * v / (2 * acc);
                long dir = target > pos ? 1 : -1;
                target = pos + dir * lround(brake * STEPS_PER_DEG);
                con->println("stop"); break; }
    case 'h': { int h = (int)x;
                if (!imuOk) { con->println("h: no IMU"); break; }
                if (h >= 2 && !enabled) { con->println("h 2: driver off, e1 first"); break; }
                if (h > 0 && hold == 0) {
                  gyroCal();
                  tiltCmd = servoUs ? (servoUs - TILT_ZERO_US) / SERVO_US_PER_DEG : 0;
                }
                if (h >= 2 && hold < 2) { yaw = 0; headTarget = 0; }
                hold = constrain(h, 0, 2);
                con->printf("hold %d: tilt %s, pan %s\n", hold, hold >= 1 ? "ON" : "off", hold >= 2 ? "ON" : "off"); break; }
    case 'H': if (hold < 2) { con->println("H: h 2 first"); break; }
              headTarget += x; con->printf("heading target %+.1f\n", headTarget); break;
    case 'T': tiltTarget = x; con->printf("tilt target %.1f\n", tiltTarget); break;
    case 'k': if (x > 0 && x < 100) ki = x; con->printf("tilt gain %.1f /s\n", ki); break;
    case 'P': if (x > 0 && x <= 1) kp = x; con->printf("pan gain %.2f\n", kp); break;
    case 'W': if (x >= 0 && x <= 500) ffTau = x / 1000; con->printf("feed-forward filter %.0f ms\n", ffTau * 1000); break;
    case 'F': if (x >= 0 && x <= 50) kf = x; con->printf("pan speed mode gain %.1f /s%s\n", kf, kf > 0 ? "" : " (off: position mode)"); break;
    case 'D': dbg = !dbg; con->printf("debug %s\n", dbg ? "on" : "off"); break;
    case 't': { hold = 0;
                int us = lroundf(TILT_ZERO_US + x * SERVO_US_PER_DEG);
                if (us < SERVO_MIN_US || us > SERVO_MAX_US) { con->printf("t: %.1f outside the tilt range\n", x); break; }
                servoWrite(us); tiltCmd = x; con->printf("tilt %.1f deg = %d us\n", x, us); break; }
    case 'p': { hold = 0; int us = (int)x;
                if (us != 0 && (us < SERVO_MIN_US || us > SERVO_MAX_US)) {
                  con->printf("p: %d..%d us, or 0\n", SERVO_MIN_US, SERVO_MAX_US); break; }
                servoWrite(us); con->printf("servo %d us\n", us); break; }
    case 'f': { int hz = (int)x;
                if (hz < 50 || hz > 333) { con->println("f: 50..333 Hz"); break; }
                servoHz = hz; ledcChangeFrequency(PIN_SERVO, servoHz, SERVO_BITS); servoWrite(servoUs);
                con->printf("servo frame %d Hz\n", servoHz); break; }
    case 'q': { int hz = (int)x;
                if (hz < 50 || hz > 333) { con->println("q: 50..333 Hz"); break; }
                panHz = hz; ledcChangeFrequency(PIN_PAN, panHz, SERVO_BITS); panWrite();
                con->printf("pan frame %d Hz\n", panHz); break; }
    case 'i': if (!imuOk) imuOk = imuInit();
              con->printf("imu at 0x%02X, chip id 0x%02X (expect 0xD1), %s\n", IMU_ADDR, imuRead8(0x00), imuOk ? "running" : "NOT running");
              if (imuOk) imuPrint(); break;
    case 'I': if (!imuOk) imuOk = imuInit();
              imuStream = imuOk && !imuStream; con->printf("imu stream %s\n", imuStream ? "on" : "off"); break;
    case '?': status(); break;
    case 'm': { float a = readEnc();
                if (a < 0) con->println("enc: no answer at 0x06 (check SDA/SCL/VDD/GND)");
                else con->printf("enc %.2f deg\n", a); break; }
    case 'U': hold = 0; setEnable(false); ledcWrite(PIN_SERVO, 0); servoUs = 0;
              con->printf("motors off. Wi-Fi %s %s, %s, rssi %d dBm, Pi %s\n", netSsid, netUp ? "up" : "connecting",
                          WiFi.localIP().toString().c_str(), WiFi.RSSI(), piKnown ? piIp.toString().c_str() : "none");
              break;
    case 'B': // reboot into the ROM bootloader on UART0 = GPIO20/21, for esptool on the Pi (--before no_reset)
              con->println("bootloader: flash with esptool now"); con->flush(); delay(20);
              setEnable(false); ledcWrite(PIN_SERVO, 0);
              REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
              esp_restart(); break;
    case 'M': stream = !stream; con->printf("stream %s\n", stream ? "on" : "off"); break;
    default: con->println("? e0 e1 j g l v a s t p f q h T k D i I m M U B");
  }
}

// State frame to the Pi, 100 Hz over SPI, little-endian, 27 bytes:
//   A5 5A | seq u16 | t_ms u32 | pitch f32 | yaw f32 | pan f32 | tiltCmd f32 | flags u8 | crc u16
// pitch/yaw/pan/tiltCmd in deg; flags: bits 0-1 hold, bit 2 driver enabled, bit 3 IMU ok.
// crc: CRC-16/XMODEM (poly 0x1021, init 0) over everything after the sync bytes (Python: binascii.crc_hqx(b, 0)).
uint16_t crc16(const uint8_t *b, int n) {
  uint16_t c = 0;
  while (n--) { c ^= *b++ << 8; for (int i = 0; i < 8; i++) c = c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1; }
  return c;
}

// SPI slave: one transfer in flight at a time. RDY is set by the driver callbacks (ISR context: plain register writes).
WORD_ALIGNED_ATTR uint8_t spiTx[SPI_LEN], spiRx[SPI_LEN];
spi_slave_transaction_t spiT;
bool spiBusy = false;
int spiTextN = 0;   // text bytes in the transfer in flight, dropped from the ring when it completes
String lineSpi;
void IRAM_ATTR rdyHigh(spi_slave_transaction_t *) { REG_WRITE(GPIO_OUT_W1TS_REG, 1 << PIN_RDY); }
void IRAM_ATTR rdyLow(spi_slave_transaction_t *) { REG_WRITE(GPIO_OUT_W1TC_REG, 1 << PIN_RDY); }

void spiBegin() {
  pinMode(PIN_RDY, OUTPUT); digitalWrite(PIN_RDY, LOW);
  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_MOSI; bus.miso_io_num = PIN_MISO; bus.sclk_io_num = PIN_SCLK;
  bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
  spi_slave_interface_config_t slv = {};
  slv.spics_io_num = PIN_CS; slv.queue_size = 1; slv.mode = 0;
  slv.post_setup_cb = rdyHigh; slv.post_trans_cb = rdyLow;
  gpio_set_pull_mode((gpio_num_t)PIN_CS, GPIO_PULLUP_ONLY);     // idle high while the Pi isn't driving CE0
  gpio_set_pull_mode((gpio_num_t)PIN_SCLK, GPIO_PULLDOWN_ONLY);
  esp_err_t e = spi_slave_initialize(SPI2_HOST, &bus, &slv, SPI_DMA_CH_AUTO);
  if (e != ESP_OK) Serial.printf("spi: init failed %d\n", e);
}

void spiPoll() {   // collect a finished transfer: run the Pi's command text
  if (!spiBusy) return;
  spi_slave_transaction_t *r;
  if (spi_slave_get_trans_result(SPI2_HOST, &r, 0) != ESP_OK) return;
  spiBusy = false;
  spiOut.drop(spiTextN);
  if (r->trans_len < SPI_LEN * 8 || spiRx[0] != 0xC3) return;   // short or not from our master
  int n = min((int)spiRx[1], SPI_LEN - 2);
  for (int i = 0; i < n; i++) {
    char ch = spiRx[2 + i];
    if (ch == '\n' || ch == '\r') { if (lineSpi.length()) { con = &spiOut; handle(lineSpi); } lineSpi = ""; }
    else if (lineSpi.length() < 64) lineSpi += ch;
  }
}

void buildFrame(uint8_t *f, uint16_t seq) {
  int i = 0;
  auto put = [&](const void *p, int n) { memcpy(f + i, p, n); i += n; };
  f[i++] = 0xA5; f[i++] = 0x5A;
  uint32_t t = millis(); float pan = deg(pos);
  uint8_t flags = (hold & 3) | (enabled ? 4 : 0) | (imuOk ? 8 : 0);
  put(&seq, 2); put(&t, 4); put(&pitch, 4); put(&yaw, 4); put(&pan, 4); put(&tiltCmd, 4); put(&flags, 1);
  uint16_t c = crc16(f + 2, i - 2); put(&c, 2);
}

// Wi-Fi link: collect state frames, send them in pairs with the reply text to the Pi.
const int UDP_FRAMES = 2, UDP_TEXT_MAX = 400;
uint8_t udpPkt[5 + UDP_FRAMES * FRAME_LEN + 2 + UDP_TEXT_MAX];
int udpNf = 0;
void udpFrame(const uint8_t *fr) {
  if (!netUp || !piKnown) { udpNf = 0; return; }
  memcpy(udpPkt + 5 + udpNf * FRAME_LEN, fr, FRAME_LEN);
  if (++udpNf < UDP_FRAMES) return;
  int i = 5 + udpNf * FRAME_LEN;
  uint16_t tn = udpOut.peek(udpPkt + i + 2, UDP_TEXT_MAX);
  udpPkt[0] = 'C'; udpPkt[1] = '3'; memcpy(udpPkt + 2, &lastCmdN, 2); udpPkt[4] = udpNf;
  memcpy(udpPkt + i, &tn, 2);
  udp.beginPacket(piIp, piPort); udp.write(udpPkt, i + 2 + tn); udp.endPacket();
  udpOut.drop(tn);   // UDP: text lost with a lost packet is gone (the state frames are what the Pi relies on)
  udpNf = 0;
}

void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // SuperMini: full power often fails to connect (antenna layout)
  WiFi.setSleep(false);                 // modem sleep would delay packets by up to the beacon interval
#ifdef HOME_SSID
  netSsid = HOME_SSID; WiFi.begin(HOME_SSID, HOME_PASS);
#else
  netSsid = WIFI_SSID; WiFi.begin(WIFI_SSID, WIFI_PASS);
#endif
  netStart = millis();
}

void netPoll() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != netUp) {
    netUp = up;
    if (up) {
      udp.begin(UDP_PORT);
      if (!otaUp) {
        otaUp = true;
        ArduinoOTA.setHostname("helmet-c3");
        ArduinoOTA.setPassword(OTA_PASS);
        ArduinoOTA.onStart([]() { hold = 0; setEnable(false); ledcWrite(PIN_SERVO, 0); servoUs = 0;
                                  con->println("ota: receiving, motors off"); });
        ArduinoOTA.onEnd([]() { con->println("ota: done, rebooting"); });
        ArduinoOTA.onError([](ota_error_t e) { con->printf("ota: error %u\n", e); });
        ArduinoOTA.begin();
      }
      Serial.printf("wifi: %s at %s, rssi %d dBm\n", netSsid, WiFi.localIP().toString().c_str(), WiFi.RSSI());
    } else {
      Serial.println("wifi: lost");
      netStart = millis();
    }
  }
  if (!up) {
#ifdef HOME_SSID
    if (millis() - netStart > HOME_WAIT_MS) {   // alternate home <-> hotspot until one connects
      bool home = netSsid == (const char *)WIFI_SSID;
      netSsid = home ? HOME_SSID : WIFI_SSID;
      WiFi.disconnect();
      WiFi.begin(netSsid, home ? HOME_PASS : WIFI_PASS);
      netStart = millis();
      Serial.printf("wifi: trying %s\n", netSsid);
    }
#endif
    return;
  }
  ArduinoOTA.handle();
  int n;
  while ((n = udp.parsePacket()) > 0) {
    char b[96];
    int k = udp.read((uint8_t *)b, sizeof(b) - 1);
    if (k <= 0) continue;
    b[k] = 0;
    piIp = udp.remoteIP(); piPort = udp.remotePort(); piKnown = true;
    if (b[0] != '#') continue;          // "@" keepalive: only marks the Pi
    char *sp = strchr(b, ' ');
    uint16_t cn = (uint16_t)atoi(b + 1);
    if (cn == lastCmdN) continue;       // a resend of a command that already ran
    lastCmdN = cn;
    String c = sp ? String(sp + 1) : String("");
    c.trim();
    if (c.length()) { con = &udpOut; handle(c); }
  }
  if (millis() - lastHello > 1000) {   // always: a restarted Pi program finds the C3 again
    lastHello = millis();
    udp.beginPacket(IPAddress(255, 255, 255, 255), UDP_PORT + 1);
    udp.print("C3HELLO");
    udp.endPacket();
  }
}

void sendState() {
  static uint16_t seq = 0;
  uint8_t fr[FRAME_LEN];
  buildFrame(fr, seq);
  seq++;
  udpFrame(fr);
  if (spiBusy) return;   // the Pi hasn't taken the last one (or no Pi on the SPI pins): skip
  memcpy(spiTx, fr, FRAME_LEN);
  spiTextN = spiOut.peek(spiTx + FRAME_LEN + 1, TEXT_MAX);
  spiTx[FRAME_LEN] = spiTextN;
  memset(spiTx + FRAME_LEN + 1 + spiTextN, 0, TEXT_MAX - spiTextN);
  memset(spiRx, 0, SPI_LEN);
  spiT = {}; spiT.length = SPI_LEN * 8; spiT.tx_buffer = spiTx; spiT.rx_buffer = spiRx;
  if (spi_slave_queue_trans(SPI2_HOST, &spiT, 0) == ESP_OK) spiBusy = true;
}

void setup() {
  Serial.begin(115200);
  spiBegin();
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  imuOk = imuInit();
  ledcAttach(PIN_SERVO, servoHz, SERVO_BITS);
  ledcWrite(PIN_SERVO, 0);   // no pulses until 'p': the servo stays where it is
  ledcAttach(PIN_PAN, panHz, SERVO_BITS);
  setEnable(false);   // pan limp until e1
  netBegin();
  delay(1500);
  con->println("pan_jog ready (servo pan). e1 = pan to 0 (1500 us), then j 10 / g -30; t 0 for tilt");
  status();
}

void loop() {
  static bool marked = false;
  if (!marked && millis() > 10000) { marked = true; esp_ota_mark_app_valid_cancel_rollback(); }
  netPoll();   // Wi-Fi: OTA, commands from the Pi over UDP
  spiPoll();   // commands from the Pi, same text as over USB
  static unsigned long lastTx = 0;
  unsigned long tx = micros();
  if (tx - lastTx >= 10000) {   // 100 Hz without drift; after a long stall (setup) restart instead of bursting
    lastTx = tx - lastTx > 20000 ? tx : lastTx + 10000;
    sendState();
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { con = &Serial; handle(line); line = ""; }
    else line += ch;
  }

  unsigned long now = micros();
  if (stream && now - lastStream > 200000) {   // 5 Hz; an I2C read at 400 kHz takes ~0.1 ms
    lastStream = now; float a = readEnc();
    con->printf("steps %.2f  enc %.2f\n", deg(pos), a);
  }
  if (imuOk && now - lastCtl >= 5000) control(now);
  if (!imuOk) imuRetry(millis());
  if (dbg && now - lastDbg > 50000) {
    lastDbg = now;
    con->printf("pitch %+6.1f  tiltcmd %+6.1f  yaw %+7.1f  pan %+7.1f  hold %d\n", pitch, tiltCmd, yaw, deg(pos), hold);
  }
  static unsigned long lastImu = 0;
  if (imuStream && now - lastImu > 200000) { lastImu = now; imuPrint(); }
  static bool wasVel = false;
  bool velMode = hold >= 2 && enabled && kf > 0;
  if (velMode != wasVel) { wasVel = velMode; vel = 0; vcmd = 0; baseRate = 0; v = 0; target = pos; lastUpd = now; }
  if (velMode) { velStep(now); return; }
  long togo = target - pos;
  if (togo == 0) { v = 0; lastUpd = now; return; }

  // trapezoid: speed up to vmax, slow down so v^2 / 2a fits in the distance left
  float dt = (now - lastUpd) * 1e-6; lastUpd = now;
  float vstop = sqrtf(2 * acc * fabsf(deg(togo)));
  float vwant = fminf(vmax, vstop);
  if (v < vwant) v = fminf(vwant, v + acc * dt); else v = vwant;
  float vmin = 2.0;  // deg/s, so the last steps don't take forever
  float vs = fmaxf(v, vmin);

  unsigned long period = (unsigned long)(1e6 / (vs * STEPS_PER_DEG));
  if (now - lastStep >= period) {
    lastStep = now;
    pos += togo > 0 ? 1 : -1;
    panWrite();
    if (pos == target) con->printf("at %.2f\n", deg(pos));
  }
}
