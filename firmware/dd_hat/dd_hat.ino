/*
 * dd_hat : Waveshare General Driver for Robots (ESP32) + ST3215 버스 서보 바퀴 2개
 *
 * dd_base/base_driver 와 USB / GPIO UART 115200 bps, 한 줄에 JSON 하나로 통신한다.
 *
 * 받는 명령
 *   {"T":13,"X":0.1,"Z":0.3}              속도 (m/s, rad/s). 0.5 초 끊기면 정지
 *   {"T":4,"st":"NAV","ip":"192.168.0.34","ldr":6,"txt":"GOAL 1.4m"}
 *                                         OLED 에 보일 ROS 쪽 정보. 1 초마다 보낸다 (4 초 끊기면 ROS LOST)
 *   {"T":-3}                              ROS 정상 종료 (OLED 를 WAIT ROS 로)
 *   {"T":136,"cmd":500}                   명령 끊김 정지 시간 (ms, 100~3000)
 *   {"T":910,"wheel_d":0.15,"track":0.35,"idl":1,"idr":2,"dirl":1,"dirr":-1,"vmax":3000,"cells":3}
 *                                         설정 변경 + 보드에 저장 (필요한 항목만 보내도 된다)
 *   {"T":911}                             설정 조회
 *   {"T":920}                             서보 찾기 (ID 1~20). 바퀴는 멈춘다
 *   {"T":501,"raw":1,"new":2}             서보 ID 변경. 서보를 하나만 꽂고 쓴다
 *
 * 보내는 것 (50 Hz)
 *   {"T":1001,"ms":..,"sl":1,"sr":1,"L","R" (m/s),"odl","odr" (누적 cm),"v" (0.01 V),"ax".."gz"}
 *   - 서보가 하나라도 응답하지 않으면 odl/odr 를 뺀다 (0 으로 속이지 않는다)
 *   - ax..az: 8192 = 1 g,  gx..gz: 16.4 = 1 deg/s (정지 중에 구한 영점을 뺀 값)
 */
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <Wire.h>
#include "dd_logic.h"

// ---------------------------------------------------------------- 핀 / 주소 (Waveshare ugv_config.h)
const int SERVO_RX = 18, SERVO_TX = 19, I2C_SDA = 32, I2C_SCL = 33;
const uint8_t OLED_ADDR = 0x3C, INA219_ADDR = 0x42;
// ST3215 레지스터
const uint8_t REG_ID = 5, REG_MODE = 33, REG_TORQUE = 40, REG_ACC = 41, REG_SPEED = 46, REG_LOCK = 55, REG_POS = 56;
const uint8_t INST_PING = 1, INST_READ = 2, INST_WRITE = 3, INST_SYNC = 0x83, ID_ALL = 0xFE;
const uint8_t WHEEL_ACC = 50;                   // x100 step/s^2 (지름 0.065 m 에서 약 0.25 m/s^2)
const uint32_t PERIOD_MS = 20;                  // 50 Hz

struct Config {
  float wheelD = 0.065f, track = 0.19f;         // m. 실측 (바퀴 지름, 바퀴 중앙 간 간격)
  int idL = 1, idR = 2, dirL = -1, dirR = 1;    // 전진할 때 왼쪽 서보는 - , 오른쪽은 + 로 돈다
  int cells = 3;                                // 리튬 배터리 직렬 셀 수 (3S: 11.1 V, 완충 12.6 V)
  float vmax = 3000;                            // step/s (ST3215 12 V 무부하 약 45 rpm = 3072)
} cfg;

struct Wheel {
  bool online = false;
  bool hasPos = false;
  int32_t lastPos = 0;
  uint32_t lastMs = 0;
  double steps = 0;                             // 누적 (전진 +)
  float speed = 0;                              // step/s (전진 +)
  uint8_t misses = 0;
} wl, wr;

Preferences prefs;
Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000UL, 400000UL);
bool oledOk = false;
ScreenInput scr;                                // ROS 가 보낸 정보와 화면에 쓸 값
uint32_t rosMs = 0;

float cmdV = 0, cmdW = 0;
uint32_t cmdMs = 0, cmdTimeout = 500;
bool moving = false;

uint8_t imuAddr = 0;
float gyroBias[3] = {0, 0, 0};
bool biasReady = false;

char rx[256];
size_t rxLen = 0;
bool rxSkip = false;

// ================================================================ 서보 버스
void servoSend(uint8_t id, uint8_t inst, const uint8_t *data, uint8_t n) {
  uint8_t pkt[32];
  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, buildPacket(pkt, id, inst, data, n));
  Serial1.flush();
}

bool servoReply(uint8_t id, uint8_t *out, uint8_t n, uint32_t timeoutMs = 5) {
  uint8_t buf[48];
  size_t len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 <= timeoutMs && len < sizeof(buf)) {
    if (!Serial1.available()) continue;
    buf[len++] = Serial1.read();
    const uint8_t *p = findReply(buf, len, id, n);
    if (p) {
      if (n) memcpy(out, p, n);
      return true;
    }
  }
  return false;
}

bool servoPing(uint8_t id) {
  servoSend(id, INST_PING, nullptr, 0);
  return servoReply(id, nullptr, 0);
}

bool servoRead(uint8_t id, uint8_t reg, uint8_t *out, uint8_t n) {
  uint8_t d[2] = {reg, n};
  servoSend(id, INST_READ, d, 2);
  return servoReply(id, out, n);
}

bool servoWrite(uint8_t id, uint8_t reg, uint8_t value) {
  uint8_t d[2] = {reg, value};
  servoSend(id, INST_WRITE, d, 2);
  return id == ID_ALL || servoReply(id, nullptr, 0, 20);
}

void putSpeed(uint8_t *p, int32_t s) {
  uint16_t v = min((int32_t)abs(s), (int32_t)32767);
  if (s < 0) v |= 0x8000;
  p[0] = v & 0xff;
  p[1] = v >> 8;
}

void sendWheels(float l, float r) {             // 두 바퀴에 동시에 (sync write)
  uint8_t d[8] = {REG_SPEED, 2, (uint8_t)cfg.idL, 0, 0, (uint8_t)cfg.idR, 0, 0};
  putSpeed(d + 3, lroundf(l) * cfg.dirL);
  putSpeed(d + 6, lroundf(r) * cfg.dirR);
  servoSend(ID_ALL, INST_SYNC, d, sizeof(d));
}

void stopAll() {                                // ID 와 상관없이 버스의 모든 서보 정지
  uint8_t d[3] = {REG_SPEED, 0, 0};
  servoSend(ID_ALL, INST_WRITE, d, 3);
  cmdV = cmdW = 0;
  moving = false;
}

// 바퀴로 쓸 준비: 속도 0, 연속 회전 모드, 토크 켜기
bool wheelInit(uint8_t id) {
  uint8_t mode;
  if (!servoPing(id)) return false;
  uint8_t zero[3] = {REG_SPEED, 0, 0};
  servoSend(id, INST_WRITE, zero, 3);
  if (!servoReply(id, nullptr, 0, 20)) return false;
  if (!servoRead(id, REG_MODE, &mode, 1)) return false;
  if (mode != 1) {                              // EPROM 이라 다를 때만 쓴다
    if (!servoWrite(id, REG_LOCK, 0)) return false;
    bool ok = servoWrite(id, REG_MODE, 1);
    delay(10);
    servoWrite(id, REG_LOCK, 1);
    if (!ok || !servoRead(id, REG_MODE, &mode, 1) || mode != 1) return false;
  }
  return servoWrite(id, REG_ACC, WHEEL_ACC) && servoWrite(id, REG_TORQUE, 1);
}

void wheelUpdate(Wheel &w, uint8_t id, int dir) {
  uint8_t d[4];
  uint32_t now = millis();
  if (!w.online) return;
  if (!servoRead(id, REG_POS, d, 4)) {
    if (++w.misses >= 5) {
      w.online = w.hasPos = false;
      w.speed = 0;
    }
    return;
  }
  w.misses = 0;
  int32_t pos = decodeSigned(d[0], d[1]);
  if (w.hasPos && now - w.lastMs < 400) w.steps += stepDelta(pos, w.lastPos) * dir;
  w.speed = decodeSigned(d[2], d[3]) * dir;
  w.lastPos = pos;
  w.lastMs = now;
  w.hasPos = true;
}

// ================================================================ I2C 센서
bool i2cAck(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void imuInit() {                                // QMI8658
  for (uint8_t a : {0x6B, 0x6A}) {
    uint8_t id = 0;
    if (!i2cRead(a, 0x00, &id, 1) || id != 0x05) continue;
    i2cWrite(a, 0x08, 0x00);                    // CTRL7: 끄고 설정
    i2cWrite(a, 0x02, 0x60);                    // CTRL1: 주소 자동 증가 (공식 코드와 같은 값)
    i2cWrite(a, 0x03, 0x15);                    // CTRL2: 가속도 ±4 g, 250 Hz
    i2cWrite(a, 0x04, 0x55);                    // CTRL3: 자이로 ±512 dps, 250 Hz
    i2cWrite(a, 0x06, 0x77);                    // CTRL5: 저역통과 필터
    if (i2cWrite(a, 0x08, 0x03)) imuAddr = a;   // CTRL7: 가속도 + 자이로 켜기
    return;
  }
}

bool imuRead(float acc[3], float gyr[3]) {
  uint8_t b[12];
  if (!imuAddr || !i2cRead(imuAddr, 0x35, b, 12)) return false;
  for (int i = 0; i < 3; i++) {
    acc[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8);                          // 8192 LSB/g
    gyr[i] = (int16_t)(b[6 + 2 * i] | b[7 + 2 * i] << 8) * (16.4f / 64.0f);    // 64 -> 16.4 LSB/dps
  }
  return true;
}

// 완전히 멈춰 있는 1 초 동안의 평균을 자이로 영점으로 쓴다
void updateGyroBias(const float g[3], bool still) {
  static int n = 0;
  static double sum[3], sq[3];
  if (!still) n = 0;
  if (n == 0) for (int i = 0; i < 3; i++) sum[i] = sq[i] = 0;
  if (!still) return;
  for (int i = 0; i < 3; i++) {
    sum[i] += g[i];
    sq[i] += (double)g[i] * g[i];
  }
  if (++n < 50) return;
  bool ok = true;
  float mean[3];
  for (int i = 0; i < 3; i++) {
    mean[i] = sum[i] / n;
    double var = sq[i] / n - (double)mean[i] * mean[i];
    float limit = biasReady ? 0.3f * 16.4f : 10.0f * 16.4f;                    // 처음 10 dps, 이후 0.3 dps 이내만
    if (var > sq16(0.3f) || fabsf(mean[i] - gyroBias[i]) > limit) ok = false;
  }
  if (ok) {
    for (int i = 0; i < 3; i++) gyroBias[i] = biasReady ? gyroBias[i] * 0.8f + mean[i] * 0.2f : mean[i];
    biasReady = true;
  }
  n = 0;
}
double sq16(float dps) { return (double)dps * 16.4 * dps * 16.4; }

// ================================================================ OLED
// 화면이 늦게 켜지거나 나중에 꽂혀도 잡히게 계속 찾는다
void oledCheck() {
  bool ack = i2cAck(OLED_ADDR);
  if (ack && !oledOk && oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false)) {
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextWrap(false);
    oled.setRotation(2);                        // 화면이 거꾸로 달려 있다
    oledOk = true;
  } else if (!ack) {
    oledOk = false;
  }
}

// 글자 한 칸은 6 x 8 px (오른쪽 1 px 은 빈칸). size 2 면 12 x 16
int textWidth(const char *t, int size) { return strlen(t) ? (6 * (int)strlen(t) - 1) * size : 0; }

void drawText(const char *t, int x, int y, int size = 1, uint16_t color = SSD1306_WHITE) {
  oled.setTextSize(size);
  oled.setTextColor(color);
  oled.setCursor(x, y);
  oled.print(t);
}
void drawCenter(const char *t, int y, int size = 1, uint16_t c = SSD1306_WHITE) { drawText(t, (128 - textWidth(t, size)) / 2, y, size, c); }
void drawRight(const char *t, int y) { drawText(t, 128 - textWidth(t, 1), y); }

void drawBattery(int x, int y, int pct) {       // 22 x 10 px
  oled.drawRoundRect(x, y, 20, 10, 2, SSD1306_WHITE);
  oled.fillRect(x + 20, y + 3, 2, 4, SSD1306_WHITE);
  if (pct > 0) oled.fillRect(x + 2, y + 2, max(1, 16 * pct / 100), 6, SSD1306_WHITE);
}

void oledFlush() {
  static Screen shown;
  static bool drawn = false;
  if (!oledOk) {
    drawn = false;
    return;
  }
  scr.ms = millis();
  scr.cells = cfg.cells;
  scr.sl = wl.online;
  scr.sr = wr.online;
  scr.rosAlive = scr.rosSeen && scr.ms - rosMs < 4000;
  Screen s = makeScreen(scr);
  if (drawn && sameScreen(s, shown)) return;
  oled.clearDisplay();
  if (s.alarm) {
    // 위: 흰 띠에 경고 삼각형 + 큰 글자
    int x = (128 - 18 - textWidth(s.title, 2)) / 2;
    oled.fillRect(0, 0, 128, 23, SSD1306_WHITE);
    oled.fillTriangle(x, 19, x + 14, 19, x + 7, 3, SSD1306_BLACK);
    drawText("!", x + 5, 10);
    drawText(s.title, x + 18, 4, 2, SSD1306_BLACK);
    drawCenter(s.hint, 32);
    drawRight(s.volt, 55);
  } else {
    // 위: 배터리
    char pct[6] = "--";
    if (s.pct >= 0) snprintf(pct, sizeof(pct), "%d%%", s.pct);
    drawBattery(0, 0, s.pct);
    drawText(pct, 26, 1);
    drawRight(s.volt, 1);
    oled.drawFastHLine(0, 12, 128, SSD1306_WHITE);
    // 가운데: 상태 (움직이는 중이면 흰 바탕)
    if (s.active) {
      int w = textWidth(s.state, 2) + 14;
      oled.fillRoundRect((128 - w) / 2, 15, w, 21, 4, SSD1306_WHITE);
    }
    drawCenter(s.state, 18, 2, s.active ? SSD1306_BLACK : SSD1306_WHITE);
    drawCenter(s.detail, 40);
    drawRight(s.lidar, 55);
  }
  // 아래: IP (두 화면 공통)
  oled.drawFastHLine(0, 50, 128, SSD1306_WHITE);
  drawText(s.ip, 0, 55);
  oled.display();
  shown = s;
  drawn = true;
}

// ================================================================ 설정
void loadConfig() {
  prefs.begin("dd_hat", false);
  cfg.wheelD = prefs.getFloat("wheel_d", cfg.wheelD);
  cfg.track = prefs.getFloat("track", cfg.track);
  cfg.idL = prefs.getInt("idl", cfg.idL);
  cfg.idR = prefs.getInt("idr", cfg.idR);
  cfg.dirL = prefs.getInt("dirl", cfg.dirL);
  cfg.dirR = prefs.getInt("dirr", cfg.dirR);
  cfg.vmax = prefs.getFloat("vmax", cfg.vmax);
  cfg.cells = prefs.getInt("cells", cfg.cells);
}

void printConfig() {
  Serial.printf("{\"T\":911,\"fw\":\"dd_hat\",\"ver\":3,\"wheel_d\":%.4f,\"track\":%.4f,\"idl\":%d,\"idr\":%d,"
                "\"dirl\":%d,\"dirr\":%d,\"vmax\":%.0f,\"max_mps\":%.3f,\"cells\":%d,\"imu\":%d,\"oled\":%d}\n",
                cfg.wheelD, cfg.track, cfg.idL, cfg.idR, cfg.dirL, cfg.dirR, cfg.vmax,
                cfg.vmax / STEPS_PER_REV * M_PI * cfg.wheelD, cfg.cells, imuAddr != 0, oledOk);
}

void setConfig(const char *s) {
  Config c = cfg;
  float f;
  if (jsonNum(s, "wheel_d", f)) c.wheelD = f;
  if (jsonNum(s, "track", f)) c.track = f;
  if (jsonNum(s, "idl", f)) c.idL = f;
  if (jsonNum(s, "idr", f)) c.idR = f;
  if (jsonNum(s, "dirl", f)) c.dirL = f;
  if (jsonNum(s, "dirr", f)) c.dirR = f;
  if (jsonNum(s, "vmax", f)) c.vmax = f;
  if (jsonNum(s, "cells", f)) c.cells = f;
  if (c.wheelD < 0.02f || c.wheelD > 0.5f || c.track < 0.05f || c.track > 1.5f || c.vmax < 100 || c.vmax > 4000 ||
      c.idL < 1 || c.idL > 253 || c.idR < 1 || c.idR > 253 || c.idL == c.idR || abs(c.dirL) != 1 || abs(c.dirR) != 1 ||
      c.cells < 2 || c.cells > 6) {
    Serial.println("{\"T\":-910,\"err\":\"range\"}");
    return;
  }
  stopAll();
  cfg = c;
  prefs.putFloat("wheel_d", c.wheelD);
  prefs.putFloat("track", c.track);
  prefs.putInt("idl", c.idL);
  prefs.putInt("idr", c.idR);
  prefs.putInt("dirl", c.dirL);
  prefs.putInt("dirr", c.dirR);
  prefs.putFloat("vmax", c.vmax);
  prefs.putInt("cells", c.cells);
  wl = Wheel();
  wr = Wheel();
  printConfig();
}

void scanServos() {
  stopAll();
  Serial.print("{\"T\":920,\"ids\":[");
  bool first = true;
  for (int id = 1; id <= 20; id++) {
    if (!servoPing(id)) continue;
    Serial.printf(first ? "%d" : ",%d", id);
    first = false;
  }
  Serial.println("]}");
}

void changeId(int from, int to) {
  const char *err = nullptr;
  stopAll();
  if (from < 1 || from > 253 || to < 1 || to > 253 || from == to) err = "range";
  else if (!servoPing(from)) err = "no_servo";
  else if (servoPing(to)) err = "taken";
  else {
    servoWrite(from, REG_LOCK, 0);
    servoWrite(from, REG_ID, to);
    delay(10);
    servoWrite(to, REG_LOCK, 1);
    if (!servoPing(to)) err = "verify";
  }
  wl = Wheel();
  wr = Wheel();
  if (err) Serial.printf("{\"T\":-501,\"err\":\"%s\"}\n", err);
  else Serial.printf("{\"T\":501,\"raw\":%d,\"new\":%d}\n", from, to);
}

// ================================================================ 명령 처리
void handle(const char *s) {
  float t, a, b;
  if (!jsonNum(s, "T", t)) return;
  switch ((int)t) {
    case 13:
      if (!jsonNum(s, "X", a) || !jsonNum(s, "Z", b)) return;     // 깨진 줄은 버린다
      cmdV = a;
      cmdW = b;
      cmdMs = millis();
      moving = (a != 0 || b != 0);
      driveWheels();
      break;
    case 4:
      jsonStr(s, "st", scr.state, sizeof(scr.state));
      jsonStr(s, "ip", scr.ip, sizeof(scr.ip));
      jsonStr(s, "txt", scr.text, sizeof(scr.text));
      if (jsonNum(s, "ldr", a)) scr.lidar = a;
      scr.rosSeen = true;
      rosMs = millis();
      break;
    case -3: scr.rosSeen = false; break;
    case 136:
      if (jsonNum(s, "cmd", a)) cmdTimeout = constrain((int)a, 100, 3000);
      break;
    case 910: setConfig(s); break;
    case 911: printConfig(); break;
    case 920: scanServos(); break;
    case 501:
      if (jsonNum(s, "raw", a) && jsonNum(s, "new", b)) changeId(a, b);
      break;
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      rx[rxLen] = 0;
      if (rxLen && !rxSkip) handle(rx);
      rxLen = 0;
      rxSkip = false;
    } else if (rxLen < sizeof(rx) - 1) {
      rx[rxLen++] = c;
    } else {
      rxSkip = true;                            // 너무 긴 줄은 통째로 버린다
    }
  }
}

// 한쪽 바퀴만 살아 있으면 제멋대로 돌게 되므로 둘 다 응답할 때만 움직인다
void driveWheels() {
  float l = 0, r = 0;
  if (moving && wl.online && wr.online) wheelSpeeds(cmdV, cmdW, cfg.wheelD, cfg.track, cfg.vmax, l, r);
  sendWheels(l, r);
}

// ================================================================ 메인
void setup() {
  Serial.setTxBufferSize(1024);
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, SERVO_RX, SERVO_TX);
  stopAll();                                    // 주행 중 ESP32 만 재부팅됐으면 서보가 계속 돌고 있다
  loadConfig();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(10);
  imuInit();
  oledCheck();
  printConfig();
}

void loop() {
  static uint32_t lastTick = 0, lastRetry = 0, lastOled = 0, lastOledCheck = 0;
  readSerial();
  uint32_t now = millis();

  if (moving && now - cmdMs > cmdTimeout) {     // 명령이 끊김
    cmdV = cmdW = 0;
    moving = false;
    driveWheels();
  }

  if (now - lastRetry >= 500 && !(wl.online && wr.online)) {
    lastRetry = now;
    if (!wl.online) wl.online = wheelInit(cfg.idL);
    if (!wr.online) wr.online = wheelInit(cfg.idR);
  }

  if (now - lastTick >= PERIOD_MS) {
    lastTick = now;
    wheelUpdate(wl, cfg.idL, cfg.dirL);
    wheelUpdate(wr, cfg.idR, cfg.dirR);
    driveWheels();                              // 매 주기 다시 보내 한 번 유실돼도 회복된다
    sendFeedback(now);
  }

  if (now - lastOledCheck >= 2000) {
    lastOledCheck = now;
    oledCheck();
  }
  if (now - lastOled >= 200) {
    lastOled = now;
    oledFlush();
  }
}

void sendFeedback(uint32_t now) {
  const float cmPerStep = (float)M_PI * cfg.wheelD * 100.0f / STEPS_PER_REV;
  char out[320];
  int n = snprintf(out, sizeof(out), "{\"T\":1001,\"ms\":%lu,\"sl\":%d,\"sr\":%d", (unsigned long)now, wl.online, wr.online);
  if (wl.online && wr.online && wl.hasPos && wr.hasPos) {
    n += snprintf(out + n, sizeof(out) - n, ",\"L\":%.3f,\"R\":%.3f,\"odl\":%.3f,\"odr\":%.3f",
                  wl.speed * cmPerStep / 100, wr.speed * cmPerStep / 100, wl.steps * cmPerStep, wr.steps * cmPerStep);
  }
  uint8_t b[2];
  if (i2cRead(INA219_ADDR, 0x02, b, 2)) {       // 버스 전압 4 mV/LSB
    float v = ((b[0] << 8 | b[1]) >> 3) * 0.004f;
    n += snprintf(out + n, sizeof(out) - n, ",\"v\":%d", (int)lroundf(v * 100));
    scr.volt = scr.volt < 0 || fabsf(v - scr.volt) > 2 ? v : scr.volt + (v - scr.volt) * 0.02f;   // 화면용 (약 1 초 평균)
  } else {
    scr.volt = -1;
  }
  float a[3], g[3];
  if (imuRead(a, g)) {
    updateGyroBias(g, !moving && fabsf(wl.speed) < 5 && fabsf(wr.speed) < 5);
    n += snprintf(out + n, sizeof(out) - n, ",\"ax\":%.0f,\"ay\":%.0f,\"az\":%.0f,\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f",
                  a[0], a[1], a[2], g[0] - gyroBias[0], g[1] - gyroBias[1], g[2] - gyroBias[2]);
  }
  snprintf(out + n, sizeof(out) - n, "}");
  Serial.println(out);
}
