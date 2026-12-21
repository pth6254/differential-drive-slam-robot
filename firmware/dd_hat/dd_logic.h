// 하드웨어와 무관한 계산 (PC 에서 firmware/test 로 검증한다)
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const int STEPS_PER_REV = 4096;          // ST3215 엔코더 한 바퀴

// ---------------------------------------------------------------- JSON (한 줄, 1단계 객체만)
inline const char *jsonValue(const char *s, const char *key) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(s, pat);
  if (!p) return nullptr;
  p += strlen(pat);
  while (*p == ' ') p++;
  if (*p != ':') return nullptr;
  p++;
  while (*p == ' ') p++;
  return p;
}

inline bool jsonNum(const char *s, const char *key, float &out) {
  const char *p = jsonValue(s, key);
  if (!p) return false;
  if (*p == '"') p++;                           // "T":"13" 처럼 문자열로 온 숫자도 허용
  char *end;
  float v = strtof(p, &end);
  if (end == p || !isfinite(v)) return false;
  out = v;
  return true;
}

inline bool jsonStr(const char *s, const char *key, char *out, size_t n) {
  const char *p = jsonValue(s, key);
  if (!p || *p != '"') return false;
  p++;
  size_t i = 0;
  while (*p && *p != '"') {
    if (*p == '\\' && p[1]) p++;
    if (i + 1 < n) out[i++] = *p;
    p++;
  }
  out[i] = 0;
  return *p == '"';
}

// ---------------------------------------------------------------- 엔코더 / 기구학
// 0~4095 로 도는 위치의 변화량. 두 번 읽는 사이 반 바퀴 미만으로 돌았다고 본다.
inline int32_t stepDelta(int32_t now, int32_t last) {
  return ((now - last + STEPS_PER_REV / 2) & (STEPS_PER_REV - 1)) - STEPS_PER_REV / 2;
}

inline int32_t decodeSigned(uint8_t lo, uint8_t hi) {   // bit15 = 부호
  int32_t v = lo | ((hi & 0x7f) << 8);
  return (hi & 0x80) ? -v : v;
}

// (v m/s, w rad/s) -> 좌우 바퀴 속도 (step/s). 서보 한계를 넘으면 회전 반경이 유지되게 같은 비율로 줄인다.
inline void wheelSpeeds(float v, float w, float wheelD, float track, float vmax, float &l, float &r) {
  float k = STEPS_PER_REV / ((float)M_PI * wheelD);
  l = (v - w * track / 2) * k;
  r = (v + w * track / 2) * k;
  float m = fmaxf(fabsf(l), fabsf(r));
  if (m > vmax) {
    l *= vmax / m;
    r *= vmax / m;
  }
}

// ---------------------------------------------------------------- 서보 패킷 (FF FF ID LEN INST ... SUM)
inline size_t buildPacket(uint8_t *out, uint8_t id, uint8_t inst, const uint8_t *data, uint8_t n) {
  out[0] = out[1] = 0xff;
  out[2] = id;
  out[3] = n + 2;
  out[4] = inst;
  uint8_t sum = id + out[3] + inst;
  for (uint8_t i = 0; i < n; i++) sum += (out[5 + i] = data[i]);
  out[5 + n] = ~sum;
  return n + 6;
}

// buf 안에서 id 의 응답(데이터 n 바이트)을 찾는다. 없거나 체크섬이 틀리면 nullptr.
inline const uint8_t *findReply(const uint8_t *buf, size_t len, uint8_t id, uint8_t n) {
  for (size_t i = 0; i + n + 6 <= len; i++) {
    if (buf[i] != 0xff || buf[i + 1] != 0xff || buf[i + 2] != id || buf[i + 3] != n + 2) continue;
    uint8_t sum = 0;
    for (size_t k = 2; k < (size_t)n + 5; k++) sum += buf[i + k];
    if ((uint8_t)~sum == buf[i + n + 5]) return buf + i + 5;
  }
  return nullptr;
}

// ---------------------------------------------------------------- OLED 화면 내용 (128x64: 작은 글자 21칸 x 4줄)
// 리튬 배터리 잔량(대략). 셀 하나의 전압으로 계산한다
inline int batteryPercent(float v, int cells) {
  static const float T[][2] = {{3.30f, 0}, {3.50f, 10}, {3.60f, 20}, {3.70f, 40}, {3.80f, 55},
                               {3.90f, 70}, {4.00f, 82}, {4.10f, 92}, {4.20f, 100}};
  const int n = sizeof(T) / sizeof(T[0]);
  float c = v / cells;
  if (c <= T[0][0]) return 0;
  for (int i = 1; i < n; i++) {
    if (c < T[i][0]) return lroundf(T[i - 1][1] + (c - T[i - 1][0]) / (T[i][0] - T[i - 1][0]) * (T[i][1] - T[i - 1][1]));
  }
  return 100;
}

struct ScreenInput {
  uint32_t ms = 0;                              // 켜진 뒤 시간
  float volt = -1;                              // V. 음수 = 전압 센서 없음
  int cells = 3;
  bool sl = false, sr = false;                  // 왼쪽 / 오른쪽 서보
  bool rosSeen = false, rosAlive = false;       // ROS 가 한 번이라도 연결됐나 / 지금 살아 있나
  int lidar = -1;                               // Hz. -1 = 아직 못 봄, 0 = 끊김
  char state[9] = "", ip[17] = "", text[22] = "";
};

// 화면에 그릴 내용. 그리는 코드는 dd_hat.ino 의 oledFlush()
//   평소:  [배터리 아이콘] 80%          12.2V      경고:  ██ /!\ NO 12V ██  (흰 띠, 검은 큰 글자)
//          ──────────────────────────────                  CHECK BATTERY/SWITCH
//                   READY  (큰 글자)
//               X+1.20 Y-0.35 +90                   ──────────────────────────────
//          ──────────────────────────────           192.168.0.34            0.0V
//          192.168.0.34           LDR 6Hz
struct Screen {
  bool alarm = false;
  char title[11] = "", hint[22] = "";           // 경고 화면
  int pct = -1;                                 // 배터리 %. -1 = 모름
  char volt[8] = "";
  char state[9] = "";                           // 큰 글자 (8칸)
  bool active = false;                          // 움직이는 중: 상태를 흰 바탕에 검은 글자로
  char detail[22] = "";
  char ip[17] = "", lidar[10] = "";
};

inline bool sameScreen(const Screen &a, const Screen &b) {
  return a.alarm == b.alarm && a.pct == b.pct && a.active == b.active && !strcmp(a.title, b.title) &&
         !strcmp(a.hint, b.hint) && !strcmp(a.volt, b.volt) && !strcmp(a.state, b.state) &&
         !strcmp(a.detail, b.detail) && !strcmp(a.ip, b.ip) && !strcmp(a.lidar, b.lidar);
}

inline bool findAlarm(const ScreenInput &in, Screen &out) {
  const char *title = nullptr, *hint = "";
  if (in.ms < 5000) return false;               // 켜지는 중에는 경고하지 않는다
  if (in.volt >= 0 && in.volt < 5 && !(in.sl && in.sr)) title = "NO 12V", hint = "CHECK BATTERY/SWITCH";
  else if (in.volt >= 5 && in.volt < in.cells * 3.4f) title = "LOW BAT", hint = "CHARGE NOW";
  else if (!in.sl && !in.sr) title = "NO SERVO", hint = "CHECK SERVO CABLE";
  else if (!in.sl) title = "NO SERVO", hint = "CHECK LEFT WHEEL";
  else if (!in.sr) title = "NO SERVO", hint = "CHECK RIGHT WHEEL";
  else if (in.rosSeen && !in.rosAlive) title = "ROS LOST", hint = "CHECK RASPBERRY PI";
  else if (in.rosAlive && in.lidar == 0) title = "NO LIDAR", hint = "CHECK LIDAR USB";
  if (!title) return false;
  out.alarm = true;
  snprintf(out.title, sizeof(out.title), "%s", title);
  snprintf(out.hint, sizeof(out.hint), "%s", hint);
  return true;
}

// 문제가 있으면 경고와 평소 화면을 3 초씩 번갈아 보여 준다. IP 와 전압은 두 화면 모두에 나온다
inline Screen makeScreen(const ScreenInput &in) {
  Screen s;
  if (in.volt >= 5) s.pct = batteryPercent(in.volt, in.cells);
  if (in.volt >= 0) snprintf(s.volt, sizeof(s.volt), "%.1fV", fminf(in.volt, 99));
  snprintf(s.ip, sizeof(s.ip), "%s", in.ip);    // ROS 가 꺼져도 마지막 IP 는 남긴다
  if ((in.ms / 3000) % 2 == 0 && findAlarm(in, s)) return s;
  snprintf(s.state, sizeof(s.state), "%s", in.rosAlive ? in.state : in.ms < 5000 ? "STARTING" : "WAIT ROS");
  if (!in.rosAlive) {
    snprintf(s.detail, sizeof(s.detail), "SERVO L:%s R:%s", in.sl ? "OK" : "--", in.sr ? "OK" : "--");
    return s;
  }
  s.active = strcmp(in.state, "READY") != 0;
  snprintf(s.detail, sizeof(s.detail), "%s", in.text);
  const char *label = strlen(in.ip) <= 13 ? "LDR " : "";    // IP 가 길면 숫자만
  if (in.lidar >= 0) snprintf(s.lidar, sizeof(s.lidar), "%s%dHz", label, (int)(uint8_t)(in.lidar > 99 ? 99 : in.lidar));
  else snprintf(s.lidar, sizeof(s.lidar), "LDR --");
  return s;
}
