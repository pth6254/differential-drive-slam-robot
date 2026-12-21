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
