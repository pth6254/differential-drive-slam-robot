// g++ -std=c++17 -Wall -o /tmp/test_logic firmware/test/test_logic.cpp && /tmp/test_logic
#undef NDEBUG
#include <cassert>
#include <cmath>
#include "../dd_hat/dd_logic.h"

static bool near(float a, float b, float e = 1e-2f) { return std::fabs(a - b) < e; }

int main() {
  float f;
  char s[22];
  // JSON: base_driver 가 실제로 보내는 형식
  assert(jsonNum("{\"T\":13,\"X\":-0.2,\"Z\":0.5}", "X", f) && near(f, -0.2f));
  assert(jsonNum("{\"T\":\"13\",\"X\":0}", "T", f) && f == 13);
  assert(jsonNum("{\"T\": -3}", "T", f) && f == -3);
  assert(!jsonNum("{\"T\":13,\"X\":}", "X", f));
  assert(!jsonNum("{\"T\":13,\"X\":nan}", "X", f));
  assert(!jsonNum("{\"T\":13}", "Z", f));
  assert(jsonStr("{\"T\":3,\"lineNum\":0,\"Text\":\"IP 1.2.3.4\"}", "Text", s, sizeof(s)) && !strcmp(s, "IP 1.2.3.4"));
  assert(jsonStr("{\"Text\":\"123456789012345678901234567890\"}", "Text", s, sizeof(s)) && strlen(s) == 21);
  // 엔코더: 0 <-> 4095 경계를 양방향으로 넘기
  assert(stepDelta(10, 4090) == 16 && stepDelta(4090, 10) == -16 && stepDelta(500, 400) == 100 && stepDelta(7, 7) == 0);
  assert(decodeSigned(0x10, 0x80) == -16 && decodeSigned(0xff, 0x0f) == 4095);
  // 기구학: 바퀴 한 바퀴/초 = 4096 step/s, 좌회전이면 오른쪽이 빠르다
  float l, r;
  wheelSpeeds((float)M_PI * 0.15f, 0, 0.15f, 0.35f, 1e6f, l, r);
  assert(near(l, 4096, 1) && near(r, 4096, 1));
  wheelSpeeds(0, 1, 0.15f, 0.35f, 1e6f, l, r);
  assert(l < 0 && near(l, -r));
  float l0, r0;
  wheelSpeeds(1, 1, 0.15f, 0.35f, 1e6f, l0, r0);
  wheelSpeeds(1, 1, 0.15f, 0.35f, 3000, l, r);
  assert(near(r, 3000, 1) && near(l / r, l0 / r0));
  // 서보 패킷: 제조사 매뉴얼의 PING 예 (FF FF 01 02 01 FB)
  uint8_t p[32];
  assert(buildPacket(p, 1, 1, nullptr, 0) == 6 && p[3] == 2 && p[5] == 0xFB);
  uint8_t rep[] = {0x00, 0xff, 0xff, 0x01, 0x04, 0x00, 0x18, 0x05, 0xDD};
  const uint8_t *d = findReply(rep, sizeof(rep), 1, 2);
  assert(d && decodeSigned(d[0], d[1]) == 0x518);
  rep[7]++;
  assert(!findReply(rep, sizeof(rep), 1, 2) && !findReply(rep, 5, 1, 2));
  puts("OK");
}
