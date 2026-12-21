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
  // OLED 화면
  assert(batteryPercent(12.6f, 3) == 100 && batteryPercent(9.0f, 3) == 0 && batteryPercent(11.1f, 3) == 40);
  for (float v = 9; v < 12.8f; v += 0.05f) assert(batteryPercent(v, 3) <= batteryPercent(v + 0.05f, 3));
  ScreenInput in;
  in.ms = 1000;
  Screen sc = makeScreen(in);
  assert(!sc.alarm && !strcmp(sc.state, "STARTING") && sc.pct == -1 && !strcmp(sc.ip, ""));   // 켜지는 중에는 경고 없음
  in.ms = 6000; in.volt = 0.04f;
  sc = makeScreen(in);
  assert(sc.alarm && !strcmp(sc.title, "NO 12V") && !strcmp(sc.volt, "0.0V") && sc.pct == -1);
  in.ms = 9000;
  sc = makeScreen(in);
  assert(!sc.alarm && !strcmp(sc.state, "WAIT ROS") && !strcmp(sc.detail, "SERVO L:-- R:--"));   // 3 초마다 평소 화면
  in.ms = 6000; in.volt = 12.2f; in.sl = true;
  assert(!strcmp(makeScreen(in).hint, "CHECK RIGHT WHEEL"));
  in.sr = true;
  sc = makeScreen(in);
  assert(!sc.alarm && sc.pct == 89 && !sc.active && !strcmp(sc.detail, "SERVO L:OK R:OK") && !strcmp(sc.volt, "12.2V"));
  in.volt = 10.0f;
  assert(!strcmp(makeScreen(in).title, "LOW BAT"));
  in.volt = 12.2f; in.rosSeen = in.rosAlive = true; in.lidar = 6;
  strcpy(in.state, "MISSION"); strcpy(in.ip, "192.168.100.200"); strcpy(in.text, "T2 PARKING");
  sc = makeScreen(in);
  assert(!sc.alarm && sc.active && !strcmp(sc.state, "MISSION") && !strcmp(sc.detail, "T2 PARKING"));
  assert(!strcmp(sc.lidar, "6Hz") && strlen(sc.ip) + strlen(sc.lidar) < 21);      // 긴 IP 와 겹치지 않는다
  assert(sameScreen(sc, makeScreen(in)));
  strcpy(in.ip, "192.168.0.34"); strcpy(in.state, "READY");
  Screen sc2 = makeScreen(in);
  assert(!strcmp(sc2.lidar, "LDR 6Hz") && !sc2.active && !sameScreen(sc, sc2));
  in.lidar = 0;
  sc = makeScreen(in);
  assert(!strcmp(sc.title, "NO LIDAR") && !strcmp(sc.ip, "192.168.0.34"));        // 경고 화면에도 IP
  in.lidar = -1;
  assert(!makeScreen(in).alarm && !strcmp(makeScreen(in).lidar, "LDR --"));       // 라이다 없이 켠 경우
  in.rosAlive = false;
  assert(!strcmp(makeScreen(in).title, "ROS LOST"));
  in.rosSeen = false;
  sc = makeScreen(in);
  assert(!strcmp(sc.state, "WAIT ROS") && !strcmp(sc.ip, "192.168.0.34") && !strcmp(sc.lidar, ""));
  assert(jsonStr("{\"T\":4,\"st\":\"NAV\",\"txt\":\"GOAL 1.4m\"}", "txt", in.text, sizeof(in.text)) && !strcmp(in.text, "GOAL 1.4m"));
  puts("OK");
}
