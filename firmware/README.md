# dd_hat 펌웨어

Waveshare General Driver for Robots (ESP32) 에 올리는 펌웨어. ST3215 버스 서보 2개를 바퀴로 돌리고,
엔코더 거리 · IMU · 배터리 전압을 `dd_base/base_driver` 로 보낸다. 명령 목록은 [dd_hat.ino](dd_hat/dd_hat.ino) 맨 위에 있다.

## 빌드 / 업로드

```bash
arduino-cli lib install "Adafruit SSD1306" "Adafruit GFX Library"
arduino-cli compile -b esp32:esp32:esp32 firmware/dd_hat
arduino-cli upload  -b esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/dd_hat   # 바퀴를 띄우고
```

## 서보 ID

이 차는 이미 왼쪽 1, 오른쪽 2 로 되어 있다. 서보를 새것으로 바꿨을 때만 한다. ST3215 는 출고 ID 가 모두 1 이라 둘을 같이 꽂으면 충돌한다. **오른쪽 서보만 꽂고** 2 로 바꾼 뒤 왼쪽을 꽂는다.

```bash
P="ros2 run dd_base serial_probe --port /dev/ttyUSB0 --seconds 2"
$P --send '{"T":920}'                      # 연결된 서보 ID
$P --send '{"T":501,"raw":1,"new":2}'      # 오른쪽 서보 1 -> 2
```

## 치수 / 방향 (보드에 저장된다. 다시 업로드할 필요 없음)

```bash
$P --send '{"T":910,"wheel_d":0.065,"track":0.20}'  # 이 차의 값 (m). track 기본값은 0.19 (자로 잰 값), 0.20 은 회전 주행 보정값. track 은 base.yaml wheel_separation 과 같게
$P --send '{"T":910,"dirl":-1,"dirr":1}'            # 기본값. 전진 명령에 뒤로 가면 둘 다 뒤집는다
$P --send '{"T":911}'                               # 확인. max_mps 가 낼 수 있는 최고 속도
```

## OLED (128x64, I2C)

```
[▮▮▮▯] 80%          12.2V     배터리 아이콘, 잔량(대략), 전압
──────────────────────────
          READY               상태 (큰 글자). 움직이는 중이면 흰 바탕에 검은 글자
    X+1.20 Y-0.35 +90         위치 / 남은 거리 / 미션 단계. ROS 전에는 서보 상태
──────────────────────────
192.168.0.34        LDR 6Hz   Pi 의 IP (ROS 를 꺼도 남는다), 라이다
```

상태: `STARTING` `WAIT ROS` `READY` `MANUAL` `MOVING` `NAV` `MISSION`.
가운데 둘째 줄은 `/oled_text` (std_msgs/String, 영어 21자) 로 바꿀 수 있다.

문제가 있으면 흰 띠의 큰 글자 경고와 평소 화면을 3 초씩 번갈아 보여 준다: `NO 12V` `LOW BAT` `NO SERVO` `ROS LOST` `NO LIDAR`.
배터리가 3S(11.1 V) 가 아니면 셀 수를 바꾼다: `$P --send '{"T":910,"cells":4}'`

## 안전

- 속도 명령이 0.5 초 끊기면 멈춘다. ESP32 가 재부팅되면 가장 먼저 모든 서보를 멈춘다.
- 서보가 하나라도 응답하지 않으면 두 바퀴 모두 멈추고 `odl`/`odr` 를 보내지 않는다.

계산 로직 테스트: `g++ -std=c++17 -Wall -o /tmp/test_logic firmware/test/test_logic.cpp && /tmp/test_logic`
