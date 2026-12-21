"""ESP32 보드가 보내는 JSON 을 그대로 보여 주는 점검 도구 (ROS 없이 동작).

    ros2 run dd_base serial_probe                       # /dev/serial0 수신만
    ros2 run dd_base serial_probe --port /dev/ttyUSB0
    ros2 run dd_base serial_probe --send '{"T":13,"X":0.1,"Z":0}' --seconds 2

확인할 것:
  1. T:1001 피드백이 오는가, 몇 Hz 인가
  2. odl / odr 가 어떤 필드명·단위인가 -> 바퀴를 손으로 정확히 한 바퀴 돌려
     변화량 / (2*pi*반지름) 로 odom_scale 을 정한다
  3. 전진할 때 odl, odr 가 둘 다 증가하는가 (아니면 invert_left/right)
  4. 로봇을 반시계로 돌릴 때 gz 가 + 인가 (아니면 imu_flip_z)
"""
import argparse
import json
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('pyserial 이 없습니다: sudo apt install python3-serial')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/serial0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--send', action='append', default=[], help='보낼 JSON (여러 번 가능)')
    ap.add_argument('--seconds', type=float, default=0, help='이 시간 뒤 정지 명령을 보내고 종료 (0=무한)')
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    for c in args.send:
        ser.write((c.strip() + '\n').encode())
        print(f'>> {c}')

    start = last_rate = time.time()
    count = 0
    first = None
    try:
        while not args.seconds or time.time() - start < args.seconds:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                print(f'?? {line}')
                continue
            if isinstance(msg, dict) and str(msg.get('T')) == '1001':
                count += 1
                if first is None:
                    first = msg
                    print('필드:', ', '.join(msg.keys()))
                d = ''
                if 'odl' in msg and 'odl' in first:
                    d = f"  Δodl={float(msg['odl']) - float(first['odl']):+.1f} Δodr={float(msg['odr']) - float(first['odr']):+.1f}"
                print(f'<< {line}{d}')
            else:
                print(f'<< {line}')
            if time.time() - last_rate > 2.0:
                print(f'-- T:1001 {count / (time.time() - last_rate):.1f} Hz')
                count, last_rate = 0, time.time()
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b'{"T":13,"X":0,"Z":0}\n')
        ser.close()


if __name__ == '__main__':
    main()
