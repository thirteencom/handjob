"""angle_test 只读交互终端：使用标准 input()，不控制舵机运动。
运行：py -3.12 serial_console.py --port COM19
打开串口仍可能引起主控复位；保留机械安全空间。

白名单命令：
  list / scan / win <0-6> / pos <0-6>      —— 纯读取
  hold <0-6>  读当前位置并下发同值 abs，只用于使能扭矩握住当前位置，不主动转动
  stop <0-6>  关闭该舵机扭矩，立刻松手（安全退路）
"""
import argparse
import re
import time
import serial

POS_LINE = re.compile(r"ID (\d):? pos=(-?\d+)")


def valid_command(command):
    return command in ('list', 'scan') or bool(
        re.fullmatch(r'(?:win|pos|hold|stop) [0-6]', command)
    )


def receive(ser, duration):
    deadline = time.monotonic() + duration
    received = False
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            received = True
            print(chunk.decode('utf-8', errors='replace'), end='', flush=True)
    if received:
        print()
    else:
        print('[未收到数据；不要把无回应判断为舵机电流为零]')


def read_line(ser, predicate, timeout):
    """读行直到 predicate 命中或超时，返回 (line, 命中与否)。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('utf-8', errors='replace').strip()
        if predicate(line):
            return line, True
    return '', False


def main():
    parser = argparse.ArgumentParser(description='angle_test 只读串口交互')
    parser.add_argument('--port', default='COM19')
    args = parser.parse_args()
    ser = serial.Serial(port=None, baudrate=921600, timeout=0.05, write_timeout=1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
        print(f'串口已打开：{args.port} @ 921600。等待启动输出：', flush=True)
        receive(ser, 3)
        print('在 VSCode 下方“终端”输入命令，不是“输出”或“调试控制台”。')
        print('读取：list、scan、win 0～6、pos 0～6')
        print('动作：hold 0～6（握住当前位置，不主动转）、stop 0～6（放手）；输入 q 退出。')
        print('每次回车发送整行。不会自动发回零或标定命令。')
        while True:
            command = input('angle> ').strip()
            if command.lower() in ('q', 'quit', 'exit'):
                break
            if not valid_command(command):
                print('未发送。仅支持 list / scan / win <0-6> / pos <0-6> / hold <0-6> / stop <0-6>。')
                continue

            if command.startswith('hold '):
                joint = int(command.split()[1])
                ser.write(f'pos {joint}\n'.encode('ascii'))
                ser.flush()
                line, got = read_line(ser, lambda s: s.startswith(f'ID {joint}'), 3.0)
                match = POS_LINE.search(line)
                if not got or not match:
                    print(f'读不到 ID {joint} 的位置，不发送 abs。')
                    continue
                current = match.group(2)
                print(f'ID {joint} 当前 pos={current}，下发同值 abs 以使能扭矩（不主动转）。')
                print('  若手指突然明显跳动或发烫，立刻输入 stop 后跟舵机编号。')
                ser.write(f'abs {joint} {current}\n'.encode('ascii'))
                ser.flush()
                receive(ser, 3)
                continue

            ser.write((command + '\n').encode('ascii'))
            ser.flush()
            receive(ser, 8 if command == 'scan' else 4)
    except (KeyboardInterrupt, EOFError):
        print('\n退出串口终端。')
    except serial.SerialException as exc:
        print(f'串口错误：{exc}\n请确认端口及占用情况。')
    finally:
        if ser.is_open:
            ser.close()
        print('串口已关闭；未发送退出动作。')


if __name__ == '__main__':
    main()
