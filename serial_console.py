"""angle_test 只读交互终端：使用标准 input()，不控制舵机运动。
运行：py -3.12 serial_console.py --port COM19
打开串口仍可能引起主控复位；保留机械安全空间。
"""
import argparse
import re
import time
import serial


def valid_command(command):
    return command in ('list', 'scan') or bool(
        re.fullmatch(r'(?:win|pos) [0-6]', command)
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
        print('仅允许：list、scan、win 0～6、pos 0～6；输入 q 退出。')
        print('每次回车发送整行。不会自动发运动、回零或标定命令。')
        while True:
            command = input('angle> ').strip()
            if command.lower() in ('q', 'quit', 'exit'):
                break
            if not valid_command(command):
                print('未发送。仅支持 list / scan / win <0-6> / pos <0-6>。')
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
