#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
arm_calibrate.py —— 机械臂标定用"假手柄"

用键盘代替手柄，按协议 V1.7 以 50 Hz 连续发帧，驱动主控的机械臂调试模式。

用法：
    python arm_calibrate.py --cmd COM11
    python arm_calibrate.py --cmd COM11 --log COM10      # 同时解析主控日志里的脉宽

按键：
    1 / 2 / 3 / 4   选关节（底座 / 下臂 / 上臂 / 夹爪）
    W               正推脉宽（按住）
    S               反推脉宽（按住）
    Shift           细调（+1/帧，默认粗调 +5/帧）
    空格            停止推送
    Q               退出

依赖：
    pip install pyserial
"""

import argparse
import ctypes
import sys
import time

import serial

# ---------- 协议 ----------

MODE_ARM_DEBUG = 3
VX_PUSH = 100          # 摇杆推到底 = 100，代码里每帧累加 stick * 5 再 /100
SEND_HZ = 20           # 每 50 ms 发一帧

KEY_J1, KEY_J2, KEY_J3, KEY_J4 = 0x10, 0x20, 0x40, 0x80   # btn_low 的 bit4~bit7
KEY_FINE = 0x01                                            # btn_high.bit0


def crc8_atm(data: bytes) -> int:
    """CRC-8/ATM：poly 0x07，init 0x00。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build_frame(vx=0, vy=0, btn_low=0, btn_high=0, mode=MODE_ARM_DEBUG,
                terrain=0, level=0, load=0, seq=0) -> bytes:
    body = bytes([0xAA, 0x55, 0x02, 0x20, 0x09,
                  vx & 0xFF, vy & 0xFF, btn_low, btn_high,
                  mode, terrain, level, load, seq & 0xFF])
    return body + bytes([crc8_atm(body[2:])])


# ---------- Windows 键盘 ----------

_user32 = ctypes.windll.user32

VK = {'W': 0x57, 'S': 0x53, 'Q': 0x51, 'SHIFT': 0x10,
      '1': 0x31, '2': 0x32, '3': 0x33, '4': 0x34, 'SPACE': 0x20}


def key_down(name: str) -> bool:
    return (_user32.GetAsyncKeyState(VK[name]) & 0x8000) != 0


class EdgeDetector:
    """检测"刚按下"的沿。"""

    def __init__(self):
        self._prev = {}

    def pressed(self, name: str) -> bool:
        now = key_down(name)
        was = self._prev.get(name, False)
        self._prev[name] = now
        return now and not was


# ---------- 主程序 ----------

def main() -> int:
    ap = argparse.ArgumentParser(description='机械臂标定假手柄')
    ap.add_argument('--cmd', required=True, help='发帧的串口，例如 COM11')
    ap.add_argument('--log', default=None, help='可选：主控日志串口，例如 COM10（用来读真实脉宽）')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--raw', action='store_true', help='原样打印日志口的每一行（排查用）')
    args = ap.parse_args()

    cmd = serial.Serial(args.cmd, args.baud, timeout=0)
    log = serial.Serial(args.log, args.baud, timeout=0) if args.log else None

    edges = EdgeDetector()
    joint = 0
    pushing = 0          # -1 / 0 / +1
    seq = 0
    select_left = 0      # 还需要发几帧"选关节"位
    real_pulse = None

    print(__doc__)
    print('已连接 %s%s' % (args.cmd, ('，日志 %s' % args.log) if log else ''))

    # 先连发几帧，把主控切到机械臂调试模式（不用再开 XCOM）
    for _ in range(10):
        cmd.write(build_frame(seq=seq))
        seq = (seq + 1) & 0xFF
        time.sleep(0.02)
    print('已发送 10 帧，主控应已进入 ARM_DEBUG（日志里会出现 mode -> ARM_DEBUG）')
    print('按 1~4 选关节，W/S 推脉宽，Shift 细调，空格停，Q 退出\n')

    period = 1.0 / SEND_HZ
    next_send = time.perf_counter()
    last_state = None
    log_buf = b''

    try:
        while True:
            # ---- 按键 ----
            if edges.pressed('Q'):
                break
            for idx, name in enumerate(('1', '2', '3', '4'), start=1):
                if edges.pressed(name):
                    joint = idx
                    select_left = 3          # 连发 3 帧确保按下沿被识别
                    print('\n→ 选中关节 %d' % idx)

            if edges.pressed('SPACE'):
                pushing = 0

            fine = key_down('SHIFT')
            if key_down('W'):
                pushing = +1
            elif key_down('S'):
                pushing = -1
            else:
                pushing = 0              # 松手即停

            # ---- 定时发帧 ----
            now = time.perf_counter()
            if now >= next_send:
                next_send += period

                # 选关节：主控在"按下沿"时选中，所以换关节后连发 3 帧带位，
                # 之后恒为 0 —— 选中状态会保持，不会被取消。
                low = 0
                if select_left > 0:
                    low = {1: KEY_J1, 2: KEY_J2, 3: KEY_J3, 4: KEY_J4}[joint]
                    select_left -= 1

                frame = build_frame(vx=VX_PUSH * pushing,
                                    btn_low=low,
                                    btn_high=KEY_FINE if fine else 0,
                                    seq=seq)
                seq = (seq + 1) & 0xFF
                cmd.write(frame)

            # ---- 可选：解析日志里的真实脉宽 ----
            if log is not None:
                chunk = log.read(512)
                if chunk:
                    log_buf += chunk
                    while b'\n' in log_buf:
                        line, log_buf = log_buf.split(b'\n', 1)
                        text = line.decode('ascii', 'ignore').strip()
                        if not text:
                            continue
                        if '[dbg]' in text:
                            real_pulse = text
                        if args.raw or ('[dbg]' in text) or ('mode ->' in text) or ('ESTOP' in text):
                            print('  [主控] ' + text)

            # ---- 状态变化时打印一次，避免刷屏 ----
            state = (joint, pushing, fine)
            if state != last_state:
                last_state = state
                arrow = {1: '正推', -1: '反推', 0: '停止'}[pushing]
                print('== 关节=%s  %s  %s ==' % (
                    str(joint) if joint else '-', arrow,
                    '细调' if fine else '粗调'))
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前发几帧"停止"，让主控不要因失联回 INIT
        for _ in range(5):
            cmd.write(build_frame(seq=seq))
            seq = (seq + 1) & 0xFF
            time.sleep(0.02)
        cmd.close()
        if log is not None:
            log.close()
        print('\n已退出')
    return 0


if __name__ == '__main__':
    sys.exit(main())
