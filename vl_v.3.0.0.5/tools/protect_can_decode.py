#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
0x18FF5858 保护故障调试帧解码器

帧格式（DLC=8）：
  byte0~3  32 位故障位，小端：byte0 bit0 = bit0
  byte4    last_fault：最近一次新置位的 bit 序号；0xFF = 无
  byte5    状态：0=NORMAL 1=RUNNING 3=STOPPED（2/4 只在旧设计里，固件不会发）
  byte6    新置位事件计数：每出现一个新故障位 +1，饱和 255，上电清零
  byte7    alive：每帧 +1

用法：
  双击运行            → 进入交互模式，粘贴报文，空行结束
  python protect_can_decode.py "00 00 20 01"                 ← 只给 bit0~3，最省事
  python protect_can_decode.py "00 00 20 01 18 03 0A 5A"     ← 全 8 字节
  python protect_can_decode.py "can0 18FF5858 [8] 00 00 20 01 18 03 0A 5A"
  type log.txt | python protect_can_decode.py

字节可只给前 4 个（bit0~3），也可依次多给：byte4=last、byte5=state、
byte6=stops、byte7=alive。给几个解几个，未给的字段不显示。

注意：BIT_TABLE 必须与 applications/protect/protect_bits.h 同步。
"""

import re
import sys

# bit, 短名, 层, 中文说明
BIT_TABLE = [
    (0,  "OC_FAST",           "L1", "FOC 相电流快层过流 60A/1.6ms"),
    (1,  "OC_SLOW",           "L1", "FOC 相电流慢层过流 50A/12.8ms"),
    (2,  "STALL_OC",          "L1", "堵转-母线电流"),
    (3,  "STALL_LOW_RPM",     "L1", "保留（低速判据已移除）"),
    (4,  "CAL_OC",            "L1", "focmode 3/一次性流程中过流"),
    (5,  "RESERVED_5",        "L1", "保留"),
    (6,  "RESERVED_6",        "L1", "保留"),
    (7,  "RESERVED_7",        "L1", "保留"),
    (8,  "LIMIT_LEFT",        "L2", "左软限位 -101.0°"),
    (9,  "LIMIT_RIGHT",       "L2", "右软限位 +216.0°"),
    (10, "ZERO_STOP",         "L2", "过零截停"),
    (11, "STOP_TIMEOUT",      "L2", "停止超时"),
    (12, "BRAKE_FAULT",       "L2", "抱闸故障"),
    (13, "ENCODER_FAULT",     "L2", "编码器故障"),
    (14, "FOC_MODE_LOST",     "L2", "位置环中 FOC 模式丢失"),
    (15, "RESERVED_15",       "L2", "保留"),
    (16, "UV_EMERGENCY",      "L3", "欠压急停"),
    (17, "COMM_FAULT",        "L3", "CAN 通信故障"),
    (18, "VEHICLE_FAULT",     "L3", "整车故障"),
    (19, "VALVE_FAULT_UP",    "L3", "上升阀故障"),
    (20, "VALVE_FAULT_DOWN",  "L3", "下降阀故障"),
    (21, "LIFT_SENSOR_FAULT", "L3", "举升传感器故障"),
    (22, "LIFT_LIMIT_UPPER",  "L3", "举升上限"),
    (23, "LIFT_LIMIT_LOWER",  "L3", "举升下限"),
    (24, "SEQ_TIMEOUT",       "L3", "序列超时"),
    (25, "SEQ_ABORT_FAULT",   "L3", "序列故障中止"),
    (26, "SEQ_ABORT_MANUAL",  "L3", "序列手动中止"),
    (27, "ACC_OFF_STOP",      "L3", "钥匙下电停机"),
    (28, "RESERVED_28",       "L3", "保留"),
    (29, "RESERVED_29",       "L3", "保留"),
    (30, "RESERVED_30",       "L3", "保留"),
    (31, "OTHER",             "L3", "其他/保留"),
]

BY_BIT = {b: (name, layer, desc) for b, name, layer, desc in BIT_TABLE}

STATE_NAME = {
    0: "NORMAL",
    1: "RUNNING",
    2: "STOPPING",
    3: "STOPPED",
    4: "LATCHED",
}


def parse_payload(line):
    """从任意一行 CAN 日志/十六进制串里取字节。

    至少 4 个字节（bit0~3）即可解码；给到 8 个则连 last/state/stops/alive 一起解。
    """
    line = line.split("#", 1)[0].strip()
    if not line:
        return None

    line = line.replace(",", " ").replace(":", " ")
    tokens = line.split()
    data = []

    for tok in tokens:
        tok = tok.strip().lower()
        if tok in ("[8]", "8", "18ff5858", "0x18ff5858"):
            continue
        if tok.startswith("0x"):
            tok = tok[2:]
        if re.fullmatch(r"[0-9a-f]{2}", tok):
            data.append(int(tok, 16))

    if len(data) < 4:
        return None
    if len(data) > 8:
        data = data[-8:]
    return data


def decode(data):
    bits = int.from_bytes(bytes(data[0:4]), "little")
    last = data[4] if len(data) > 4 else None
    state = (data[5] & 0x0F) if len(data) > 5 else None
    stops = data[6] if len(data) > 6 else None
    alive = data[7] if len(data) > 7 else None

    lines = []
    lines.append("ID=0x18FF5858  bits=0x%08X" % bits)

    if bits == 0:
        lines.append("  (no fault bit set)")
    else:
        for bit in range(32):
            if bits & (1 << bit):
                name, lyr, desc = BY_BIT.get(bit, ("UNKNOWN", "?", "未定义"))
                lines.append("  [%2d] %-16s %s  %s" % (bit, name, lyr, desc))

    tail = []

    if last is not None:
        if last == 0xFF or last >= 32:
            last_txt = "none"
            last_layer = "?"
        else:
            name, last_layer, _ = BY_BIT.get(last, ("UNKNOWN", "?", ""))
            last_txt = "%d (%s)" % (last, name)
        tail.append("last=%s" % last_txt)
        tail.append("layer=%s" % last_layer)

    if state is not None:
        tail.append("state=%s" % STATE_NAME.get(state, "?%d" % state))
    if stops is not None:
        tail.append("stops=%u" % stops)
    if alive is not None:
        tail.append("alive=%u" % alive)

    if tail:
        lines.append("  " + "  ".join(tail))
    else:
        lines.append("  (only bit0~3 given; last/state/stops/alive not provided)")

    return "\n".join(lines)


def stdin_is_tty():
    try:
        return sys.stdin is not None and sys.stdin.isatty()
    except Exception:
        return False


def pause():
    """双击运行时留住窗口，避免一闪而过。"""
    try:
        input("\nPress Enter to exit...")
    except (EOFError, KeyboardInterrupt):
        pass


def interactive_session():
    """无参数双击进入：逐行粘贴，边贴边解，空行结束。"""
    print("0x18FF5858 protect frame decoder")
    print("Paste one CAN line per entry. Empty line (or Ctrl+Z / Ctrl+D) to finish.")
    print("Just 4 bytes is enough: type the bit0~3 bytes, e.g. 00 00 20 01")
    print("")

    decoded = 0
    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            print("")
            break

        if not line.strip():
            break

        data = parse_payload(line)
        if data is None:
            print("  ! no valid 8-byte payload in that line")
            continue

        if decoded:
            print("-" * 60)
        print(decode(data))
        decoded += 1

    return decoded


def run_batch(lines):
    decoded = 0
    for line in lines:
        data = parse_payload(line)
        if data is None:
            continue
        if decoded:
            print("-" * 60)
        print(decode(data))
        decoded += 1
    return decoded


def main():
    # 用 pythonw.exe 打开时没有控制台（stdout/stderr 为 None），直接退出
    if sys.stdout is None:
        return 0

    args = sys.argv[1:]

    if args:
        decoded = run_batch([" ".join(args)])
        ok = decoded > 0
    elif stdin_is_tty():
        decoded = interactive_session()
        ok = decoded > 0
        pause()
        return 0 if ok else 2
    else:
        decoded = run_batch(sys.stdin.readlines())
        ok = decoded > 0

    if not ok:
        sys.stderr.write(
            "No valid 8-byte payload found.\n"
            'Example: python protect_can_decode.py "18FF5858 8 05 00 00 00 02 23 03 11"\n'
        )
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
