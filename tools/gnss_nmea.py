#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GNSS / ATGM336H-5N 读取工具（Linux 用户态，纯标准库，无需驱动）。

背景：ATGM336H-5N 是"UART 吐 NMEA0183 的哑设备"，CH340 芯片已经由内核自带
ch341 驱动变成 /dev/ttyUSB0 —— 内核侧工作已完成，剩下的只是用户态解析 NMEA，
所以**不需要写 Linux 驱动**，也不需要 gpsd（当然 gpsd 也行）。

用法：
  python3 gnss_nmea.py                     # 实时刷新表格（默认 /dev/ttyUSB0 @9600）
  python3 gnss_nmea.py --once              # 输出一次快照后退出
  python3 gnss_nmea.py --raw               # 原样打印 NMEA 语句
  python3 gnss_nmea.py --json --once       # 机器可读快照（接 ROS/其它程序）
  python3 gnss_nmea.py --rate 5            # 设定位更新率 5 Hz  ($PCAS02,200)
  python3 gnss_nmea.py --set-baud 115200   # 改模块波特率      ($PCAS01,5)

协议依据：《CASIC 多模卫星导航接收机协议规范》《ATGM336H-5N 用户手册》
  · 默认 9600 8N1，1 Hz 输出（可配置到 10 Hz）
  · $PCAS01,br  波特率 0=4800 1=9600 2=19200 3=38400 4=57600 5=115200
  · $PCAS02,ms  定位更新间隔（1000=1Hz, 200=5Hz, 100=10Hz）
  · $PCAS10,n   0=热启动 1=温启动 2=冷启动 3=出厂启动
"""

from __future__ import annotations

import argparse
import json
import os
import select
import sys
import termios
import time

BAUD_CODES = {4800: 0, 9600: 1, 19200: 2, 38400: 3, 57600: 4, 115200: 5}
TERMIOS_BAUD = {
    4800: termios.B4800,
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
}


# --------------------------------------------------------------------------- #
# 串口（termios，无第三方依赖）
# --------------------------------------------------------------------------- #
class SerialPort:
    def __init__(self, path: str, baud: int = 9600):
        if baud not in TERMIOS_BAUD:
            raise SystemExit(f"不支持的波特率 {baud}，可选 {sorted(TERMIOS_BAUD)}")
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except PermissionError:
            raise SystemExit(
                f"{path} 没有权限：sudo chmod 666 {path} 或把用户加入 dialout 组"
            )
        except FileNotFoundError:
            raise SystemExit(f"{path} 不存在：GNSS 没插好？ls /dev/ttyUSB* /dev/ttyACM*")
        iflag, oflag, cflag, lflag, _i, _o, cc = termios.tcgetattr(self.fd)
        iflag &= ~(
            termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
            | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON
            | termios.IXOFF | termios.IXANY
        )
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                   | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        speed = TERMIOS_BAUD[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, speed, speed, cc])
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except termios.error:
            pass
        self.buf = bytearray()

    def read_lines(self, timeout: float = 0.2) -> list[str]:
        out: list[str] = []
        deadline = time.monotonic() + timeout
        while True:
            remain = max(0.0, deadline - time.monotonic())
            try:
                ready, _, _ = select.select([self.fd], [], [], remain)
            except OSError:
                break
            if not ready:
                break
            try:
                chunk = os.read(self.fd, 8192)
            except (BlockingIOError, OSError):
                break
            if not chunk:
                break
            self.buf += chunk
            while b"\n" in self.buf:
                raw, _, rest = bytes(self.buf).partition(b"\n")
                self.buf = bytearray(rest)
                text = raw.decode("ascii", "ignore").strip()
                if text:
                    out.append(text)
            if time.monotonic() >= deadline:
                break
        return out

    def write_line(self, line: str) -> None:
        os.write(self.fd, (line + "\r\n").encode("ascii", "ignore"))

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


# --------------------------------------------------------------------------- #
# NMEA 解析
# --------------------------------------------------------------------------- #
def nmea(*body: str) -> str:
    """补上 * 异或校验。nmea('PCAS02','200') -> '$PCAS02,200*2E'"""
    payload = ",".join(body)
    checksum = 0
    for ch in payload:
        checksum ^= ord(ch)
    return f"${payload}*{checksum:02X}"


def checksum_ok(sentence: str) -> bool:
    if "*" not in sentence:
        return False
    payload, _, given = sentence[1:].partition("*")
    checksum = 0
    for ch in payload:
        checksum ^= ord(ch)
    try:
        return int(given[:2], 16) == checksum
    except ValueError:
        return False


def dm_to_deg(value: str, hemi: str) -> float | None:
    """ddmm.mmmm / dddmm.mmmm -> 十进制度。"""
    if not value:
        return None
    dot = value.find(".")
    if dot < 0:
        return None
    deg_len = dot - 2
    if deg_len <= 0:
        return None
    try:
        deg = float(value[:deg_len])
        minutes = float(value[deg_len:])
    except ValueError:
        return None
    result = deg + minutes / 60.0
    if hemi in ("S", "W"):
        result = -result
    return result


def _f(value: str) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


class GnssState:
    """汇总 GGA / RMC / GSA / GSV 的最新状态。"""

    FIX_TEXT = {
        "0": "未定位",
        "1": "单点定位(GPS)",
        "2": "差分定位(DGPS)",
        "3": "PPS 定位",
        "4": "RTK 固定解",
        "5": "RTK 浮点解",
        "6": "航位推算",
    }

    def __init__(self) -> None:
        self.reset()
        self.counts: dict[str, int] = {}
        self.updated = 0.0

    def reset(self) -> None:
        self.utc = "--"
        self.fix_quality = None
        self.fix_text = "--"
        self.sats_used = None
        self.hdop = None
        self.altitude = None
        self.lat = None
        self.lon = None
        self.speed_mps = None
        self.course = None
        self.date = None
        self.antenna = None
        self.sats_in_view: dict[str, list[tuple[int, float]]] = {}

    def feed(self, sentence: str) -> bool:
        """喂一行 NMEA，返回是否成功解析。"""
        if not sentence.startswith("$"):
            return False
        body = sentence[1:].split("*")[0]
        parts = body.split(",")
        talker = parts[0]

        if talker.endswith("GGA") and len(parts) >= 10:
            self.utc = self._utc(parts[1]) or self.utc
            self.fix_quality = parts[6] or None
            self.fix_text = self.FIX_TEXT.get(parts[6], f"未知({parts[6]})")
            self.sats_used = int(parts[7]) if parts[7].isdigit() else None
            self.hdop = _f(parts[8])
            self.altitude = _f(parts[9])
            self.lat = dm_to_deg(parts[2], parts[3])
            self.lon = dm_to_deg(parts[4], parts[5])
        elif talker.endswith("RMC") and len(parts) >= 10:
            self.utc = self._utc(parts[1]) or self.utc
            self.date = parts[9] or self.date
            knots = _f(parts[7])
            # 状态 V = 无效，此时速度无意义，保持 None 显示 "--"
            self.speed_mps = knots * 0.514444 if (knots is not None and parts[2] != "V") else None
            self.course = _f(parts[8])
            self.lat = dm_to_deg(parts[3], parts[4]) or self.lat
            self.lon = dm_to_deg(parts[5], parts[6]) or self.lon
        elif talker.endswith("GSV") and len(parts) >= 4:
            const = talker[:2]
            if parts[2] == "1":  # 新一轮 GSV 开始，清掉上一轮
                self.sats_in_view[const] = []
            bucket = self.sats_in_view.setdefault(const, [])
            seen = {prn for prn, _snr in bucket}
            for i in range(4, len(parts) - 3, 4):
                prn = parts[i]
                snr = _f(parts[i + 3])
                if prn.isdigit() and snr is not None and int(prn) not in seen:
                    bucket.append((int(prn), snr))
                    seen.add(int(prn))
        elif talker.endswith("TXT") and len(parts) >= 5:
            self.antenna = parts[4] or self.antenna
        else:
            return False

        self.counts[talker] = self.counts.get(talker, 0) + 1
        self.updated = time.time()
        return True

    @staticmethod
    def _utc(value: str) -> str | None:
        if len(value) >= 6 and value[:6].isdigit():
            return f"{value[0:2]}:{value[2:4]}:{value[4:6]}"
        return None

    def snapshot(self) -> dict:
        return {
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "utc": self.utc,
            "date": self.date,
            "fix_quality": self.fix_quality,
            "fix_text": self.fix_text,
            "sats_used": self.sats_used,
            "sats_in_view": sum(len(v) for v in self.sats_in_view.values()),
            "hdop": self.hdop,
            "altitude_m": self.altitude,
            "latitude": round(self.lat, 7) if self.lat is not None else None,
            "longitude": round(self.lon, 7) if self.lon is not None else None,
            "speed_mps": round(self.speed_mps, 3) if self.speed_mps is not None else None,
            "speed_kmh": round(self.speed_mps * 3.6, 2) if self.speed_mps is not None else None,
            "course_deg": self.course,
            "antenna": self.antenna,
            "sentence_counts": dict(self.counts),
        }

    def render(self, port: str, baud: int) -> str:
        snap = self.snapshot()
        viewed = "  ".join(
            f"{const}:" + (",".join(f"{prn}({snr:.0f})" for prn, snr in sats) or "-")
            for const, sats in sorted(self.sats_in_view.items())
        ) or "--"
        fixed = snap["fix_quality"] not in (None, "0")
        lines = [
            f"GNSS {port} @ {baud} 8N1    刷新 {snap['timestamp']}",
            "-" * 66,
            f" 定位状态 : {'✔ ' if fixed else '✘ '}{snap['fix_text']}"
            f"   |  卫星 可见 {snap['sats_in_view']} / 用于定位 {snap['sats_used'] or 0}",
            f" UTC/日期 : {snap['utc']}  {snap['date'] or '--'}"
            f"   |  HDOP {snap['hdop'] if snap['hdop'] is not None else '--'}",
            f" 纬度     : {snap['latitude'] if snap['latitude'] is not None else '--'}",
            f" 经度     : {snap['longitude'] if snap['longitude'] is not None else '--'}",
            f" 高度     : {snap['altitude_m'] if snap['altitude_m'] is not None else '--'} m"
            f"   |  速度 {snap['speed_mps'] if snap['speed_mps'] is not None else '--'} m/s"
            f" ({snap['speed_kmh'] if snap['speed_kmh'] is not None else '--'} km/h)"
            f"   |  航向 {snap['course_deg'] if snap['course_deg'] is not None else '--'}°",
            f" 天线     : {snap['antenna'] or '--'}   |  语句 {snap['sentence_counts']}",
            f" 信噪比   : {viewed}",
            "-" * 66,
        ]
        if not fixed:
            lines.append(" 提示：未定位 = 可用卫星不足 4 颗。天线放到窗外/室外，冷启动约 32 s～几分钟。")
        return "\n".join(lines)


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def main() -> int:
    parser = argparse.ArgumentParser(
        description="ATGM336H-5N / NMEA GNSS 读取工具（纯标准库，无需驱动）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("-p", "--port", default="/dev/ttyUSB0", help="串口，默认 /dev/ttyUSB0")
    parser.add_argument("-b", "--baud", type=int, default=9600, help="波特率，默认 9600")
    parser.add_argument("--once", action="store_true", help="输出一次快照后退出")
    parser.add_argument("--json", action="store_true", help="以 JSON 输出（配合 --once）")
    parser.add_argument("--raw", action="store_true", help="原样打印 NMEA 语句")
    parser.add_argument("--seconds", type=float, default=0, help="运行固定秒数后退出（0=一直跑）")
    parser.add_argument("--rate", type=float, help="设置定位更新率 Hz（1/2/5/10），写入模块")
    parser.add_argument("--set-baud", type=int, help="设置模块波特率并退出（4800~115200）")
    parser.add_argument("--cold-start", action="store_true", help="让模块冷启动（$PCAS10,2）")
    args = parser.parse_args()

    link = SerialPort(args.port, args.baud)
    try:
        # ---- 写配置 ----------------------------------------------------
        if args.rate:
            ms = int(round(1000.0 / args.rate))
            cmd = nmea("PCAS02", str(ms))
            print(f"设置更新率 {args.rate} Hz -> {cmd}")
            link.write_line(cmd)
            link.read_lines(0.8)
        if args.set_baud:
            if args.set_baud not in BAUD_CODES:
                print(f"波特率必须是 {sorted(BAUD_CODES)} 之一", file=sys.stderr)
                return 2
            cmd = nmea("PCAS01", str(BAUD_CODES[args.set_baud]))
            print(f"设置波特率 {args.set_baud} -> {cmd}")
            link.write_line(cmd)
            link.read_lines(0.8)
            print(f"完成。请用 --baud {args.set_baud} 重新连接。模块会记住这个设置。")
            return 0
        if args.cold_start:
            cmd = nmea("PCAS10", "2")
            print(f"冷启动 -> {cmd}")
            link.write_line(cmd)
            link.read_lines(0.8)

        # ---- 读 --------------------------------------------------------
        state = GnssState()
        start = time.monotonic()
        interactive = sys.stdout.isatty() and not args.json and not args.raw
        while True:
            for sentence in link.read_lines(0.2):
                if args.raw:
                    print(sentence, flush=True)
                    continue
                state.feed(sentence)
            if args.raw:
                pass
            elif args.json:
                if state.updated and (args.once or time.monotonic() - start > 0.6):
                    print(json.dumps(state.snapshot(), ensure_ascii=False))
                    if args.once:
                        return 0
            elif args.once:
                # 等一轮完整语句（1 Hz 输出，一轮约 1 s；留点余量把 TXT/GSV 也收全）
                if state.updated and time.monotonic() - start > 2.2:
                    print(state.render(args.port, args.baud))
                    return 0
            else:
                if interactive:
                    sys.stdout.write("\033[H\033[2J")
                print(state.render(args.port, args.baud), flush=True)
            if args.seconds and time.monotonic() - start >= args.seconds:
                return 0
            if args.json and not args.once:
                pass
            elif not args.once:
                time.sleep(1.0)
    except KeyboardInterrupt:
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
