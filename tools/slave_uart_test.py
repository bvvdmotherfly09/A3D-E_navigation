#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""RK3588 上位机 -> STM32F407 下位机 UART1 运动测试程序。

协议文档：slave_computer_logs/HOST_UART.md
  串口 115200 8N1，ASCII 行，命令以 \\n 结尾：
    F / F,<mm>   前进（不带距离一直走）      B / B,<mm>   后退
    L,<deg>      原地左转                    R,<deg>      原地右转
    S            立即停车                    ?            查询状态
  回复：
    READY / READY NOYAW            上电就绪（未收到前每 2s 补发）
    OK F 1000 / OK L 90 / OK STOP  指令已接受
    DONE F / DONE L 90 [ENC|TIMEOUT]  动作完成
    WARN YAW fallback encoder      转向回退编码器
    ERR                            格式错误
    STATUS state=.. yaw=.. ...     '?' 的回复

依赖：只用 Python 3 标准库（termios），不需要 pyserial。

常用用法：
  python3 slave_uart_test.py              # 自动找下位机串口 + 跑完整动作测试
  python3 slave_uart_test.py --scan       # 只识别串口（区分下位机 / GNSS 模块）
  python3 slave_uart_test.py -p /dev/ttyUSB0
  python3 slave_uart_test.py -i           # 交互模式，手动敲命令
  python3 slave_uart_test.py --seq "F,300;L,90;S"

安全约定：任何异常、Ctrl-C、正常退出前都会先发 S 停车。
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import select
import sys
import termios
import time
import traceback

BAUDS = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}

# 下位机回复的行首关键字
REPLY_RE = re.compile(r"^(READY|OK|DONE|ERR|STATUS|WARN)\b")
# 固件启动打印里可能出现的杂行，日志里保留但不参与匹配

_COLOR = sys.stdout.isatty()


def _c(text: str, code: str) -> str:
    return f"\033[{code}m{text}\033[0m" if _COLOR else text


def ts() -> str:
    now = time.time()
    return time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"


class SerialError(RuntimeError):
    pass


# --------------------------------------------------------------------------- #
# 裸串口（termios），不依赖 pyserial
# --------------------------------------------------------------------------- #
class SerialLink:
    """115200 8N1 raw 串口，行读取 + 非阻塞写。"""

    def __init__(self, path: str, baud: int = 115200):
        self.path = path
        self.baud = baud
        self._buf = bytearray()
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except FileNotFoundError as exc:
            raise SerialError(
                f"串口 {path} 不存在（设备没插好，或 CH340 被 brltty 服务抢走；"
                f"请运行 sudo ./fix_lower_uart.sh）"
            ) from exc
        except PermissionError as exc:
            raise SerialError(
                f"串口 {path} 没有访问权限（当前用户不在 dialout 组；"
                f"请运行 sudo ./fix_lower_uart.sh 后重新登录）"
            ) from exc
        except OSError as exc:
            raise SerialError(f"打开 {path} 失败: {exc}") from exc

        self._configure()
        try:
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except termios.error:
            pass

    def _configure(self) -> None:
        if self.baud not in BAUDS:
            raise SerialError(f"不支持的波特率 {self.baud}，可选：{sorted(BAUDS)}")
        iflag, oflag, cflag, lflag, _ispeed, _ospeed, cc = termios.tcgetattr(self.fd)
        # 输入：纯二进制，不翻译 \r\n，不做软流控
        iflag &= ~(
            termios.IGNBRK
            | termios.BRKINT
            | termios.PARMRK
            | termios.ISTRIP
            | termios.INLCR
            | termios.IGNCR
            | termios.ICRNL
            | termios.IXON
            | termios.IXOFF
            | termios.IXANY
        )
        # 输出：不要 OPOST，否则 '\n' 会被塞成 '\r\n'
        oflag &= ~termios.OPOST
        # 本地：非规范、无回显、无信号字符
        lflag &= ~(
            termios.ECHO
            | termios.ECHONL
            | termios.ICANON
            | termios.ISIG
            | termios.IEXTEN
        )
        # 8N1，无硬件流控，使能接收
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        speed = BAUDS[self.baud]
        termios.tcsetattr(
            self.fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc]
        )

    # ------------------------------------------------------------------ 写
    def write(self, data: bytes) -> None:
        view = memoryview(data)
        deadline = time.monotonic() + 1.0
        while view:
            try:
                written = os.write(self.fd, view)
                view = view[written:]
            except BlockingIOError:
                if time.monotonic() > deadline:
                    raise SerialError("串口写超时（对端没在收？）")
                select.select([], [self.fd], [], 0.05)
            except OSError as exc:
                raise SerialError(f"串口写失败: {exc}") from exc

    def send_line(self, cmd: str) -> None:
        self.write((cmd + "\n").encode("ascii", "ignore"))

    # ------------------------------------------------------------------ 读
    def _split_lines(self) -> list[str]:
        out = []
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                break
            raw = bytes(self._buf[:idx])
            del self._buf[: idx + 1]
            text = raw.decode("utf-8", "ignore").strip()
            if text:
                out.append(text)
        if len(self._buf) > 8192:  # 防止对端狂刷数据把内存吃满
            self._buf.clear()
        return out

    def pump(self, timeout: float = 0.0) -> list[str]:
        """读取最多 timeout 秒内到达的数据，返回完整行列表。"""
        lines: list[str] = []
        deadline = time.monotonic() + timeout
        while True:
            remain = max(0.0, deadline - time.monotonic())
            try:
                ready, _, _ = select.select([self.fd], [], [], remain)
            except OSError as exc:
                raise SerialError(f"select 失败: {exc}") from exc
            if not ready:
                break
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            except OSError as exc:
                raise SerialError(f"串口读失败: {exc}（设备被拔出？）") from exc
            if not chunk:
                break
            self._buf += chunk
            lines.extend(self._split_lines())
            if time.monotonic() >= deadline:
                break
        return lines

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


# --------------------------------------------------------------------------- #
# 串口识别：区分 STM32 下位机 / GNSS 模块
# --------------------------------------------------------------------------- #
def candidate_ports() -> list[str]:
    """按 /dev/ttyUSB*、/dev/ttyACM*、by-id 顺序列出候选串口（去重保序）。"""
    found: list[str] = []
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        for path in sorted(glob.glob(pattern)):
            if path not in found:
                found.append(path)
    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        real = os.path.realpath(link)
        if real not in found:
            found.append(real)
    return found


def probe_port(path: str, baud: int) -> dict:
    """发 '?' 试探，判断这条串口后面是下位机、GNSS 还是别的设备。"""
    info = {"path": path, "kind": "unknown", "detail": "", "lines": []}
    try:
        link = SerialLink(path, baud)
    except SerialError as exc:
        info["kind"] = "error"
        info["detail"] = str(exc)
        return info
    try:
        link.send_line("?")  # 下位机对 '?' 回 STATUS；对 GNSS 无副作用
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            for line in link.pump(min(0.2, max(0.0, deadline - time.monotonic()))):
                info["lines"].append(line)
                if REPLY_RE.match(line):
                    info["kind"] = "lower"
                    info["detail"] = line
                    return info
                if line.startswith("$"):
                    info["kind"] = "gnss"
                    info["detail"] = line
                    return info
    finally:
        link.close()
    if info["lines"]:
        info["detail"] = info["lines"][-1]
    return info


def scan(baud: int) -> list[dict]:
    ports = candidate_ports()
    if not ports:
        print("没有发现任何 USB 串口（/dev/ttyUSB* 或 /dev/ttyACM*）。")
        print("请先运行：sudo ./fix_lower_uart.sh   （或直接拔插一次 USB 线）")
        return []
    print(f"发现 {len(ports)} 条候选串口，逐条试探中……")
    results = []
    for path in ports:
        info = probe_port(path, baud)
        results.append(info)
        label = {
            "lower": _c("STM32 下位机", "32"),
            "gnss": _c("GNSS 模块", "33"),
            "unknown": "无应答",
            "error": _c("打不开", "31"),
        }[info["kind"]]
        detail = f"  <- {info['detail']}" if info["detail"] else ""
        print(f"  {path:<28} {label}{detail}")
    return results


# --------------------------------------------------------------------------- #
# 下位机控制封装
# --------------------------------------------------------------------------- #
class SlaveLink:
    def __init__(self, path: str, baud: int = 115200, quiet: bool = False):
        self.link = SerialLink(path, baud)
        self.path = path
        self.quiet = quiet
        self.rx_all: list[str] = []
        self.backlog: list[str] = []  # 已读到但还没被任何 expect 匹配的行

    # 日志 -------------------------------------------------------------
    def _rx(self, line: str) -> None:
        self.rx_all.append(line)
        if self.quiet:
            return
        if line.startswith(("READY", "OK", "DONE")):
            tag = _c("RX <", "32")
        elif line.startswith(("ERR", "WARN")):
            tag = _c("RX <", "31")
        elif line.startswith("STATUS"):
            tag = _c("RX <", "36")
        else:
            tag = _c("RX <", "90")
        print(f"[{ts()}] {tag} {line}")

    def send(self, cmd: str) -> None:
        if not self.quiet:
            print(f"[{ts()}] {_c('TX >', '34')} {cmd}")
        self.link.send_line(cmd)

    # 基础动作 ---------------------------------------------------------
    def drain(self, seconds: float) -> list[str]:
        lines: list[str] = []
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for line in self.link.pump(min(0.1, max(0.0, deadline - time.monotonic()))):
                self._rx(line)
                lines.append(line)
        return lines

    def expect(self, matcher, timeout: float) -> str | None:
        """等到某行满足 matcher（字符串前缀或 callable），超时返回 None。

        读到但不匹配的行会进 backlog；下次 expect 先查 backlog，
        这样连续快速回复（例如 OK 紧接 DONE）不会在两次 expect 之间被丢掉。
        """
        if callable(matcher):
            match = matcher
        else:
            prefix = matcher

            def match(line: str) -> bool:  # noqa: E306
                return line.startswith(prefix)

        for idx, line in enumerate(self.backlog):
            if match(line):
                del self.backlog[: idx + 1]
                return line

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for line in self.link.pump(min(0.1, max(0.0, deadline - time.monotonic()))):
                self._rx(line)
                if match(line):
                    return line
                self.backlog.append(line)
                if len(self.backlog) > 200:
                    self.backlog.pop(0)
        return None

    def stop(self) -> None:
        try:
            self.send("S")
            self.expect("OK", 1.0)
        except Exception:  # noqa: BLE001 - 停车是最后一道保险，失败也不能抛
            pass

    def close(self) -> None:
        self.stop()
        self.link.close()


# --------------------------------------------------------------------------- #
# 动作测试序列
# --------------------------------------------------------------------------- #
def run_sequence(ctrl: SlaveLink, dist_mm: int, angle_deg: int) -> bool:
    results: list[tuple[str, bool, str]] = []

    def record(name: str, ok: bool, detail: str = "") -> None:
        results.append((name, ok, detail))
        mark = _c("PASS", "32") if ok else _c("FAIL", "31")
        print(f"  [{mark}] {name}" + (f" — {detail}" if detail else ""))

    # 1. 等 READY ------------------------------------------------------
    # 注意：固件只在“收到第一条指令之前”每 2 s 补发 READY。若上位机打开串口
    # 比下位机上电晚，就永远等不到 READY —— 此时 '?' 能收到 STATUS 就说明已就绪。
    print("\n[1/7] 等待下位机就绪（READY，或 '?' 能被 STATUS 应答；最长 15 s）")
    ready = None
    probe_reply = None
    deadline = time.monotonic() + 15.0
    next_probe = time.monotonic()  # 先探一次
    while time.monotonic() < deadline:
        line = ctrl.expect(lambda s: s.startswith(("READY", "STATUS", "OK")), 0.2)
        if line:
            if line.startswith("READY"):
                ready = line
            else:
                probe_reply = line
            break
        if time.monotonic() >= next_probe:
            ctrl.send("?")
            next_probe = time.monotonic() + 2.0
    if ready is None and probe_reply is None:
        record("等待就绪", False, "15 s 内既没 READY 也没 STATUS，检查接线 TX/RX、波特率、供电")
        print("\n下位机无应答，后续动作全部跳过（避免盲发指令）。")
        return False
    if ready is None:
        record("等待就绪", True, f"未收到 READY，但 '?' 已回复：{probe_reply}（说明已就绪）")
    elif "NOYAW" in ready:
        record("等待就绪", True, f"{ready}（IMU 异常，转向会回退编码器）")
    else:
        record("等待就绪", True, ready)

    # 2. 状态查询 ------------------------------------------------------
    print("\n[2/7] 查询状态 '?'")
    ctrl.send("?")
    status = ctrl.expect("STATUS", 2.0)
    record("STATUS 查询", status is not None, status or "无 STATUS 回复")

    # 3. 前进 ----------------------------------------------------------
    print(f"\n[3/7] 前进 {dist_mm} mm")
    ctrl.send(f"F,{dist_mm}")
    ack = ctrl.expect("OK", 2.0)
    done = ctrl.expect("DONE F", 15.0) if ack else None
    record("前进", ack is not None and done is not None, f"ack={ack} done={done}")

    # 4. 后退 ----------------------------------------------------------
    print(f"\n[4/7] 后退 {dist_mm} mm")
    ctrl.send(f"B,{dist_mm}")
    ack = ctrl.expect("OK", 2.0)
    done = ctrl.expect("DONE B", 15.0) if ack else None
    record("后退", ack is not None and done is not None, f"ack={ack} done={done}")

    # 5. 左转 ----------------------------------------------------------
    print(f"\n[5/7] 左转 {angle_deg}°（yaw 闭环，失败会回退编码器）")
    ctrl.send(f"L,{angle_deg}")
    ack = ctrl.expect("OK", 2.0)
    done = ctrl.expect("DONE L", 25.0) if ack else None
    ok = done is not None and "TIMEOUT" not in done
    record("左转", ok, f"ack={ack} done={done}")

    # 6. 右转 ----------------------------------------------------------
    print(f"\n[6/7] 右转 {angle_deg}°")
    ctrl.send(f"R,{angle_deg}")
    ack = ctrl.expect("OK", 2.0)
    done = ctrl.expect("DONE R", 25.0) if ack else None
    ok = done is not None and "TIMEOUT" not in done
    record("右转", ok, f"ack={ack} done={done}")

    # 7. 实时打断：F 持续前进 -> 1 s 后 R,90 -----------------------------
    print(f"\n[7/7] 实时打断测试：先 'F' 持续前进，1 s 后发 'R,{angle_deg}'")
    ctrl.send("F")
    ack_f = ctrl.expect("OK", 2.0)
    ctrl.drain(1.0)
    ctrl.send(f"R,{angle_deg}")
    ack_r = ctrl.expect("OK", 2.0)
    tail = ctrl.drain(0.5)  # 被打断的动作不应补发 DONE F
    stale_done = [line for line in tail if line.startswith("DONE F")]
    done_r = ctrl.expect("DONE R", 25.0) if ack_r else None
    ok = not stale_done and ack_f is not None and ack_r is not None and done_r is not None
    detail = f"ackF={ack_f} ackR={ack_r} doneR={done_r}"
    if stale_done:
        detail += f" 异常：打断后仍收到 {stale_done}"
    record("实时打断", ok, detail)

    # 收尾 -------------------------------------------------------------
    ctrl.send("S")
    ack = ctrl.expect("OK", 2.0)
    record("停车 S", ack is not None, ack or "无 OK STOP")

    # 汇总 -------------------------------------------------------------
    passed = sum(1 for _n, ok, _d in results if ok)
    print("\n" + "=" * 62)
    print(f"测试结果：{passed}/{len(results)} 项通过")
    for name, ok, detail in results:
        print(f"  {(_c('PASS', '32') if ok else _c('FAIL', '31'))}  {name:<12} {detail}")
    print("=" * 62)
    return passed == len(results)


def run_custom_sequence(ctrl: SlaveLink, script: str) -> bool:
    """按 'F,300;L,90;S' 形式逐条发送并打印回复。"""
    commands = [part.strip() for part in script.split(";") if part.strip()]
    for cmd in commands:
        ctrl.send(cmd)
        if cmd.upper().startswith("?"):
            ctrl.expect("STATUS", 2.0)
            continue
        ctrl.expect("OK", 2.0)
        if cmd.upper().startswith(("L", "R")):
            ctrl.expect("DONE", 25.0)
        elif cmd.upper().startswith(("F", "B")) and "," in cmd:
            ctrl.expect("DONE", 15.0)
        else:
            ctrl.drain(0.2)
    return True


def run_interactive(ctrl: SlaveLink) -> bool:
    print(
        "\n交互模式：直接输入命令（F,300 / L,90 / R,90 / S / ?），"
        "回车发送；exit 或 Ctrl-D 退出。"
    )
    ctrl.drain(0.3)
    while True:
        try:
            raw = input("cmd> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not raw:
            continue
        if raw.lower() in ("exit", "quit", "q"):
            break
        ctrl.send(raw)
        ctrl.drain(0.6)  # 顺便把这段时间的回复打印出来
    return True


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def pick_port(args) -> str | None:
    if args.port:
        return args.port
    results = scan(args.baud)
    lowers = [info for info in results if info["kind"] == "lower"]
    if not lowers:
        print("\n没有找到回应协议行（READY/OK/STATUS）的串口。")
        print("排查：① 下位机是否上电；② TX/RX 是否交叉；③ 是否 115200；"
              "④ CH340 是否被 brltty 抢走（sudo ./fix_lower_uart.sh）。")
        return None
    if len(lowers) > 1:
        print(f"\n有多条串口都像下位机，默认用第一条：{lowers[0]['path']}")
    return lowers[0]["path"]


def main() -> int:
    parser = argparse.ArgumentParser(
        description="STM32F407 下位机 UART 运动测试（115200 8N1，纯标准库）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("-p", "--port", help="串口设备，例如 /dev/ttyUSB0（默认自动识别）")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--scan", action="store_true", help="只识别串口，不发动作指令")
    parser.add_argument("-i", "--interactive", action="store_true", help="交互模式")
    parser.add_argument("--seq", help="自定义动作序列，用分号分隔，例如 \"F,300;L,90;S\"")
    parser.add_argument("--dist", type=int, default=300, help="自动测试的前进/后退距离 mm，默认 300")
    parser.add_argument("--angle", type=int, default=90, help="自动测试的转向角度，默认 90")
    parser.add_argument("-q", "--quiet", action="store_true", help="不打印每条 TX/RX 日志")
    args = parser.parse_args()

    if args.scan:
        results = scan(args.baud)
        return 0 if any(info["kind"] == "lower" for info in results) else 1

    port = pick_port(args)
    if not port:
        return 2

    print(f"\n使用串口：{port} @ {args.baud} 8N1")
    try:
        ctrl = SlaveLink(port, args.baud, quiet=args.quiet)
    except SerialError as exc:
        print(f"错误：{exc}")
        return 2

    print(_c("提示：请把小车架空（悬空），车轮可以自由转动。", "33"))
    print("退出前会自动发 S 停车；随时可以 Ctrl-C 中止。\n")
    ok = False
    try:
        if args.interactive:
            ok = run_interactive(ctrl)
        elif args.seq:
            ok = run_custom_sequence(ctrl, args.seq)
        else:
            ok = run_sequence(ctrl, args.dist, args.angle)
    except SerialError as exc:
        print(f"\n串口异常：{exc}")
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，正在停车……")
    except Exception:  # noqa: BLE001 - 最后一道保险
        traceback.print_exc()
    finally:
        ctrl.close()
        print("已发送停车指令，串口已关闭。")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
