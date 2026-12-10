#!/usr/bin/env python3
"""「清空地图（clear localmap）」这条链的回归测试 —— 2026-12-10 实机故障的护栏。

故障现场
--------
台上其他功能都正常，只有 PC 页面的「🗑 清空地图」失败（`/goto` 也一样）：

    POST /map/clear → 503 {"ok":false,"reason":"exception",
                           "error":"cannot use Destroyable because destruction
                                    was requested"}

根因是两件事叠在一起：

1. **rclpy 吞掉了 SIGTERM**。`rclpy.init()` 默认装自己的信号处理器
   （`SignalHandlerOptions.ALL`），于是 `pkill web_ui.py`（SIGTERM）
   只把 ROS 上下文 shutdown 掉，**进程不退**：HTTP 页面还活着、
   任务启停（纯子进程 + 闩锁文件）还能用，但进程内的 client/publisher 全废
   （正是上面那句报错），`lidar_watch` 的 finally 还顺手 `destroy_node()`。
2. **端口 8080 被这个僵尸占着**，下一轮 `run_a3de.sh` 起的 web_ui 绑不上端口
   直接退出（`OSError: Address already in use`），PC 连的还是那个死页面。

测试分四组：
  · web_ui 进程行为：SIGTERM 必须真的退出；端口冲突必须明确报错而不是装死；
  · 兜底通路：`a3d_ros_cli.py`（独立进程）能真的调通服务；client 死后
    `clear_map()` 自动改走它；
  · 板端态度：复位必须**如实回报**（pkill 全 miss 时不许说"已复位"）；
  · 复位动作本身：`restart_patterns` 打得中真实节点的命令行、打不中自己。

    python3 tools/a3de_selftest/test_clear_map_bench.py
    （需要 source 过环境；没 ROS 时 ROS 相关的用例自动 SKIP，其余照跑）
"""
from __future__ import annotations

import importlib.util
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, '..', '..'))
_WEBUI = os.path.join(_ROOT, 'tools', 'web_ui.py')
_ROS_CLI = os.path.join(_ROOT, 'tools', 'a3d_ros_cli.py')
_TELEMETRY = os.path.join(_ROOT, 'src', 'a3d_board_io', 'a3d_board_io',
                          'pc_telemetry.py')

SKIPS: list[str] = []


# --------------------------------------------------------------------------- #
# 小工具
# --------------------------------------------------------------------------- #
def _have_ros() -> bool:
    try:
        import rclpy  # noqa: F401
        from std_srvs.srv import Trigger  # noqa: F401
    except Exception:  # noqa: BLE001
        return False
    return True


def _free_port() -> int:
    import socket

    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return int(s.getsockname()[1])


def _load_webui():
    spec = importlib.util.spec_from_file_location('a3de_web_ui_mod', _WEBUI)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['a3de_web_ui_mod'] = mod
    spec.loader.exec_module(mod)      # 模块级只有常量/函数，main() 有 __main__ 保护
    return mod


def _wait_file_has(path: str, needle: str, timeout: float) -> bool:
    """等文件里出现 needle；timeout<=0 表示"只看一眼"。"""
    end = time.time() + max(0.0, timeout)
    while True:
        try:
            with open(path, 'r', errors='replace') as fh:
                if needle in fh.read():
                    return True
        except OSError:
            pass
        if time.time() >= end:
            return False
        time.sleep(0.1)


def _get_json(url: str, timeout: float = 6.0) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode() or '{}')


class _WebUIProc:
    """起一个真的 web_ui 子进程，日志落临时文件。"""

    def __init__(self, port: int, extra: list[str] | None = None,
                 wait_ready: float = 25.0):
        self.port = port
        fd, self.log = tempfile.mkstemp(prefix='webui_bench_', suffix='.log')
        os.close(fd)
        cmd = [sys.executable, _WEBUI, '--port', str(port),
               '--no-gnss', '--no-chassis'] + (extra or [])
        self.proc = subprocess.Popen(cmd, stdout=open(self.log, 'w'),
                                     stderr=subprocess.STDOUT,
                                     cwd=_ROOT)
        # 等到"起来了"或"自己退出了"（端口冲突时走后者），别白等满超时
        end = time.time() + wait_ready
        while time.time() < end:
            if self.proc.poll() is not None:
                break
            if _wait_file_has(self.log, '打开浏览器', 0.0):
                break
            time.sleep(0.1)
        self.ready = self.proc.poll() is None and \
            _wait_file_has(self.log, '打开浏览器', 0.0)

    def text(self) -> str:
        try:
            with open(self.log, 'r', errors='replace') as fh:
                return fh.read()
        except OSError:
            return ''

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                self.proc.kill()
            except OSError:
                pass
            self.proc.wait(timeout=10)
        try:
            os.unlink(self.log)
        except OSError:
            pass


# --------------------------------------------------------------------------- #
# 1. web_ui 进程行为
# --------------------------------------------------------------------------- #
def test_webui_sigterm_really_exits():
    """SIGTERM 必须让进程退出（旧版本被 rclpy 收走 → 变成僵死页面）。"""
    if not _have_ros():
        SKIPS.append('test_webui_sigterm_really_exits：没 source ROS')
        return
    ui = _WebUIProc(_free_port())
    try:
        assert ui.ready, f'web_ui 没起来：\n{ui.text()[-2000:]}'
        assert _wait_file_has(ui.log, '监控节点就绪', 20.0), \
            f'ROS 监控节点没就绪（这条用例测不到信号行为）：\n{ui.text()[-2000:]}'
        ui.proc.send_signal(signal.SIGTERM)
        try:
            rc = ui.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            raise AssertionError(
                'SIGTERM 10 s 内没退出 —— 又把信号吞了？'
                '（检查 rclpy.init(signal_handler_options=NO) 与 '
                '_install_signals）') from None
        assert rc is not None and rc >= 0, f'进程被信号打死（rc={rc}），不是干净退出'
        print(f'      SIGTERM → 退出码 {rc}，用时 <10 s')
    finally:
        ui.close()


def test_webui_port_conflict_reports_loudly():
    """8080 被占（上一轮僵尸）时必须报错退出，不能装死/静默失败。"""
    port = _free_port()
    first = _WebUIProc(port, extra=['--no-lidar'])
    second = None
    try:
        assert first.ready, f'第一个 web_ui 没起来：\n{first.text()[-1500:]}'
        second = _WebUIProc(port, extra=['--no-lidar'], wait_ready=15.0)
        rc = second.proc.wait(timeout=20)
        txt = second.text()
        assert rc == 3, f'端口冲突时应退出码 3，实际 {rc}：\n{txt[-1500:]}'
        assert '端口' in txt and '已被占用' in txt, f'没有明确报错：\n{txt[-1500:]}'
        print(f'      端口冲突 → 退出码 {rc}，日志点名占用情况')
    finally:
        if second is not None:
            second.close()
        first.close()


def test_webui_diag_exposes_ros_health():
    """/diag 要能回答"清空地图这条路到底通不通"。"""
    port = _free_port()
    ui = _WebUIProc(port, extra=['--no-lidar'])
    try:
        assert ui.ready, f'web_ui 没起来：\n{ui.text()[-1500:]}'
        d = _get_json(f'http://127.0.0.1:{port}/diag')
        assert d.get('ok') is True, d
        for key in ('ros', 'clear_map', 'fallback_cli', 'estop_file', 'port'):
            assert key in d, f'/diag 缺字段 {key}: {d}'
        assert d['port'] == port, d
        assert d['fallback_cli'] is True, f'兜底脚本没就位: {d}'
        # --no-lidar：没有监控节点，ros.alive 必须是 False（不是崩溃）
        assert d['ros']['alive'] is False, d
        assert d['ros']['state'], 'ros.state 要有原因，便于现场判断'
        print(f"      /diag ros={d['ros']} clear_map={d['clear_map']}")
    finally:
        ui.close()


# --------------------------------------------------------------------------- #
# 2. 兜底通路
# --------------------------------------------------------------------------- #
def test_ros_cli_service_roundtrip():
    """a3d_ros_cli.py 能在独立进程里真调通一个服务（兜底的核心能力）。"""
    if not _have_ros():
        SKIPS.append('test_ros_cli_service_roundtrip：没 source ROS')
        return
    name = f'/a3d/clear_map_bench_{os.getpid()}'
    srv = os.path.join(tempfile.gettempdir(), f'bench_fake_clear_{os.getpid()}.py')
    with open(srv, 'w') as fh:
        fh.write(f'''
import json, rclpy
from std_srvs.srv import Trigger
rclpy.init(args=None)
node = rclpy.create_node("bench_fake_clear")
def cb(req, resp):
    resp.success = True
    resp.message = json.dumps({{"ok": True, "reason": "", "killed": ["fake:ok"],
                               "msg": "bench 假服务：已复位"}}, ensure_ascii=False)
    return resp
node.create_service(Trigger, "{name}", cb)
print("ready", flush=True)
rclpy.spin(node)
''')
    log = srv + '.log'
    proc = subprocess.Popen([sys.executable, srv], stdout=open(log, 'w'),
                            stderr=subprocess.STDOUT)
    try:
        assert _wait_file_has(log, 'ready', 20.0), \
            f'假服务没起来：{open(log, errors="replace").read()[-1000:]}'
        out = subprocess.run([sys.executable, _ROS_CLI, 'service', name,
                              'std_srvs/srv/Trigger', '--timeout', '8'],
                             capture_output=True, text=True, timeout=40)
        line = [ln for ln in out.stdout.splitlines() if ln.startswith('{')]
        assert line, f'没有 JSON 输出: {out.stdout} {out.stderr}'
        r = json.loads(line[-1])
        assert r.get('ok') is True, r
        assert r.get('success') is True, r
        info = json.loads(r.get('message') or '{}')
        assert info.get('ok') is True and info.get('killed') == ['fake:ok'], info
        print(f"      兜底 CLI 调通服务：{info.get('msg')}")
    finally:
        proc.kill()
        proc.wait(timeout=10)
        for p in (srv, log):
            try:
                os.unlink(p)
            except OSError:
                pass


def test_clear_map_falls_back_to_cli():
    """常驻 client 死了 → clear_map() 自动改走独立进程，并把结果解码回来。"""
    m = _load_webui()
    m.ROS.update({'node': None, 'ok': False, 'why': 'bench：故意弄死'})
    with m.CLEAR_MAP['lock']:
        m.CLEAR_MAP['client'] = None
    calls = []

    def fake_cli(args, timeout=12.0):
        calls.append(args)
        return {'ok': True, 'service': '/a3d/clear_map', 'success': True,
                'message': json.dumps({'ok': True, 'reason': '',
                                       'killed': ['a3d_e_node:ok', 'a3d_odom:ok'],
                                       'msg': '已复位：重启请求已命中 2/2 个目标'},
                                      ensure_ascii=False)}

    m._ros_cli = fake_cli
    r = m.clear_map(timeout=8.0)
    assert calls and calls[0][:2] == ['service', '/a3d/clear_map'], calls
    assert r.get('ok') is True, r
    assert r.get('via') == 'cli', r
    assert r.get('killed') == ['a3d_e_node:ok', 'a3d_odom:ok'], r
    assert '已复位' in r.get('msg', ''), r
    with m.CLEAR_MAP['lock']:
        assert '已复位' in m.CLEAR_MAP['last'], m.CLEAR_MAP

    # 板端拒绝（pkill 全 miss）时必须如实传出来，且给出可读原因
    m._ros_cli = lambda args, timeout=12.0: {
        'ok': True, 'success': False,
        'message': json.dumps({'ok': False, 'reason': 'no_match',
                               'killed': ['a:miss', 'b:miss']}, ensure_ascii=False)}
    r = m.clear_map(timeout=8.0)
    assert r.get('ok') is False, r
    assert r.get('reason') == 'no_match', r
    assert '重启' in r.get('msg', '') or 'pkill' in r.get('msg', ''), r
    print(f"      兜底/拒绝两条路都对：{r['msg']}")


def test_dead_ros_error_classification():
    """哪些异常算"ROS 上下文没了"（要走兜底），哪些不算。"""
    m = _load_webui()
    for txt in ('cannot use Destroyable because destruction was requested',
                'rcl_shutdown already called on the given context',
                'the node handle is invalid (InvalidHandle)',
                'context is not valid'):
        assert m._is_dead_ros(RuntimeError(txt)), txt
    for txt in ('服务超时', 'no such service', 'BadParameter: x'):
        assert not m._is_dead_ros(RuntimeError(txt)), txt


# --------------------------------------------------------------------------- #
# 3. 板端复位必须如实回报
# --------------------------------------------------------------------------- #
def _load_telemetry():
    if not _have_ros():
        return None
    spec = importlib.util.spec_from_file_location('bench_pc_telemetry', _TELEMETRY)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['bench_pc_telemetry'] = mod
    spec.loader.exec_module(mod)
    return mod


class _Resp:
    def __init__(self):
        self.success = None
        self.message = ''


class _DummyNode:
    """只提供 on_clear_map / _request_reset 用到的那点状态。"""

    def __init__(self, killed):
        self.map_reset_mode = 'restart'
        self.restart_patterns = ['a3d_e_node', 'a3d_odom']
        self.reset_grace = 12.0
        self.goal = (1.0, 2.0)
        self.goal_stamp = 0.0
        self._resetting_until = 0.0
        self.pose_jump_m = 0.0
        self._last_pose_xy = (1.0, 2.0)
        self.reset_count = 0
        self.last_reset_reason = ''
        self._killed = killed
        self.logs = []

    def _request_reset(self, why):
        self.reset_count += 1
        self.last_reset_reason = why
        return list(self._killed)

    def get_logger(self):
        outer = self

        class _L:
            def warning(self, msg):
                outer.logs.append(msg)
        return _L()


def test_telemetry_reports_success_when_hit():
    mod = _load_telemetry()
    if mod is None:
        SKIPS.append('test_telemetry_reports_success_when_hit：没 source ROS')
        return
    node = _DummyNode(['a3d_e_node:ok', 'a3d_odom:ok'])
    resp = _Resp()
    mod.PcTelemetry.on_clear_map(node, None, resp)
    assert resp.success is True, resp.message
    info = json.loads(resp.message)
    assert info['ok'] is True and info['hit'] == 2, info
    assert node.reset_count == 1 and '清空地图' in node.last_reset_reason, node.logs
    print(f"      命中 2/2：{info['msg']}")


def test_telemetry_refuses_to_lie_when_nothing_killed():
    """pkill 全 miss（节点用别的路径起的）时**不能**回"已复位"。"""
    mod = _load_telemetry()
    if mod is None:
        SKIPS.append('test_telemetry_refuses_to_lie_when_nothing_killed：没 source ROS')
        return
    node = _DummyNode(['a3d_e_node:miss', 'a3d_odom:miss'])
    resp = _Resp()
    mod.PcTelemetry.on_clear_map(node, None, resp)
    assert resp.success is False, f'谎报成功了：{resp.message}'
    info = json.loads(resp.message)
    assert info['ok'] is False and info['reason'] == 'no_match', info
    assert 'pkill' in info['msg'], info
    print(f"      全 miss → 如实失败：{info['reason']}")


def test_telemetry_reset_disabled_mode():
    mod = _load_telemetry()
    if mod is None:
        SKIPS.append('test_telemetry_reset_disabled_mode：没 source ROS')
        return
    node = _DummyNode([])
    node.map_reset_mode = 'none'
    resp = _Resp()
    mod.PcTelemetry.on_clear_map(node, None, resp)
    assert resp.success is False
    info = json.loads(resp.message)
    assert info['reason'] == 'reset_disabled', info


# --------------------------------------------------------------------------- #
# 4. 复位动作本身：pkill 打得中谁、打不中谁
# --------------------------------------------------------------------------- #
def _default_patterns() -> list[str]:
    """从 pc_telemetry 里读出默认 restart_patterns（不依赖 ROS）。"""
    txt = open(_TELEMETRY, encoding='utf-8').read()
    m = re.search(r"'restart_patterns',\s*(.*?)\)\.value", txt, re.S)
    assert m, '在 pc_telemetry.py 里找不到 restart_patterns 默认值'
    body = m.group(1)
    pats = [t.strip().strip(',') for t in
            re.findall(r"'([^']*a3d_[^']*)'", body)]
    pats = [t for t in pats if t.startswith(('a3d_', 'a3d'))]
    assert len(pats) >= 2, pats
    return pats


def test_restart_patterns_hit_real_nodes_only():
    pats = _default_patterns()
    install = '/home/cat/work_space_A3DE/host_stack/install'
    targets = {
        'a3d_e_node': f'python3 {install}/a3d_nav/lib/a3d_nav/a3d_e_node '
                      f'--ros-args --params-file x.yaml -p localmap_frame:=enu',
        'a3d_odom': f'python3 {install}/a3d_nav/lib/a3d_nav/a3d_odom --ros-args '
                    f'-p wheel_dist_scale:=0.88',
        'telemetry(不该被打中)': f'python3 {install}/a3d_board_io/lib/a3d_board_io/'
                               f'a3d_pc_telemetry',
        'web_ui(不该被打中)': 'python3 /home/cat/work_space_A3DE/web_ui.py '
                            '--no-gnss --no-chassis --push-to http://x:8099/push',
        'run_a3de.sh(不该被打中)': 'bash /home/cat/work_space_A3DE/run_a3de.sh --no-pc',
    }
    hits = {k: [p for p in pats if re.search(p, cmd)] for k, cmd in targets.items()}
    assert hits['a3d_e_node'], f'打不中 a3d_e_node：{pats}'
    assert hits['a3d_odom'], f'打不中 a3d_odom：{pats}'
    for bad in ('telemetry(不该被打中)', 'web_ui(不该被打中)',
                'run_a3de.sh(不该被打中)'):
        assert not hits[bad], f'误伤 {bad}：{hits[bad]}'
    print(f'      restart_patterns 命中 a3d_e_node/a3d_odom，不误伤 '
          f'telemetry/web_ui/run_a3de.sh')


def test_request_reset_really_kills_fake_nodes():
    """端到端验证 pkill（含 [e]/[m] 方括号技巧）真的杀得掉、杀不误。"""
    mod = _load_telemetry()
    tmp = tempfile.mkdtemp(prefix='a3de_clear_bench_')
    procs = []
    bystander = None
    try:
        # 造出和安装树同形的路径：<tmp>/a3d_nav/lib/a3d_nav/a3d_e_node
        d = os.path.join(tmp, 'a3d_nav', 'lib', 'a3d_nav')
        os.makedirs(d, exist_ok=True)
        for name in ('a3d_e_node', 'a3d_odom'):
            p = os.path.join(d, name)
            with open(p, 'w') as fh:
                fh.write('#!/bin/bash\nwhile :; do sleep 0.2; done\n')
            os.chmod(p, 0o755)
            procs.append(subprocess.Popen([p]))
        # 陪跑：同样躺着但**不该**被复位打到
        bp = os.path.join(d, 'a3d_pc_telemetry')
        with open(bp, 'w') as fh:
            fh.write('#!/bin/bash\nwhile :; do sleep 0.2; done\n')
        os.chmod(bp, 0o755)
        bystander = subprocess.Popen([bp])
        time.sleep(0.5)

        if mod is None:
            # 没 source ROS 也测：直接调 pkill，验证模式本身
            patterns = _default_patterns()
            for p in procs + [bystander]:
                if p.poll() is not None:
                    raise AssertionError('假节点没起来')
            for pat in patterns:
                subprocess.run(['pkill', '-f', pat], capture_output=True)
            time.sleep(0.6)
            for p in procs:
                assert p.poll() is not None, f'假节点没被杀掉（pattern 没命中）'
            assert bystander.poll() is None, '误伤了陪跑进程 a3d_pc_telemetry'
            bystander.kill()
            print(f'      pkill 模式端到端 OK（没 ROS，只测模式）')
            return

        node = _DummyNode([])
        node.map_reset_mode = 'restart'
        node.restart_patterns = _default_patterns()
        killed = mod.PcTelemetry._request_reset(node, 'bench 台架')
        time.sleep(0.6)
        for p in procs:
            if p.poll() is None:
                p.kill()
                raise AssertionError(f'假节点没被杀掉：{killed}')
        assert bystander.poll() is None, f'误伤了陪跑进程：{killed}'
        bystander.kill()
        print(f'      复位真的杀了 2 个假节点、没误伤：{killed}')
    finally:
        for p in procs + ([bystander] if bystander else []):
            if p.poll() is None:
                try:
                    p.kill()
                except OSError:
                    pass
        shutil.rmtree(tmp, ignore_errors=True)


# --------------------------------------------------------------------------- #
def _main() -> int:
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    bad = 0
    for fn in fns:
        try:
            fn()
            print(f'  PASS {fn.__name__}')
        except AssertionError as exc:
            bad += 1
            print(f'  FAIL {fn.__name__}: {exc}')
        except Exception as exc:  # noqa: BLE001
            bad += 1
            print(f'  ERROR {fn.__name__}: {type(exc).__name__}: {exc}')
    for s in SKIPS:
        print(f'  SKIP {s}')
    print(f'{len(fns) - bad}/{len(fns)} passed'
          + (f'，{len(SKIPS)} skipped' if SKIPS else ''))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(_main())
