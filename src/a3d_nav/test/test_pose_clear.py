"""2026-11-30 实车 bug 的回归测试：清图/自愈不能把 A3D 的位姿清零。

现场症状（bag `a3d_20261130_122621`）：

    t=51.24  state=RECOVER  pose=(-9.481, -8.090)  dist= 4.051   ← 已开到离目标 4 m
    t=51.37  state=RECOVER  pose=( 0.000,  0.000)  dist=15.358   ← dist = |goal|

根因有两层，两层都要锁住：

1. `local_map.clear()` 以前用 `self.pose[:] = 0.0` **原地**清零，而
   `a3d_node.on_cloud()` 用 `np.asarray(pose)` 给 `self.pose` 赋值 ——
   `np.asarray` 对 ndarray 返回同一个对象，于是 `self.pose is self.map.pose`，
   `map.clear()` 顺手把节点位姿也清了。
2. 即使断了别名，`_start_recovery()` / `_on_clear_map()` 仍然是
   **先 `map.clear()` 再读 `self.pose`**，读到的必然是被清掉的值。

第 1 层用行为测试锁，第 2 层用源码顺序检查锁（这两处逻辑嵌在 1300 行的
ROS 回调里，起一个真节点来测代价太大）。
"""
import inspect

import numpy as np

from a3d_nav import a3d_node
from a3d_nav.local_map import LocalMap


def _map(res: float = 0.15, half: float = 5.0, radius: float = 15.0) -> LocalMap:
    return LocalMap(res=res, half_extent=half, radius=radius)


# --------------------------------------------------------------- 第 1 层：别名
def test_clear_rebinds_pose_instead_of_zeroing_the_shared_array():
    """`clear()` 必须重新绑定 pose，不能原地清零外部还持有引用的数组。"""
    m = _map()
    m.pose[:] = [-9.481, -8.090, 0.0, -2.4]

    external = m.pose          # 模拟 a3d_node 里 self.pose 与 self.map.pose 同源
    m.clear()

    # 地图自己的位姿归零了
    assert np.allclose(m.pose, 0.0)
    # 但外部那个引用不受影响（以前这里会是 [0, 0, 0, 0]）
    assert np.allclose(external[:2], [-9.481, -8.090])


def test_clear_detaches_from_the_old_array():
    """清图后地图位姿和旧数组不再是同一个对象，后续写入互不影响。"""
    m = _map()
    m.pose[:] = [1.0, 2.0, 0.0, 0.3]
    old = m.pose
    m.clear()
    assert m.pose is not old
    m.pose[0] = 5.0
    assert old[0] == 1.0


def test_on_cloud_copies_the_pose_into_the_node():
    """`on_cloud` 必须 copy，不能让 self.pose 和 map.pose 共享内存。"""
    src = inspect.getsource(a3d_node.A3DNode.on_cloud)
    assert 'self.pose = np.asarray(pose, dtype=float)' not in src, (
        'np.asarray 对 ndarray 不复制 → self.pose 与 self.map.pose 变成同一个对象，'
        '任何 map.clear() 都会把节点位姿清零（2026-11-30 实测 bug）')
    assert 'copy=True' in src or 'np.array(pose' in src


# ------------------------------------------------- 第 2 层：先取位姿，再清图
def _assert_capture_before_clear(func, capture_marker: str) -> None:
    src = inspect.getsource(func)
    clear_at = src.find('.clear()')
    capture_at = src.find(capture_marker)
    assert clear_at >= 0, f'{func.__name__} 里找不到 .clear()'
    assert capture_at >= 0, f'{func.__name__} 里找不到位姿取值语句 {capture_marker!r}'
    assert capture_at < clear_at, (
        f'{func.__name__} 是"先清图再取位姿" —— 取到的必然是 (0,0)，'
        f'会把 dist 重置成 |goal|（2026-11-30 实测 bug）')


def test_recovery_captures_pose_before_clearing_the_map():
    _assert_capture_before_clear(a3d_node.A3DNode._start_recovery, 'px, py =')


def test_clear_service_captures_pose_before_clearing_the_map():
    _assert_capture_before_clear(a3d_node.A3DNode._on_clear_map, 'px, py =')


def test_clear_paths_do_not_read_the_dead_odom_xy():
    """清图恢复位姿时不能用 `self.odom_xy`。

    `use_odom_twist=false`（实车部署值）时 `on_odom()` 第一行就 return，
    `self.odom_xy` 永远是 zeros(2)，用它恢复位姿等于把坐标清零。
    """
    for fn in (a3d_node.A3DNode._on_clear_map, a3d_node.A3DNode._start_recovery):
        src = inspect.getsource(fn)
        assert 'self.odom_xy[0]' not in src and 'self.odom_xy[1]' not in src, (
            f'{fn.__name__} 还在用 self.odom_xy 恢复位姿；'
            f'use_odom_twist=false 时它是恒 (0,0) 的死变量')


def test_clear_paths_pin_last_odom_to_the_odom_source():
    """`last_odom` 要给 `predict()` 和 odom_xy 做差，必须取 odom 量。"""
    for fn in (a3d_node.A3DNode._on_clear_map, a3d_node.A3DNode._start_recovery):
        src = inspect.getsource(fn)
        assert 'self._current_odom_xy()' in src, (
            f'{fn.__name__} 没有把 map.last_odom 钉到当前 odom 值；'
            f'填地图位姿会让下一帧位移触发 |d|<1.0 的跳变门控被丢弃，'
            f'地图系与 odom 系永久错位')


def test_current_odom_xy_mirrors_on_cloud():
    """`_current_odom_xy()` 与 `on_cloud()` 取 odom_xy 的分支必须一致。"""
    helper = inspect.getsource(a3d_node.A3DNode._current_odom_xy)
    cloud = inspect.getsource(a3d_node.A3DNode.on_cloud)
    assert 'use_odom_twist' in helper
    assert 'use_odom_twist' in cloud
    assert 'pose_msg.position' in cloud or 'self.odom.pose.pose.position' in helper
