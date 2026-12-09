"""航向来源的降级路径：驱动不发姿态时必须回退到 /odom 的 yaw。

板上 Mid-360 的 IMU 只出 gyro+acc（Livox 协议 6 个 float），
``livox_ros_driver2`` 从不填 ``orientation`` → 每帧都是 (0,0,0,1)。
V3 的 ``fused`` 路径是 ``yaw = imu_yaw + yaw_corr``，如果 ``imu_yaw`` 恒为 0，
航向就被**冻在零偏修正那一项**上（实测手转 90° 车头不动于图），必须回退。
"""
import math
import types

import numpy as np

from a3d_nav.source_v15 import SourceV15, attitude_ok


class _Q:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class _Odom:
    """只带 ``pose.pose.orientation``，够 ``_yaw_inputs`` 用。"""

    def __init__(self, q):
        self.pose = types.SimpleNamespace(
            pose=types.SimpleNamespace(orientation=q))


class _Stub:
    """``_yaw_inputs`` 只用到这几个属性，不需要真 rclpy 节点。"""

    def __init__(self, imu_q, gyro_z, odom_yaw, yaw_source='fused'):
        self.yaw_source = yaw_source
        self.imu_q = imu_q
        self.imu_gyro = np.array([0.0, 0.0, gyro_z])
        self._odom_yaw = odom_yaw

    def _imu_at(self, _stamp):
        return self.imu_q, self.imu_acc_dummy, self.imu_gyro

    imu_acc_dummy = None


def yaw_inputs(stub, stamp=10.0):
    return SourceV15._yaw_inputs(stub, _Odom(_Q(0.0, 0.0,
                                                math.sin(stub._odom_yaw / 2),
                                                math.cos(stub._odom_yaw / 2))),
                                 stamp)


# --------------------------------------------------------- attitude_ok
def test_identity_quaternion_is_not_an_attitude():
    assert attitude_ok((0.0, 0.0, 0.0, 1.0)) is False
    assert attitude_ok([0.0, 0.0, 0.0, -1.0]) is False


def test_real_quaternion_is_an_attitude():
    half = math.radians(30.0) / 2.0
    assert attitude_ok((0.0, 0.0, math.sin(half), math.cos(half))) is True


def test_missing_or_degenerate_quaternion():
    assert attitude_ok(None) is False
    assert attitude_ok((0.0, 0.0, 0.0, 0.0)) is False
    assert attitude_ok((float('nan'), 0.0, 0.0, 1.0)) is False


# ------------------------------------------- 恒等四元数时回退 /odom 的 yaw
def test_identity_imu_falls_back_to_odom_yaw():
    """板上实际情形：IMU 姿态恒等 → 航向必须来自 /odom，而不是 0。"""
    stub = _Stub(imu_q=(0.0, 0.0, 0.0, 1.0), gyro_z=0.22,
                 odom_yaw=math.radians(90.0))
    yaw_imu, wz = yaw_inputs(stub)
    assert abs(yaw_imu - math.radians(90.0)) < 1e-6
    # gyro z 仍要给出：ZARU 零偏估计只靠它
    assert wz is not None and abs(wz - 0.22) < 1e-12


def test_real_imu_attitude_wins_over_odom():
    half = math.radians(-40.0) / 2.0
    stub = _Stub(imu_q=(0.0, 0.0, math.sin(half), math.cos(half)), gyro_z=0.0,
                 odom_yaw=math.radians(90.0))
    yaw_imu, _ = yaw_inputs(stub)
    assert abs(yaw_imu - math.radians(-40.0)) < 1e-6


def test_heading_advances_with_odom_and_bias_correction():
    """``fused`` 的合成公式：yaw = imu_yaw(=odom) + yaw_corr。"""
    stub = _Stub(imu_q=(0.0, 0.0, 0.0, 1.0), gyro_z=0.22,
                 odom_yaw=math.radians(30.0))
    yaw_imu, _ = yaw_inputs(stub)
    corr = math.radians(-1.0)
    fused = math.atan2(math.sin(yaw_imu + corr), math.cos(yaw_imu + corr))
    assert abs(math.degrees(fused) - 29.0) < 1e-6


def test_imu_mode_also_falls_back_on_a_fake_quaternion():
    """``yaw_source='imu'`` 也不该拿恒等四元数当航向 0。

    这个模式在上游是"复现旧仿真结果"用的；仿真 IMU 有真姿态，走不到回退分支。
    真机上恒等四元数会让航向冻在 0，所以回退对**所有**模式都生效。
    """
    stub = _Stub(imu_q=(0.0, 0.0, 0.0, 1.0), gyro_z=0.0,
                 odom_yaw=math.radians(90.0), yaw_source='imu')
    yaw_imu, wz = yaw_inputs(stub)
    assert abs(yaw_imu - math.radians(90.0)) < 1e-6
    assert wz is not None


def test_imu_mode_uses_the_latest_imu_sample_when_real():
    """有真姿态时 ``imu`` 模式必须仍取"最新样本"（不查表），保持可复现。"""
    half = math.radians(70.0) / 2.0
    stub = _Stub(imu_q=(0.0, 0.0, math.sin(half), math.cos(half)), gyro_z=0.1,
                 odom_yaw=math.radians(-90.0), yaw_source='imu')
    yaw_imu, wz = yaw_inputs(stub)
    assert abs(yaw_imu - math.radians(70.0)) < 1e-6
    assert abs(wz - 0.1) < 1e-12
