#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GNSS → NavSatFix：读 NMEA 串口，发布 /gnss/fix 给 a3d_odom 用。

    ros2 run a3d_nav gnss_fix --ros-args -p port:=/dev/ttyUSB0 -p baud:=9600

只在有定位解（GGA fix quality > 0）时发布 STATUS_FIX，其余情况发布 NO_FIX，
a3d_odom 会自动退回 IMU + 履带里程计。
"""

import argparse

import rclpy
from rclpy.node import Node
import json

from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


def dm2deg(value: str, hemi: str):
    dot = value.find('.')
    if dot < 3:
        return None
    try:
        deg = float(value[:dot - 2]) + float(value[dot - 2:]) / 60.0
    except ValueError:
        return None
    return -deg if hemi in ('S', 'W') else deg


class GnssFix(Node):
    def __init__(self, port: str, baud: int):
        super().__init__('gnss_fix')
        self.pub = self.create_publisher(NavSatFix, '/gnss/fix', 10)
        self.st_pub = self.create_publisher(String, '/gnss/status', 10)
        self.n_fix = 0
        self.n_nofix = 0
        if serial is None:
            self.get_logger().error('没有 pyserial：sudo apt install python3-serial')
            raise SystemExit(1)
        self.ser = serial.Serial(port, baud, timeout=0.5)
        self.get_logger().info(f'GNSS 串口 {port} @ {baud}，发布 /gnss/fix')
        self.create_timer(0.05, self.poll)

    def poll(self) -> None:
        try:
            raw = self.ser.readline()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'读串口失败: {exc}')
            return
        if not raw:
            return
        line = raw.decode('ascii', 'ignore').strip()
        if not line.startswith('$') or 'GGA' not in line.split(',')[0]:
            return
        p = line[1:].split('*')[0].split(',')
        if len(p) < 10:
            return
        fix_q = p[6] or '0'
        sats = 0
        try:
            sats = int(p[7]) if p[7] else 0
        except ValueError:
            pass
        st = String()
        st.data = json.dumps({"fix": int(fix_q) if fix_q.isdigit() else 0,
                              "sats": sats,
                              "hdop": float(p[8]) if p[8] else None,
                              "alive": True})
        self.st_pub.publish(st)
        if fix_q == '0':
            self.n_nofix += 1
            return
        lat = dm2deg(p[2], p[3]) if p[2] else None
        lon = dm2deg(p[4], p[5]) if p[4] else None
        if lat is None or lon is None:
            return
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gnss'
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude, msg.longitude = lat, lon
        try:
            msg.altitude = float(p[9])
        except (ValueError, IndexError):
            msg.altitude = 0.0
        try:
            hdop = float(p[8]) if p[8] else 1.5
        except ValueError:
            hdop = 1.5
        msg.position_covariance = [hdop * hdop] * 3 + [0.0] * 6
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub.publish(msg)
        self.n_fix += 1
        if self.n_fix % 10 == 1:
            self.get_logger().info(
                f'GNSS fix #{self.n_fix}: ({lat:.7f}, {lon:.7f}) q={fix_q}')


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=9600)
    a, ros_args = ap.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = GnssFix(a.port, a.baud)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 正常退出，别打 traceback（见 a3d_node.main 注释）
        if type(exc).__name__ not in ('ExternalShutdownException', 'RCLError'):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
