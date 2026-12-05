#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GNSS → NavSatFix：读 NMEA 串口，发布 /gnss/fix 给 a3d_odom 用。

    ros2 run a3d_nav gnss_fix --ros-args -p port:=/dev/ttyUSB0 -p baud:=9600

只在有定位解（GGA fix quality > 0）时发布 STATUS_FIX，其余情况发布 NO_FIX，
a3d_odom 会自动退回 IMU + 履带里程计。
"""

import argparse
import time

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
        self.last_gga_t = 0.0
        self.alive_reported = True
        if serial is None:
            self.get_logger().error('没有 pyserial：sudo apt install python3-serial')
            raise SystemExit(1)
        self.ser = serial.Serial(port, baud, timeout=0.5)
        self.get_logger().info(f'GNSS 串口 {port} @ {baud}，发布 /gnss/fix')
        self.create_timer(0.05, self.poll)

    def _publish_status(self, fix: int, sats: int, hdop, alive: bool) -> None:
        st = String()
        st.data = json.dumps({"fix": int(fix), "sats": int(sats),
                              "hdop": hdop, "alive": bool(alive)})
        self.st_pub.publish(st)

    def poll(self) -> None:
        try:
            raw = self.ser.readline()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'读串口失败: {exc}')
            return
        if not raw:
            # 串口没数据：1.5 s 没收到 GGA 就报 alive=false，
            # 让 a3d_odom 的门控进入 lost 而不是一直以为 GNSS 还在。
            if self.last_gga_t and (time.time() - self.last_gga_t) > 1.5:
                if self.alive_reported:
                    self.alive_reported = False
                    self.get_logger().warning('GNSS 无数据（>1.5 s），alive=false')
                self._publish_status(0, 0, None, False)
            return
        line = raw.decode('ascii', 'ignore').strip()
        if not line.startswith('$') or 'GGA' not in line.split(',')[0]:
            return
        p = line[1:].split('*')[0].split(',')
        if len(p) < 10:
            return
        self.last_gga_t = time.time()
        self.alive_reported = True
        fix_q = p[6] or '0'
        sats = 0
        try:
            sats = int(p[7]) if p[7] else 0
        except ValueError:
            pass
        hdop = None
        try:
            hdop = float(p[8]) if p[8] else None
        except ValueError:
            pass
        self._publish_status(int(fix_q) if fix_q.isdigit() else 0, sats, hdop, True)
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
        cov_h = hdop if hdop else 1.5
        msg.position_covariance = [cov_h * cov_h] * 3 + [0.0] * 6
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub.publish(msg)
        self.n_fix += 1
        if self.n_fix % 10 == 1:
            self.get_logger().info(
                f'GNSS fix #{self.n_fix}: ({lat:.7f}, {lon:.7f}) q={fix_q} '
                f'sats={sats} hdop={hdop}')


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
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 已经被信号处理关过了
            pass


if __name__ == '__main__':
    main()
