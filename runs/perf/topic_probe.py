#!/usr/bin/env python3
"""Subscribe to the A3DE topic chain and log rate / latency / payload per second."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, NavSatFix

OUT = sys.argv[1]
WITH_CLOUDS = '--with-clouds' in sys.argv[2:]
START = time.monotonic()


class Probe(Node):
    def __init__(self):
        super().__init__('perf_probe', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.last_sim = 0.0
        self.data = {}
        self.subs = []

        def mk(topic, msg, sensor=False, has_header=True):
            self.data[topic] = dict(n=0, age_sum=0.0, age_max=0.0, kb=0.0,
                                    has_header=has_header)
            cb = (lambda m, t=topic: self.cb(t, m))
            qos = qos_profile_sensor_data if sensor else 10
            self.create_subscription(msg, topic, cb, qos)

        mk('/clock', Clock, sensor=True, has_header=False)
        if WITH_CLOUDS:
            mk('/livox/lidar/points', PointCloud2, sensor=True)
        mk('/lio/odometry', Odometry)
        if WITH_CLOUDS:
            mk('/lio/local_map', PointCloud2, sensor=True)
        mk('/a3d/motion_setpoint', Twist, has_header=False)
        mk('/gnss/fix', NavSatFix, sensor=True)
        mk('/odom_true', Odometry)

    def cb(self, topic, msg):
        d = self.data[topic]
        d['n'] += 1
        if topic == '/clock':
            self.last_sim = msg.clock.sec + msg.clock.nanosec * 1e-9
            return
        if topic in ('/a3d/motion_setpoint', '/gnss/fix'):
            return
        stamp = None
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except Exception:
            pass
        if stamp is not None:
            now = self.get_clock().now()
            age = (now.nanoseconds * 1e-9) - stamp
            if 0.0 <= age < 10.0:
                d['age_sum'] += age
                d['age_max'] = max(d['age_max'], age)
        if topic in ('/lio/local_map', '/livox/lidar/points'):
            d['kb'] = msg.width * msg.height * msg.point_step / 1024.0


def main():
    rclpy.init()
    node = Probe()
    last = time.monotonic()
    last_sim = 0.0
    f = open(OUT, 'w')
    f.write('t_wall,sim_t,topic,n,hz,age_mean_ms,age_max_ms,kb\n')
    while True:
        rclpy.spin_once(node, timeout_sec=0.01)
        now = time.monotonic()
        if now - last < 1.0:
            continue
        dt = now - last
        last = now
        sim = node.last_sim
        sim_dt = sim - last_sim if last_sim else 0.0
        last_sim = sim
        for topic, d in node.data.items():
            n = d['n']
            d['n'] = 0
            hz = n / dt
            if d['has_header']:
                mean_age = (d['age_sum'] / n * 1000.0) if n else 0.0
            else:
                mean_age = 0.0
            f.write(f'{now - START:.2f},{sim:.3f},{topic},{n},{hz:.2f},'
                    f'{mean_age:.1f},{d["age_max"] * 1000.0:.1f},{d["kb"]:.1f}\n')
            d['age_sum'] = 0.0
            d['age_max'] = 0.0
        f.flush()
        if now - START > 1000:
            break


if __name__ == '__main__':
    main()
