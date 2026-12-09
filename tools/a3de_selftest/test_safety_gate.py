"""单独验证安全门控：合成 /a3d/status_raw + /a3d/motion_setpoint_raw，看转发结果。"""
import json, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

ESTOP = os.environ.get('A3DE_GATE_ESTOP', '/tmp/a3de_gate/.estop')

class T(Node):
    def __init__(self):
        super().__init__('gate_test')
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_status = self.create_publisher(String, '/a3d/status_raw', q)
        self.pub_sp = self.create_publisher(Twist, '/a3d/motion_setpoint_raw', q)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', q)
        # 门控要求定位在线：合成一条 20 Hz 的 ENU 位姿（V3 是 /a3d/odometry，
        # V2 是 /lio/odometry —— 用 env 覆盖，默认按 V3）
        odom_topic = os.environ.get('A3DE_POSE_TOPIC', '/a3d/odometry')
        self.pub_odom = self.create_publisher(Odometry, odom_topic, q)
        self.out = Twist(); self.n = 0
        self.create_subscription(Twist, '/a3d/motion_setpoint', self.on_out, q)
        self.create_timer(0.05, self.tick)
    def on_out(self, m): self.out = m; self.n += 1
    def tick(self):
        h = [0.5]*24
        self.pub_status.publish(String(data=json.dumps({
            'state':'NAVIGATE','dist':6.0,'theta':0.1,'v_ratio':0.5,'h':h,
            'i_goal':3,'best_path':3,'flatness':[0.99]*24,'candidates':[2]*24,
            'valid_cells':48})))
        t = Twist(); t.linear.x = 0.20; t.angular.z = 0.10   # 假指令：非零
        self.pub_sp.publish(t)
        od = Odometry(); od.header.frame_id='enu'; od.child_frame_id='base_link'
        od.pose.pose.position.x = 0.2; od.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(od)

def main():
    os.makedirs(os.path.dirname(ESTOP) or '/tmp', exist_ok=True)
    if os.path.exists(ESTOP): os.remove(ESTOP)
    rclpy.init(); n = T()
    res = []
    def step(sec, label):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        v, w = n.out.linear.x, n.out.angular.z
        return v, w
    # A: 无目标
    v, w = step(1.5, 'no goal')
    okA = abs(v) < 1e-9 and abs(w) < 1e-9
    res.append(('无目标→零速', okA, f'v={v:.3f} w={w:.3f}'))
    # B: 给目标
    g = PoseStamped(); g.header.frame_id='map'; g.pose.position.x=6.0; g.pose.orientation.w=1.0
    for _ in range(5): n.pub_goal.publish(g); rclpy.spin_once(n, timeout_sec=0.05)
    v, w = step(1.5, 'goal')
    okB = abs(v-0.20) < 1e-6 and abs(w-0.10) < 1e-6
    res.append(('有目标→透传(v=0.2,w=0.1)', okB, f'v={v:.3f} w={w:.3f}'))
    # C: 拉闩锁
    open(ESTOP,'w').write('1')
    v, w = step(1.5, 'estop')
    okC = abs(v) < 1e-9 and abs(w) < 1e-9
    res.append(('闩锁→零速', okC, f'v={v:.3f} w={w:.3f}'))
    # D: 解闩锁
    os.remove(ESTOP)
    v, w = step(1.5, 'release')
    okD = abs(v-0.20) < 1e-6
    res.append(('解除→恢复透传', okD, f'v={v:.3f} w={w:.3f}'))
    print()
    for name, ok, d in res:
        print(f'   [{"PASS" if ok else "FAIL"}] {name:26s} {d}')
    print('RESULT:', 'PASS' if all(r[1] for r in res) else 'FAIL')
    n.destroy_node(); rclpy.shutdown()

main()
