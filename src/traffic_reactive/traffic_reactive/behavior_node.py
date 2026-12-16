# behavior_node : state machine DRIVE -> STOP -> TURN_LEFT/RIGHT -> DRIVE
# Subscribe : /traffic/state     (std_msgs/String, JSON dari perception_node)
#             /odom              (nav_msgs/Odometry)  -> untuk belok tepat 90 derajat
#             /safety/emergency  (std_msgs/Bool)      -> dari safety_node (opsional)
# Publish   : /cmd_vel           (geometry_msgs/Twist)
#             /behavior/state    (std_msgs/String)    -> state saat ini, untuk debug/demo

# pembungkus ROS 2 untuk otak tadi, tidak ada logika keputusan baru di sini
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String

from traffic_reactive.behavior_logic import (BehaviorConfig, Perception,
                                             TrafficStateMachine)

# mengubah orientasi dari odometri (quaternion) jadi sudut hadap (yaw)
def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BehaviorNode(Node):
    # deklarasi parameter, membuat publisher, subscriber, dan timer 20 Hz
    def __init__(self):
        super().__init__('behavior_node')
        defaults = BehaviorConfig()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('perception_timeout', 1.0)
        self.declare_parameter('emergency_timeout', 1.0)

        cfg = BehaviorConfig(**{k: float(self.get_parameter(k).value)
                                for k in vars(defaults)})
        self.sm = TrafficStateMachine(cfg)
        self.perc_timeout = float(self.get_parameter('perception_timeout').value)
        self.emg_timeout = float(self.get_parameter('emergency_timeout').value)

        self.perception = None
        self.perc_time = None
        self.pose = None
        self.emergency = False
        self.emg_time = None
        self.last_state = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/behavior/state', 10)
        self.create_subscription(String, '/traffic/state', self.on_traffic, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Bool, '/safety/emergency', self.on_emergency, 10)

        rate = float(self.get_parameter('control_rate').value)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info('behavior_node siap.')

    # waktu sekarang dalam detik
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # membaca JSON dari kamera, mengambil light dan arrow
    def on_traffic(self, msg: String):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn('JSON /traffic/state tidak valid', throttle_duration_sec=5.0)
            return
        self.perception = Perception(light=d.get('light', 'NONE'), arrow=d.get('arrow', 'NONE'))
        self.perc_time = self.now_s()

    # menyimpan posisi x, y, yaw
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    # menyimpan status rem darurat
    def on_emergency(self, msg: Bool):
        self.emergency = bool(msg.data)
        self.emg_time = self.now_s()

    # memanggil sm.step(), mengirim hasilnya ke /cmd_vel, dan mencatat perubahan state
    def on_timer(self):
        now = self.now_s()
        perc = self.perception
        if perc is not None and self.perc_time is not None and now - self.perc_time > self.perc_timeout:
            # kalau data kamera lebih tua dari 1 detik
            perc = Perception()          # data basi -> kita anggap tidak melihat apa-apa
        emergency = self.emergency and self.emg_time is not None and \
            now - self.emg_time <= self.emg_timeout

        v, w = self.sm.step(now, perc, self.pose, emergency)

        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

        if self.sm.state != self.last_state:
            self.get_logger().info(f'STATE: {self.last_state} -> {self.sm.state}')
            self.last_state = self.sm.state
        self.state_pub.publish(String(data=self.sm.state))

    # mengirim kecepatan nol saat program dimatikan
    def stop_robot(self):
        self.cmd_pub.publish(Twist())

# nyalakan node
def main(args=None):
    rclpy.init(args=args)
    node = BehaviorNode()
    try:
        rclpy.spin(node)        # menjaganya tetap berjalan (rclpy.spin)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_robot()
        except Exception:       # noqa: BLE001 - context bisa sudah mati saat shutdown
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
