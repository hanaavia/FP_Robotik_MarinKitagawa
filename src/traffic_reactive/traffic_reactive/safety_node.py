# safety_node adalah rem darurat dari LiDAR
# subscribe : /scan              (sensor_msgs/LaserScan)
# publish   : /safety/emergency  (std_msgs/Bool)
# kita ambil jarak minimum di sektor depan (+-front_angle_deg) 
# jika < stop_distance -> emergency=True, baru dilepas jika > clear_distance (histeresis, anti-kedip)

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

# memeriksa semua sinar LiDAR, membuang yang tidak valid, lalu mencari jarak terdekat hanya di sektor depan ±20 derajat
def front_min_distance(scan: LaserScan, half_angle: float) -> float:
    best = math.inf
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        ang = math.atan2(math.sin(scan.angle_min + i * scan.angle_increment),
                         math.cos(scan.angle_min + i * scan.angle_increment))
        if abs(ang) <= half_angle and r < best:
            best = r
    return best


class SafetyNode(Node):
    # menyiapkan parameter, subscribe /scan, publish /safety/emergency
    def __init__(self):
        super().__init__('safety_node')
        self.declare_parameter('front_angle_deg', 20.0)
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('clear_distance', 0.50)
        self.half_angle = math.radians(float(self.get_parameter('front_angle_deg').value))
        self.stop_d = float(self.get_parameter('stop_distance').value)
        self.clear_d = float(self.get_parameter('clear_distance').value)
        self.emergency = False

        self.pub = self.create_publisher(Bool, '/safety/emergency', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'safety_node siap (stop < {self.stop_d:.2f} m).')

    # jarak < 0.35 m → rem aktif
    def on_scan(self, scan: LaserScan):
        d = front_min_distance(scan, self.half_angle)
        if not self.emergency and d < self.stop_d:                                  # jarak < 0.35 m → rem aktif
            self.emergency = True
            self.get_logger().warn(f'REM DARURAT! halangan {d:.2f} m di depan')
        elif self.emergency and d > self.clear_d:                                   # rem baru dilepas kalau jarak > 0.50 m
            self.emergency = False
            self.get_logger().info('Jalur aman kembali.')
        self.pub.publish(Bool(data=self.emergency))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
