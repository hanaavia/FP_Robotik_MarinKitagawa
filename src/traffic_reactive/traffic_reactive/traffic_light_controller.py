"""traffic_light_controller: mengganti warna lampu lalu lintas di Gazebo Harmonic.

Cara kerja: model lampu warna baru di-spawn lewat service Gazebo
/world/<world_name>/create, lalu model lama dihapus lewat /world/<world_name>/remove
(keduanya disediakan plugin UserCommands di world). Service ini dipanggil langsung
dengan gz-transport (Python), karena ros_gz_bridge tidak meneruskan service spawn.
Node ini juga men-spawn papan panah di persimpangan T sesuai parameter
`arrow_direction` (left/right) supaya skenario bisa diganti tanpa mengedit world.

Publish   : /traffic_light/color (std_msgs/String) -> warna aktual (ground truth)
Subscribe : /traffic_light/set   (std_msgs/String) -> paksa warna saat demo:
            RED / GREEN / YELLOW, atau AUTO untuk kembali ke siklus timer.
"""
import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import String

from traffic_reactive.scene_models import LAMP_RGB, arrow_sdf, lamp_sdf

SERVICE_TIMEOUT_MS = 2000


class TrafficLightController(Node):
    def __init__(self):
        super().__init__('traffic_light_controller')
        p = self.declare_parameter
        p('world_name', 'traffic_t_junction')
        p('lamp_xyz', [0.0, 3.925, 0.65])
        p('sequence', ['RED', 'GREEN', 'YELLOW'])
        p('durations', [12.0, 10.0, 3.0])   # detik, sesuai urutan `sequence`
        p('initial_hold', 25.0)             # fase pertama dibuat lebih lama agar robot sempat berhenti
        p('arrow_direction', 'left')
        p('arrow_xyz', [0.0, 8.94, 0.30])
        p('spawn_arrow', True)

        gp = self.get_parameter
        world = str(gp('world_name').value)
        self.create_srv = f'/world/{world}/create'
        self.remove_srv = f'/world/{world}/remove'
        self.lamp_xyz = list(gp('lamp_xyz').value)
        self.sequence = [c.upper() for c in gp('sequence').value]
        self.durations = [float(d) for d in gp('durations').value]
        if len(self.sequence) != len(self.durations) or not self.sequence:
            raise ValueError('sequence dan durations harus sama panjang')
        for c in self.sequence:
            if c not in LAMP_RGB:
                raise ValueError(f'Warna tidak dikenal: {c}')
        self.initial_hold = float(gp('initial_hold').value)
        self.arrow_dir = str(gp('arrow_direction').value).lower()
        self.arrow_xyz = list(gp('arrow_xyz').value)
        self.spawn_arrow = bool(gp('spawn_arrow').value)

        self.gz = GzNode()
        self.color_pub = self.create_publisher(String, '/traffic_light/color', 10)
        self.create_subscription(String, '/traffic_light/set', self.on_set, 10)

        self.ready = False
        self.auto = True
        self.index = 0
        self.phase_start = None
        self.phase_len = self.initial_hold
        self.current_color = None
        self.current_name = None
        self.counter = 0

        self.create_timer(0.2, self.on_timer)
        self.get_logger().info(f'Menunggu service {self.create_srv} dari Gazebo...')

    # ------------------------------------------------------------------ timer
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def gazebo_ready(self) -> bool:
        services = self.gz.service_list()
        return self.create_srv in services and self.remove_srv in services

    def on_timer(self):
        if not self.ready:
            if not self.gazebo_ready():
                return
            self.ready = True
            self.get_logger().info('Gazebo siap. Spawn lampu & papan panah.')
            if self.spawn_arrow:
                self.spawn('arrow_sign', arrow_sdf('arrow_sign', self.arrow_dir), self.arrow_xyz)
            self.phase_start = self.now_s()
            self.set_color(self.sequence[0])
            return

        if self.current_color:
            self.color_pub.publish(String(data=self.current_color))

        if self.auto and self.now_s() - self.phase_start >= self.phase_len:
            self.index = (self.index + 1) % len(self.sequence)
            self.phase_start = self.now_s()
            self.phase_len = self.durations[self.index]
            self.set_color(self.sequence[self.index])

    def on_set(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == 'AUTO':
            self.auto = True
            self.phase_start = self.now_s()
            self.get_logger().info('Mode AUTO (siklus timer).')
        elif cmd in LAMP_RGB:
            self.auto = False
            self.get_logger().info(f'Mode MANUAL: {cmd}')
            if self.ready:
                self.set_color(cmd)
        else:
            self.get_logger().warn(f'Perintah tidak dikenal: {msg.data}')

    # -------------------------------------------------------- spawn / remove
    def set_color(self, color: str):
        """Spawn lampu warna baru dulu, baru hapus yang lama (supaya tidak berkedip)."""
        if color == self.current_color:
            return
        self.counter += 1
        name = f'traffic_lamp_{self.counter}'
        self.get_logger().info(f'Lampu -> {color}')
        if not self.spawn(name, lamp_sdf(name, color), self.lamp_xyz):
            return
        old, self.current_color, self.current_name = self.current_name, color, name
        if old:
            self.remove(old)

    def spawn(self, name: str, xml: str, xyz) -> bool:
        req = EntityFactory()
        req.name = name
        req.sdf = xml
        req.allow_renaming = False
        req.pose.position.x, req.pose.position.y, req.pose.position.z = map(float, xyz)
        req.pose.orientation.w = 1.0
        ok, rep = self.gz.request(self.create_srv, req, EntityFactory, Boolean,
                                  SERVICE_TIMEOUT_MS)
        if not (ok and rep.data):
            self.get_logger().error(f'Gagal spawn {name} lewat {self.create_srv}')
            return False
        return True

    def remove(self, name: str) -> bool:
        req = Entity()
        req.name = name
        req.type = Entity.MODEL
        ok, rep = self.gz.request(self.remove_srv, req, Entity, Boolean, SERVICE_TIMEOUT_MS)
        if not (ok and rep.data):
            self.get_logger().warn(f'Gagal menghapus {name} lewat {self.remove_srv}')
            return False
        return True


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightController()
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
