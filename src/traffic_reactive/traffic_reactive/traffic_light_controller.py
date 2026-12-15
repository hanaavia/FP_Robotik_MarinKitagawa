"""traffic_light_controller: mengganti warna lampu lalu lintas di Gazebo.

Cara kerja: model lampu warna baru di-spawn (/spawn_entity), lalu model lama
dihapus (/delete_entity). Juga men-spawn papan panah di persimpangan T sesuai
parameter `arrow_direction` (left/right) supaya skenario bisa diganti tanpa
mengedit world.

Publish   : /traffic_light/color (std_msgs/String) -> warna aktual (ground truth)
Subscribe : /traffic_light/set   (std_msgs/String) -> paksa warna saat demo:
            RED / GREEN / YELLOW, atau AUTO untuk kembali ke siklus timer.
"""
import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from std_msgs.msg import String

from traffic_reactive.scene_models import LAMP_RGB, arrow_sdf, lamp_sdf


def make_pose(x, y, z) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.w = 1.0
    return p


class TrafficLightController(Node):
    def __init__(self):
        super().__init__('traffic_light_controller')
        p = self.declare_parameter
        p('lamp_xyz', [0.0, 3.925, 0.65])
        p('sequence', ['RED', 'GREEN', 'YELLOW'])
        p('durations', [12.0, 10.0, 3.0])   # detik, sesuai urutan `sequence`
        p('initial_hold', 25.0)             # fase pertama dibuat lebih lama agar robot sempat berhenti
        p('arrow_direction', 'left')
        p('arrow_xyz', [0.0, 8.94, 0.30])
        p('spawn_arrow', True)

        gp = self.get_parameter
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

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_cli = self.create_client(DeleteEntity, '/delete_entity')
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
        self.busy = False
        self.pending_color = None

        self.create_timer(0.2, self.on_timer)
        self.get_logger().info('Menunggu service /spawn_entity dari Gazebo...')

    # ------------------------------------------------------------------ timer
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if not self.ready:
            if not (self.spawn_cli.service_is_ready() and self.delete_cli.service_is_ready()):
                return
            self.ready = True
            self.get_logger().info('Gazebo siap. Spawn lampu & papan panah.')
            if self.spawn_arrow:
                self.spawn('arrow_sign', arrow_sdf('arrow_sign', self.arrow_dir),
                           self.arrow_xyz, None)
            self.phase_start = self.now_s()
            self.request_color(self.sequence[0])
            return

        if self.current_color:
            self.color_pub.publish(String(data=self.current_color))

        if self.auto and self.now_s() - self.phase_start >= self.phase_len:
            self.index = (self.index + 1) % len(self.sequence)
            self.phase_start = self.now_s()
            self.phase_len = self.durations[self.index]
            self.request_color(self.sequence[self.index])

    def on_set(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == 'AUTO':
            self.auto = True
            self.phase_start = self.now_s()
            self.get_logger().info('Mode AUTO (siklus timer).')
        elif cmd in LAMP_RGB:
            self.auto = False
            self.get_logger().info(f'Mode MANUAL: {cmd}')
            self.request_color(cmd)
        else:
            self.get_logger().warn(f'Perintah tidak dikenal: {msg.data}')

    # -------------------------------------------------------- spawn / delete
    def request_color(self, color: str):
        if self.busy:
            self.pending_color = color
            return
        if color == self.current_color:
            return
        self.busy = True
        self.counter += 1
        name = f'traffic_lamp_{self.counter}'
        old = self.current_name
        self.get_logger().info(f'Lampu -> {color}')

        def after_spawn(ok):
            if ok:
                self.current_color, self.current_name = color, name
                if old:
                    self.delete(old)
            self.busy = False
            if self.pending_color and self.pending_color != self.current_color:
                nxt, self.pending_color = self.pending_color, None
                self.request_color(nxt)

        self.spawn(name, lamp_sdf(name, color), self.lamp_xyz, after_spawn)

    def spawn(self, name, xml, xyz, done_cb):
        req = SpawnEntity.Request()
        req.name = name
        req.xml = xml
        req.initial_pose = make_pose(*xyz)
        req.reference_frame = 'world'
        fut = self.spawn_cli.call_async(req)

        def _done(f):
            res = f.result()
            ok = res is not None and res.success
            if not ok:
                self.get_logger().error(f'Gagal spawn {name}: {getattr(res, "status_message", "?")}')
            if done_cb:
                done_cb(ok)
        fut.add_done_callback(_done)

    def delete(self, name):
        req = DeleteEntity.Request()
        req.name = name
        self.delete_cli.call_async(req)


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
