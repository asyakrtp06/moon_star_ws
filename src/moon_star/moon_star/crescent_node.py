import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from moon_star.trail import Trail


def build_crescent(R=3.0, r=2.4, d=1.2, step=0.12):
    """Hilal: dis daire (merkez 0,0) ve ic daire (merkez d,0) kesisim noktalarinda birlesir."""
    ix = (R * R - r * r + d * d) / (2 * d)
    iy = math.sqrt(R * R - ix * ix)
    top = (ix, iy)
    bottom = (ix, -iy)
    a_out = math.atan2(iy, ix)
    a_in = math.atan2(iy, ix - d)
    pts = [top]
    # dis yay: ust kesisimden alt kesisime (buyuk yay, sol taraftan)
    sweep = 2 * math.pi - 2 * a_out
    n = max(2, int(R * sweep / step))
    for i in range(1, n):
        a = a_out + sweep * i / n
        pts.append((R * math.cos(a), R * math.sin(a)))
    pts.append(bottom)
    # ic yay: alt kesisimden ust kesisime
    sweep_in = 2 * math.pi - 2 * a_in
    n = max(2, int(r * sweep_in / step))
    for i in range(1, n):
        a = (2 * math.pi - a_in) - sweep_in * i / n
        pts.append((d + r * math.cos(a), r * math.sin(a)))
    pts.append(top)
    return pts


class CrescentNode(Node):
    def __init__(self):
        super().__init__('crescent_node')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.rem_pub = self.create_publisher(Float32, '/remaining_distance', 10)
        self.done_pub = self.create_publisher(Bool, '/crescent_done', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_service(Trigger, '/start_crescent', self.start_cb)

        self.trail = Trail(self, 'crescent_dot')
        self.path = build_crescent()
        self.idx = 0
        self.running = False
        self.x = self.y = self.yaw = 0.0
        self.create_timer(0.05, self.loop)
        self.declare_parameter('auto', False)
        if self.get_parameter('auto').value:
            self.got_odom = False
            self.auto_timer = self.create_timer(10.0, self.auto_start)
        self.get_logger().info('Crescent node ready. Call /start_crescent')

    def auto_start(self):
        if not getattr(self, 'got_odom', False):
            return
        self.auto_timer.cancel()
        if not self.running:
            self.idx = 0
            self.running = True
            self.get_logger().info('Auto mode: crescent started')

    def odom_cb(self, msg):
        self.got_odom = True
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def start_cb(self, request, response):
        if self.running:
            response.success = False
            response.message = 'Already running'
        else:
            self.idx = 0
            self.running = True
            response.success = True
            response.message = 'Crescent started'
            self.get_logger().info('Crescent started')
        return response

    def remaining(self):
        rem = math.hypot(self.path[self.idx][0] - self.x,
                         self.path[self.idx][1] - self.y)
        for i in range(self.idx, len(self.path) - 1):
            rem += math.hypot(self.path[i + 1][0] - self.path[i][0],
                              self.path[i + 1][1] - self.path[i][1])
        return rem

    def loop(self):
        if not self.running:
            return
        at_tip = self.idx in (0, 1, len(self.path) - 2, len(self.path) - 1)
        if self.idx >= 1 and not at_tip:
            self.trail.update(self.x, self.y)
        self.rem_pub.publish(Float32(data=float(self.remaining())))
        tx, ty = self.path[self.idx]
        dist = math.hypot(tx - self.x, ty - self.y)
        if dist < 0.10:
            self.idx += 1
            if self.idx >= len(self.path):
                self.cmd_pub.publish(Twist())
                self.running = False
                self.rem_pub.publish(Float32(data=0.0))
                self.done_pub.publish(Bool(data=True))
                self.get_logger().info('Crescent finished')
            return
        err = math.atan2(ty - self.y, tx - self.x) - self.yaw
        err = math.atan2(math.sin(err), math.cos(err))
        cmd = Twist()
        cmd.angular.z = max(-1.5, min(1.5, 2.0 * err))
        cmd.linear.x = 0.25 if abs(err) < 0.25 else 0.0
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = CrescentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
