import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from moon_star.trail import Trail

CX, CY, R = 2.2, 0.0, 0.9   # yildiz merkezi ve yaricapi


def build_star():
    """Pentagram: koseler 0,2,4,1,3 sirasiyla gezilir, sonra basa donulur."""
    verts = [(CX + R * math.cos(math.radians(90 + 72 * k)),
              CY + R * math.sin(math.radians(90 + 72 * k))) for k in range(5)]
    return [verts[i] for i in (0, 2, 4, 1, 3, 0)]


class StarNode(Node):
    def __init__(self):
        super().__init__('star_node')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.rem_pub = self.create_publisher(Float32, '/remaining_distance', 10)
        self.done_pub = self.create_publisher(Bool, '/star_done', 10)
        self.create_subscription(Bool, '/crescent_done', self.crescent_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_service(Trigger, '/continue_star', self.continue_cb)

        self.trail = Trail(self, 'star_dot', color='1 1 1')
        self.path = build_star()
        self.idx = 0
        self.running = False
        self.waiting = False
        self.x = self.y = self.yaw = 0.0
        self.create_timer(0.05, self.loop)
        self.declare_parameter('auto', False)
        self.declare_parameter('corner_wait', 3.0)
        self.auto = self.get_parameter('auto').value
        self.corner_wait = self.get_parameter('corner_wait').value
        self.wait_start = None
        self.get_logger().info('Star node ready. Waiting for /crescent_done')

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def crescent_cb(self, msg):
        if msg.data and not self.running:
            self.idx = 0
            self.waiting = False
            self.running = True
            self.get_logger().info('Crescent done -> star started')

    def continue_cb(self, request, response):
        if self.running and self.waiting:
            self.idx += 1
            self.waiting = False
            response.success = True
            response.message = 'Continuing to next corner'
            self.get_logger().info('Continue received')
        else:
            response.success = False
            response.message = 'Not waiting at a corner'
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
        if self.waiting:
            self.cmd_pub.publish(Twist())   # kosede dur
            if self.auto and self.wait_start is not None:
                waited = (self.get_clock().now() - self.wait_start).nanoseconds / 1e9
                if waited >= self.corner_wait:
                    self.idx += 1
                    self.waiting = False
                    self.get_logger().info('Auto mode: continuing')
            return
        self.rem_pub.publish(Float32(data=float(self.remaining())))
        if self.idx >= 1:                   # ilk gecis yolunda iz yok
            self.trail.update(self.x, self.y)
        tx, ty = self.path[self.idx]
        dist = math.hypot(tx - self.x, ty - self.y)
        if dist < 0.1:
            self.cmd_pub.publish(Twist())
            if self.idx == len(self.path) - 1:
                self.running = False
                self.rem_pub.publish(Float32(data=0.0))
                self.done_pub.publish(Bool(data=True))
                self.get_logger().info('Star finished')
            else:
                self.waiting = True
                self.wait_start = self.get_clock().now()
                self.get_logger().info(
                    f'Corner {self.idx + 1}/5 reached. Call /continue_star')
            return
        err = math.atan2(ty - self.y, tx - self.x) - self.yaw
        err = math.atan2(math.sin(err), math.cos(err))
        cmd = Twist()
        cmd.angular.z = max(-1.5, min(1.5, 2.0 * err))
        cmd.linear.x = min(0.3, dist) if abs(err) < 0.4 else 0.0
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = StarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
