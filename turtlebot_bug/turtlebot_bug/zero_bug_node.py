
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, PointStamped
from sensor_msgs.msg import LaserScan, Imu
import math

# ---------------- PARAMETERS ----------------
GOAL_X = 7.0
GOAL_Y = -4.5
GOAL_TOLERANCE = 0.25
CLEAR_DIST = 0.3
LINEAR_SPEED = 0.15
ANGULAR_SPEED = 0.4
TIMER_PERIOD = 0.1
# --------------------------------------------

def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

class Bug0(Node):
    def __init__(self):
        super().__init__('bug0_node')

        # Publisher
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(PointStamped, '/TurtleBot3Burger/gps', self.gps_callback, 10)

        # Internal state
        self.robot_pose = None  # (x,y,yaw)
        self.scan = None
        self.state = "GOAL_SEEK"

        # Timer
        self.create_timer(TIMER_PERIOD, self.control_loop)

        self.get_logger().info("Bug0 navigation started")

    # ---------- Callbacks ----------
    def imu_callback(self, msg: Imu):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z
        yaw = math.atan2(siny, cosy)
        if self.robot_pose:
            x, y, _ = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            self.robot_pose = (0.0, 0.0, yaw)

    def gps_callback(self, msg: PointStamped):
        x, y = msg.point.x, msg.point.y
        if self.robot_pose:
            _, _, yaw = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            self.robot_pose = (x, y, 0.0)

    def scan_callback(self, msg: LaserScan):
        self.scan = msg

    # ---------- Helpers ----------
    def distance_to_goal(self):
        if not self.robot_pose:
            return float('inf')
        x, y, _ = self.robot_pose
        return math.hypot(GOAL_X - x, GOAL_Y - y)

    def angle_to_goal(self):
        if not self.robot_pose:
            return 0.0
        x, y, yaw = self.robot_pose
        goal_angle = math.atan2(GOAL_Y - y, GOAL_X - x)
        return normalize_angle(goal_angle - yaw)

    def is_path_clear(self):
        if not self.scan or not self.robot_pose:
            return False
        if self.angle_to_goal() >= 0 :
            angle = self.angle_to_goal() + 0.2  # Slightly to the right
        else:
            angle = self.angle_to_goal() - 0.2  # Slightly to the left
        idx = int((angle - self.scan.angle_min) / self.scan.angle_increment)
        idx = max(0, min(idx, len(self.scan.ranges)-1))
        dist = self.scan.ranges[idx]
        return dist > CLEAR_DIST

    def publish_drive(self, linear, angular):
        cmd = TwistStamped()
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)

    def publish_stop(self):
        self.publish_drive(0.0, 0.0)

    # ---------- Main control ----------
    def control_loop(self):
        if not self.robot_pose or not self.scan:
            return

        dist_goal = self.distance_to_goal()
        if dist_goal < GOAL_TOLERANCE:
            self.get_logger().info("Goal reached!")
            self.publish_stop()
            return

        if self.state == "GOAL_SEEK":
            if self.is_path_clear():
                # Move toward goal
                ang_err = self.angle_to_goal()
                self.publish_drive(LINEAR_SPEED, ang_err * 1.5)
            else:
                # Obstacle ahead -> switch to boundary follow
                self.state = "BOUNDARY_FOLLOW"
                self.get_logger().info("Switching to BOUNDARY_FOLLOW")

        elif self.state == "BOUNDARY_FOLLOW":
            if self.is_path_clear():
                # Line to goal clear again
                self.state = "GOAL_SEEK"
                self.get_logger().info("Switching to GOAL_SEEK")
            else:
                # Follow wall: turn if too close
                front = min(self.scan.ranges[len(self.scan.ranges)//3: 2*len(self.scan.ranges)//3])
                if front < CLEAR_DIST:
                    # Turn left
                    self.publish_drive(0.0, ANGULAR_SPEED)
                else:
                    # Move forward
                    self.publish_drive(LINEAR_SPEED * 0.8, 0.0)

# ----------------- Main -----------------
def main(args=None):
    rclpy.init(args=args)
    node = Bug0()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
