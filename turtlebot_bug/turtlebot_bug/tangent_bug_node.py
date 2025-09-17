#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import PointStamped
import math

# ---------------- PARAMETERS ----------------
GOAL_X = 7.0       # goal in Webots coordinates
GOAL_Y = -4.5
GOAL_TOLERANCE = 0.2  # meters
CLEAR_DIST = 0.35      # safe clearance (robot radius + margin)
FRONT_ANGLE_WINDOW = 45.0  # degrees for front check
LINEAR_SPEED = 0.15
ANGULAR_SPEED_GAIN = 1.5
BOUNDARY_ANG_SPEED = 0.4
TIMER_PERIOD = 0.1
# --------------------------------------------

def normalize_angle(angle):
    """Normalize to [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))

class TangentBug(Node):
    def __init__(self):
        super().__init__('tangent_bug_node')

        # Publisher
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(PointStamped, '/TurtleBot3Burger/gps', self.gps_callback, 10)

        # Internal state
        self.robot_pose = None
        self.latest_scan = None
        self.state = "GOAL_SEEK"
        self.best_dist_to_goal = float('inf')
        self.hit_point = None
        self._boundary_follow_dir = 1  # 1=left, -1=right

        # Timer loop
        #self.create_timer(TIMER_PERIOD, self.control_loop)

        self.get_logger().info("Tangent Bug node started (Webots GPS + IMU + LIDAR)")

    # ----------------- Callbacks -----------------
    #IMU to get the orientation of the robot based on yaw
    def imu_callback(self, msg: Imu):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z
        yaw = math.atan2(siny, cosy)
        self.get_logger().info(f"Robot yaw updated: {math.degrees(yaw):.2f}° degrees")
        if self.robot_pose:
            x, y, _ = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            self.robot_pose = (0.0, 0.0, yaw)
        
    #GPS is necessary to get the position of the robot in the world frame
    def gps_callback(self, msg: PointStamped):
        x = msg.point.x
        y = msg.point.y
        if self.robot_pose:
            _, _, yaw = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            self.robot_pose = (x, y, 0.0)
        self.get_logger().info(f"Robot pose updated: x={x:.2f}, y={y:.2f}")

    #Check for obstacles with LIDAR
    def scan_callback(self, msg: LaserScan):
        self.latest_scan = min(msg.ranges)
        self.get_logger().info(f"obstacle detected: {min(msg.ranges):.2f} m at angle {msg.ranges.index(self.latest_scan):.2f}° degrees")

    # ----------------- Helpers -----------------
    def angle_to_index(self, scan: LaserScan, angle_rad: float):
        # Clamp angle within scan limits
        clamped_angle = max(scan.angle_min, min(scan.angle_max, angle_rad))
        idx = int(round((clamped_angle - scan.angle_min) / scan.angle_increment))
        idx = max(0, min(idx, len(scan.ranges)-1))
        return idx

    def is_direction_clear(self, goal_angle_world: float, clearance=CLEAR_DIST, window_deg=FRONT_ANGLE_WINDOW):
        """Check if path toward a goal angle is clear in LIDAR"""
        if not self.latest_scan or not self.robot_pose:
            return False

        yaw = self.robot_pose[2]
        rel_angle = normalize_angle(goal_angle_world - yaw)

        half_window = math.radians(window_deg / 2)
        start_angle = rel_angle - half_window
        end_angle = rel_angle + half_window

        scan = self.latest_scan
        start_idx = self.angle_to_index(scan, start_angle)
        end_idx = self.angle_to_index(scan, end_angle)

        min_r = float('inf')
        for idx in range(start_idx, end_idx+1):
            r = scan.ranges[idx]
            if r != r and r != float('inf'):
                continue
            if r < min_r:
                min_r = r
            if r < clearance:
                return False

        self.get_logger().debug(f"Goal rel angle {math.degrees(rel_angle):.1f}°, front min distance {min_r:.2f} m")
        return True

    def publish_drive(self, linear, angular):
        cmd = TwistStamped()
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)

    def publish_stop(self):
        self.publish_drive(0.0, 0.0)


# ----------------- Main -----------------
def main(args=None):
    rclpy.init(args=args)
    node = TangentBug()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
