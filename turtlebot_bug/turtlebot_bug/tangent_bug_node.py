import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, PointStamped
from sensor_msgs.msg import LaserScan, Imu
import math
import numpy as np
import sys
import subprocess
import os
# ---------------- PARAMETERS ----------------
GOAL_X = 7.0
GOAL_Y = -4.5
GOAL_TOLERANCE = 0.25
LINEAR_SPEED = 0.15
ANGULAR_SPEED = 0.4
TIMER_PERIOD = 0.1
OBS_THRESHOLD = 0.3
SENSOR_RANGE = 2.0
MIN_OBS_DIST = 0.15
# --------------------------------------------

def normalize_angle(angle):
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
        self.scan = None
        self.state = "MOTION_TO_GOAL"

        # Tangent Bug variables 
        self.d_followed = float('inf')
        self.d_reach = float('inf')
        self.min_distance_point = None
        self.follow_direction = 1
        self.boundary_start_pose = None
        self.obstacle_encircled = False
        self.last_obstacle_contact = None

        self.create_timer(TIMER_PERIOD, self.control_loop)
        self.get_logger().info("Tangent Bug navigation started")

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

    def is_obstacle_blocking_path(self):
        if not self.scan or not self.robot_pose:
            return False
        
        goal_angle = self.angle_to_goal()
        num_readings = len(self.scan.ranges)
        angle_min = self.scan.angle_min
        angle_increment = self.scan.angle_increment
        
        goal_idx = int((goal_angle - angle_min) / angle_increment)
        cone_width = 15  
        
        start_idx = max(0, goal_idx - cone_width)
        end_idx = min(num_readings, goal_idx + cone_width)
        
        for i in range(start_idx, end_idx):
            if (not math.isinf(self.scan.ranges[i]) and 
                self.scan.ranges[i] > 0 and 
                self.scan.ranges[i] < OBS_THRESHOLD * 1.5):
                return True
        return False

    def update_tangent_bug_variables(self):
        if not self.robot_pose or not self.scan:
            return
        
        self.d_reach = self.distance_to_goal()
        
        if self.scan and self.state == "BOUNDARY_FOLLOWING":
            num_readings = len(self.scan.ranges)
            angle_min = self.scan.angle_min
            angle_increment = self.scan.angle_increment
            
            min_obstacle_dist = float('inf')
            for i in range(num_readings):
                if (not math.isinf(self.scan.ranges[i]) and 
                    self.scan.ranges[i] > 0 and 
                    self.scan.ranges[i] < OBS_THRESHOLD * 2):
                    
                    obstacle_angle = angle_min + i * angle_increment + self.robot_pose[2]
                    obs_x = self.robot_pose[0] + self.scan.ranges[i] * math.cos(obstacle_angle)
                    obs_y = self.robot_pose[1] + self.scan.ranges[i] * math.sin(obstacle_angle)
                    
                    dist_to_goal = math.hypot(GOAL_X - obs_x, GOAL_Y - obs_y)
                    if dist_to_goal < min_obstacle_dist:
                        min_obstacle_dist = dist_to_goal
            
            if min_obstacle_dist < float('inf'):
                self.d_followed = min(self.d_followed, min_obstacle_dist)

    def choose_follow_direction(self):
        if not self.scan or not self.robot_pose:
            return 1
        
        num_readings = len(self.scan.ranges)
        
        right_side = self.scan.ranges[3*num_readings//4:]
        left_side = self.scan.ranges[:num_readings//4]
        
        right_clearance = min([r for r in right_side if not math.isinf(r) and r > 0], default=float('inf'))
        left_clearance = min([r for r in left_side if not math.isinf(r) and r > 0], default=float('inf'))
        
        if right_clearance > left_clearance:
            return 1  
        else:
            return -1  

    def wall_follow_control(self):
        if not self.scan:
            return 0.0, 0.0
        
        num_readings = len(self.scan.ranges)
        ranges = self.scan.ranges
        
        front_sector = ranges[num_readings//2 - 15:num_readings//2 + 15]
        if self.follow_direction == 1:  
            side_sector = ranges[3*num_readings//4 - 10:3*num_readings//4 + 10]
        else:  
            side_sector = ranges[num_readings//4 - 10:num_readings//4 + 10]
        
        front_dist = min([r for r in front_sector if not math.isinf(r) and r > 0], default=float('inf'))
        side_dist = min([r for r in side_sector if not math.isinf(r) and r > 0], default=float('inf'))
        
        linear = LINEAR_SPEED * 0.6
        angular = 0.0
        
        if front_dist < OBS_THRESHOLD * 1.2:
            angular = self.follow_direction * ANGULAR_SPEED * 1.5
            linear *= 0.3
        elif front_dist < OBS_THRESHOLD * 1.8:
            angular = self.follow_direction * ANGULAR_SPEED
            linear *= 0.6
        elif side_dist > OBS_THRESHOLD * 2.0:
            angular = -self.follow_direction * ANGULAR_SPEED * 0.8
        elif side_dist < OBS_THRESHOLD * 0.8:
            angular = self.follow_direction * ANGULAR_SPEED * 0.8
        
        return linear, angular

    def publish_drive(self, linear, angular):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)

    def publish_stop(self):
        self.publish_drive(0.0, 0.0)

    def control_loop(self):
        if not self.robot_pose or not self.scan:
            return

        dist_goal = self.distance_to_goal()
        if dist_goal < GOAL_TOLERANCE:
            self.get_logger().info("Goal reached!")
            self.publish_stop()
            return

        self.update_tangent_bug_variables()

        if self.state == "MOTION_TO_GOAL":
            if self.is_obstacle_blocking_path():
                self.state = "BOUNDARY_FOLLOWING"
                self.d_followed = float('inf')
                self.boundary_start_pose = self.robot_pose
                self.follow_direction = self.choose_follow_direction()
                dir_str = "right" if self.follow_direction == 1 else "left"
                self.get_logger().info(f"Switching to BOUNDARY_FOLLOWING | follow_direction={dir_str}")
                self.publish_drive(-LINEAR_SPEED * 0.32, 0.0)
                return
            else:
                ang_err = self.angle_to_goal()
                linear = LINEAR_SPEED * max(0.3, 1.0 - abs(ang_err))
                angular = ANGULAR_SPEED * ang_err
                self.publish_drive(linear, angular)

        elif self.state == "BOUNDARY_FOLLOWING":
            if self.d_reach < self.d_followed - 0.1:  
                self.state = "MOTION_TO_GOAL"
                self.get_logger().info(f"Switching to MOTION_TO_GOAL | d_reach={self.d_reach:.2f} < d_followed={self.d_followed:.2f}")
                return
            
            if self.boundary_start_pose:
                dist_from_start = math.hypot(
                    self.robot_pose[0] - self.boundary_start_pose[0],
                    self.robot_pose[1] - self.boundary_start_pose[1]
                )
                if dist_from_start < 0.3 and self.distance_to_goal() > self.d_followed:
                    self.obstacle_encircled = True
                    self.get_logger().warning("Obstacle encircled - goal may be unreachable")
            
            linear, angular = self.wall_follow_control()
            self.publish_drive(linear, angular)

# ----------------- Main -----------------

def main(args=None):
    rclpy.init(args=args)
    node = TangentBug()

    # --- Check rosbag flag ---
    if "--rosbag" in sys.argv:
        idx = sys.argv.index("--rosbag")
        if idx+1 < len(sys.argv):
            rosbag_arg = sys.argv[idx+1].lower()
            if rosbag_arg in ["yes", "true", "1"]:
                rosbag_dir = os.path.join(os.path.dirname(__file__), "..", "rosbag")
                rosbag_dir = os.path.abspath(rosbag_dir)

                node.get_logger().info(f"Rosbag recording started → {rosbag_dir}")
                subprocess.Popen([
                    "ros2", "bag", "record",
                    "-o", os.path.join(rosbag_dir, "tangent_bug_bag"),
                    "-a"
                ])

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
