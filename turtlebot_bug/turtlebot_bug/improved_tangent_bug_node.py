import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, PointStamped
from sensor_msgs.msg import LaserScan, Imu
import math
import numpy as np

# ---------------- PARAMETERS ----------------
GOAL_X = 7.0
GOAL_Y = -4.5
GOAL_TOLERANCE = 0.25
CLEAR_DIST = 0.2
LINEAR_SPEED = 0.15
ANGULAR_SPEED = 0.4
TIMER_PERIOD = 0.1
OBS_THRESHOLD = 0.3
SENSOR_RANGE = 3.0  # Assumed sensor range
THETA_CONE = 15.0  # degrees for obstacle blocking check
# --------------------------------------------

def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))
'''
This is an improved version of the Tangent Bug algorithm that uses a potential field approach for motion to goal and a more robust wall-following strategy.]
based on the article: https://www.researchgate.net/publication/261052645_An_improved_Tangent_Bug_method_integrated_with_artificial_potential_field_for_multi-robot_path_planning
It also includes enhancements in obstacle detection and switching conditions.
'''
class ImprovedTangentBug(Node):
    def __init__(self):
        super().__init__('improved_tangent_bug_node')

        # Publisher
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(PointStamped, '/TurtleBot3Burger/gps', self.gps_callback, 10)

        # Internal state
        self.robot_pose = None  # (x,y,yaw)
        self.scan = None
        self.state = "MOTION_TO_GOAL"

        # Tangent Bug variables
        self.d_followed = float('inf')  # Shortest distance between sensed boundary and goal
        self.d_reach = float('inf')     # Shortest distance between blocking obstacle and goal
        self.min_distance_point = None  # Point with minimum distance to goal on obstacle
        self.follow_direction = 1       # 1 for right, -1 for left
        self.obstacle_encircled = False

        # Timer
        self.create_timer(TIMER_PERIOD, self.control_loop)
        self.get_logger().info("Improved Tangent Bug navigation started")

    # ---------- Callbacks ----------
    def imu_callback(self, msg: Imu):
        q = msg.orientation
        # compute yaw (Only yaw needed because we are in 2D plane so the rotations are only around z axis) 
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z
        yaw = math.atan2(siny, cosy)
        if self.robot_pose:
            x, y, _ = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            # keep 0,0 until gps arrives
            self.robot_pose = (0.0, 0.0, yaw)

    def gps_callback(self, msg: PointStamped):
        x, y = msg.point.x, msg.point.y
        if self.robot_pose:
            _, _, yaw = self.robot_pose
            self.robot_pose = (x, y, yaw)
        else:
            # keep yaw 0 until imu arrives
            self.robot_pose = (x, y, 0.0)

    def scan_callback(self, msg: LaserScan):
        # store scan and protect from empty scans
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

    def is_obstacle_blocking(self):
        """Check if there's an obstacle blocking the direct path to goal"""
        if not self.scan or not self.robot_pose:
            return False
        
        goal_angle = self.angle_to_goal()
        ranges = self.scan.ranges
        angle_min = self.scan.angle_min
        angle_increment = self.scan.angle_increment
        num_readings = len(ranges)
        
        # map goal_angle to closest index 
        goal_idx = int(round((goal_angle - angle_min) / angle_increment))
        goal_idx = max(0, min(num_readings - 1, goal_idx))
        # cone width in indices (approx +/- THETA_CONE degrees)
        cone_width = max(1, int(round((THETA_CONE * math.pi/180) / abs(angle_increment))))
        
        start_idx = max(0, goal_idx - cone_width)
        end_idx = min(num_readings - 1, goal_idx + cone_width)
        
        for i in range(start_idx, end_idx + 1):
            r = ranges[i]
            if r is None:
                continue
            if math.isfinite(r) and r > 0 and r < OBS_THRESHOLD * 2:
                return True
        return False

    def find_obstacle_edges(self):
        """Find left and right edges of the blocking obstacle"""
        if not self.scan or not self.robot_pose:
            return None, None
        
        goal_angle = self.angle_to_goal()
        ranges = self.scan.ranges
        angle_min = self.scan.angle_min
        angle_increment = self.scan.angle_increment
        num_readings = len(ranges)
        
        goal_idx = int(round((goal_angle - angle_min) / angle_increment))
        goal_idx = max(0, min(num_readings - 1, goal_idx))

        # Walk outward from goal_idx to find first large jump (edge)
        left_edge = None
        # left = increasing index (counter-clockwise depending on scan definition), but safer to check both directions
        # scan may be from angle_min to angle_max; assume increasing angles correspond to CCW
        # find left edge (smaller index -> clockwise; bigger index -> counter-clockwise) 
        # Find left edge (towards higher indices)
        for i in range(goal_idx, num_readings - 1):
            r_curr = ranges[i]
            r_next = ranges[i + 1]
            if (math.isfinite(r_curr) and math.isfinite(r_next)):
                # detect boundary by sudden increase in range (gap) or range > threshold
                if (abs(r_next - r_curr) > 0.5) or (r_next > OBS_THRESHOLD * 1.5 and r_curr < OBS_THRESHOLD * 1.5):
                    left_edge = angle_min + (i + 1) * angle_increment
                    break
            elif math.isfinite(r_next) and (not math.isfinite(r_curr)):
                left_edge = angle_min + (i + 1) * angle_increment
                break

        # Find right edge (towards lower indices)
        right_edge = None
        for i in range(goal_idx, 0, -1):
            r_curr = ranges[i]
            r_prev = ranges[i - 1]
            if (math.isfinite(r_curr) and math.isfinite(r_prev)):
                if (abs(r_prev - r_curr) > 0.5) or (r_prev > OBS_THRESHOLD * 1.5 and r_curr < OBS_THRESHOLD * 1.5):
                    right_edge = angle_min + (i - 1) * angle_increment
                    break
            elif math.isfinite(r_prev) and (not math.isfinite(r_curr)):
                right_edge = angle_min + (i - 1) * angle_increment
                break
        
        # return raw angles in robot frame; could be None
        return left_edge, right_edge

    def calculate_potential_field_force(self):
        """Calculate artificial potential field force"""
        if not self.robot_pose:
            return 0.0, 0.0
        
        # Attractive vector toward goal (in robot frame)
        ang_to_goal = self.angle_to_goal()
        dist_to_goal = self.distance_to_goal()
        # Attractive linear component (saturate)
        lin = LINEAR_SPEED * (1.0 if dist_to_goal > GOAL_TOLERANCE*2 else 0.5)

        # Compute repulsive angular correction from close obstacles
        repulsive_torque = 0.0
        if self.scan:
            ranges = self.scan.ranges
            angle_min = self.scan.angle_min
            angle_inc = self.scan.angle_increment
            for i, r in enumerate(ranges):
                if not math.isfinite(r) or r <= 0.0:
                    continue
                if r > SENSOR_RANGE:
                    continue
                # consider only close obstacles
                if r < OBS_THRESHOLD * 2.0:
                    obs_angle = angle_min + i * angle_inc  # in robot frame
                    # weight by closeness and angular offset: obstacles to left push clockwise etc.
                    weight = (OBS_THRESHOLD * 2.0 - r) / (OBS_THRESHOLD * 2.0)
                    # torque contribution: positive if obstacle is to left (positive angle), negative to right
                    repulsive_torque += weight * math.sin(obs_angle) / max(0.05, r)
            # normalize torque
            repulsive_torque = max(-1.0, min(1.0, repulsive_torque))

        # Combine: desired angular = toward goal + scaled repulsive torque
        desired_ang = ang_to_goal + 0.6 * repulsive_torque
        # clamp small angles to zero 
        if abs(desired_ang) < 0.02:
            desired_ang = 0.0

        return lin, desired_ang

    def update_tangent_bug_variables(self):
        """Update d_followed and d_reach variables"""
        if not self.robot_pose or not self.scan:
            return
        
        # Update d_reach (robot direct distance to goal)
        self.d_reach = self.distance_to_goal()
        
        # Update d_followed (shortest distance on obstacle boundary to goal)
        if self.scan:
            ranges = self.scan.ranges
            angle_min = self.scan.angle_min
            angle_increment = self.scan.angle_increment
            rx, ry, ryaw = self.robot_pose
            
            min_obstacle_dist = float('inf')
            for i, r in enumerate(ranges):
                if not math.isfinite(r) or r <= 0.0 or r > SENSOR_RANGE:
                    continue
                if r > OBS_THRESHOLD * 3:
                    continue
                obstacle_angle = angle_min + i * angle_increment + ryaw
                obs_x = rx + r * math.cos(obstacle_angle)
                obs_y = ry + r * math.sin(obstacle_angle)
                dist_to_goal = math.hypot(GOAL_X - obs_x, GOAL_Y - obs_y)
                if dist_to_goal < min_obstacle_dist:
                    min_obstacle_dist = dist_to_goal
                    self.min_distance_point = (obs_x, obs_y)
            
            if min_obstacle_dist < float('inf'):
                self.d_followed = min_obstacle_dist

    def publish_drive(self, linear, angular):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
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

        # Update Tangent Bug variables
        self.update_tangent_bug_variables()

        if self.state == "MOTION_TO_GOAL":
            if not self.is_obstacle_blocking():
                # Use potential field for motion to goal
                linear, force_angle = self.calculate_potential_field_force()
                # convert desired angle to angular velocity via proportional controller
                angular = ANGULAR_SPEED * normalize_angle(force_angle)
                # scale linear down when angular large
                linear_cmd = linear * max(0.2, (1.0 - min(1.0, abs(force_angle) / 1.57)))
                self.publish_drive(linear_cmd, angular)
            else:
                # Switch to boundary following
                self.state = "BOUNDARY_FOLLOWING"
                self.d_followed = float('inf')
                # Choose follow direction based on which edge is closer to goal
                left_edge, right_edge = self.find_obstacle_edges()
                # If edges valid, compare angular difference to goal: choose side with smaller deviation
                if left_edge is not None and right_edge is not None:
                    # compute absolute angular distance from each edge to goal angle
                    ang_goal = self.angle_to_goal()
                    left_diff = abs(normalize_angle(left_edge - ang_goal))
                    right_diff = abs(normalize_angle(right_edge - ang_goal))
                    # prefer turning direction that leads closer to goal
                    self.follow_direction = 1 if right_diff < left_diff else -1
                else:
                    # if edges not found, default to right
                    self.follow_direction = 1
                self.get_logger().info("Switching to BOUNDARY_FOLLOWING")

        elif self.state == "BOUNDARY_FOLLOWING":
            # Check switching conditions from the paper
            if self.d_reach < self.d_followed:
                # Found a point closer than any on the obstacle
                self.state = "MOTION_TO_GOAL"
                self.get_logger().info(f"Switching to MOTION_TO_GOAL: d_reach={self.d_reach:.2f} < d_followed={self.d_followed:.2f}")
                return
            
            # Follow the boundary using wall following
            ranges = self.scan.ranges
            num_readings = len(ranges)
            mid = num_readings // 2

            # define front and side sectors safely by indices
            half_front = max(1, int(round((20.0 * math.pi/180) / abs(self.scan.angle_increment))))
            quarter = num_readings // 4
            three_quarter = 3 * num_readings // 4

            front_start = max(0, mid - half_front)
            front_end = min(num_readings - 1, mid + half_front)

            if self.follow_direction == 1:  # Follow right wall -> side is near index 3/4
                side_center = three_quarter
            else:
                side_center = quarter

            side_half = max(1, int(round((20.0 * math.pi/180) / abs(self.scan.angle_increment))))
            side_start = max(0, side_center - side_half)
            side_end = min(num_readings - 1, side_center + side_half)

            def safe_min_sector(start, end):
                vals = [r for r in ranges[start:end+1] if math.isfinite(r) and r > 0.0]
                return min(vals) if vals else float('inf')

            front_dist = safe_min_sector(front_start, front_end)
            side_dist = safe_min_sector(side_start, side_end)
            
            # Wall following control
            linear_speed = LINEAR_SPEED * 0.8
            angular_speed = 0.0
            
            # If obstacle ahead, turn away
            if front_dist < OBS_THRESHOLD * 1.5:
                angular_speed = self.follow_direction * ANGULAR_SPEED
                linear_speed *= 0.45
            else:
                # keep a target distance to wall
                if side_dist == float('inf'):
                    # lost wall - try to turn toward expected wall side gently
                    angular_speed = -self.follow_direction * (ANGULAR_SPEED * 0.5)
                else:
                    error = side_dist - WALL_FOLLOW_DIST if 'WALL_FOLLOW_DIST' in globals() else side_dist - (OBS_THRESHOLD * 1.0)
                    # PI-like controller proportional term
                    angular_speed = -self.follow_direction * (0.8 * error)
                    # clamp angular
                    angular_speed = max(-ANGULAR_SPEED, min(ANGULAR_SPEED, angular_speed))
                    # if too close, back off a little
                    if side_dist < (OBS_THRESHOLD * 0.6):
                        linear_speed *= 0.5

            #if angular is NaN or inf -> stop
            if not math.isfinite(angular_speed):
                angular_speed = 0.0
            if not math.isfinite(linear_speed):
                linear_speed = 0.0

            self.publish_drive(linear_speed, angular_speed)

# ----------------- Main -----------------
def main(args=None):
    rclpy.init(args=args)
    node = ImprovedTangentBug()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
