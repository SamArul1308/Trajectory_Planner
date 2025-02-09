import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from std_msgs.msg import Int8, String
from ackermann_msgs.msg import AckermannDrive
import math
import time

class TrajectoryPlanner(Node):
    def __init__(self):
        super().__init__('trajectory_planner')
        
        self.current_state = None
        self.path_type = 3  # Default to manual drive

        # Publishers
        self.drive_pub = self.create_publisher(AckermannDrive, '/ackermann_drive', 10)

        # Subscribers
        self.create_subscription(PoseStamped, '/ego_pose5', self.pose_callback, 10)
        self.create_subscription(Int8, '/obstacle_status', self.obstacle_status_callback, 10)
        self.create_subscription(PoseStamped, '/other_vehicle_pose', self.other_vehicle_pose_callback, 10)
        self.create_subscription(String, '/current_state', self.state_callback, 10)  # Subscribe to state machine
        self.create_subscription(Int8, '/path_type', self.path_type_callback, 10)  # Subscribe to path type

        # Internal state
        self.current_pose = None
        self.other_vehicle_pose = None
        self.path = self.generate_path()  # Generate the path with nodes
        self.current_target_index = 0  # Index of the current target point
        self.obstacle_detected = False
        self.last_other_vehicle_update = time.time()  # Timestamp of last /other_vehicle_pose update

    def path_type_callback(self, msg):
        self.path_type = msg.data
        self.get_logger().info(f"Received path type: {self.path_type}")
        self.path = self.generate_path()  # Regenerate the path based on the new path type

    def state_callback(self, msg):
        self.current_state = msg.data
        self.get_logger().info(f"Received current_state: {self.current_state}")

    def pose_callback(self, msg):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return

        self.current_pose = msg.pose
        if self.path and not self.obstacle_detected:
            self.follow_path()

    def obstacle_status_callback(self, msg):
        """Callback to handle obstacle status."""
        if msg.data == 1:  # Obstacle detected
            self.get_logger().warn("Obstacle detected! Stopping the vehicle.")
            self.obstacle_detected = True
            self.publish_stop()
        else:
            self.get_logger().info("No obstacle detected. Resuming trajectory planning.")
            self.obstacle_detected = False

    def other_vehicle_pose_callback(self, msg):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return

        self.other_vehicle_pose = msg.pose
        self.last_other_vehicle_update = time.time()  # Update timestamp

        # Find the closest hardcoded point to the other vehicle's pose
        closest_index = self.get_closest_point_index(self.other_vehicle_pose.position)

        # Move to the closest hardcoded point in the path
        self.current_target_index = closest_index
        self.get_logger().info(f"Updated target index to {self.current_target_index} based on other vehicle's pose.")

    def generate_path(self):
        path = Path()
        path.header.frame_id = "map"

        # Define positions for each path type
        if self.path_type == 0:  # Left
            positions = [
                (0.5274, 3.2471), (0.524, 3.8137), (0.5187, 4.4618), (0.4844, 5.3248), (0.5305, 6.1266),
                (0.8123, 6.784), (1.34, 7.2318), (1.9602, 7.2938), (2.9488, 6.7115), (3.1777, 5.8348),
                (3.2446, 4.5748), (3.2637, 3.6256), (3.5826, 2.8678), (4.4764, 2.5189), (5.2749, 2.578),
                (6.3069, 2.5776), (7.0824, 2.1495), (7.2466, 1.4136), (6.9622, 0.8076), (6.3116, 0.535),
                (5.3178, 0.5808), (4.4358, 0.5516), (3.2734, 0.4999), (1.9559, 0.4708), (1.0804, 0.7332),
                (0.8101, 1.3195), (0.6831, 2.2638)
            ]
        elif self.path_type == 1:  # Straight
            positions = [
                (0.5274, 3.2471), (0.524, 3.8137), (0.5187, 4.4618), (0.4844, 5.3248), (0.5305, 6.1266),
                (0.8123, 6.784), (1.34, 7.2318), (1.9602, 7.2938), (2.9488, 6.7115), (3.1777, 5.8348), 
                (3.3057, 3.9616), (3.298, 2.5177), (3.3497, 1.6556), (3.0256, 0.9404), (2.1241, 0.5974), 
                (1.3361, 0.6296), (1.0804, 0.6932), (0.8101, 1.3195), (0.6831, 2.2638)
                # Add straight path coordinates here
            ]
        elif self.path_type == 2:  # Right
            positions = [
                (3.2653, 5.6369), (3.3393, 4.6664), (3.3623, 3.5682), (3.2249, 3.018), (2.8251, 2.6644),
                (2.2902, 2.5823), (1.5251, 2.5827), (1.089, 2.679), (0.4458, 3.6423), (0.4488, 4.5282),
                (0.5139, 5.5765), (0.7567, 6.3882), (1.3943, 6.9942), (2.2368, 7.1878),
                (2.9669, 6.7549), (3.2179, 5.9687)
            ]

        else:  # Manual drive or invalid path type
            positions = []

        for x, y in positions:
            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        return path.poses

    def follow_path(self):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return

        if not self.path or not self.current_pose:
            return

        # Check if /other_vehicle_pose has stopped updating
        if time.time() - self.last_other_vehicle_update > 30.0:  # 1-second timeout
            self.get_logger().info("Other vehicle pose has stopped updating. Stopping the car.")
            self.publish_stop()
            return

        # Get the current target point
        target_pose = self.path[self.current_target_index].pose

        # Check if we are close to the target
        if self.euclidean_distance(self.current_pose.position, target_pose.position) < 0.5:
            self.get_logger().info(f"Reached target index: {self.current_target_index}")

        # Compute steering angle and speed
        steering_angle = self.compute_steering_angle(target_pose.position)
        speed = self.compute_speed(steering_angle)

        self.get_logger().info(f"Moving to target index: {self.current_target_index}, Steering angle: {steering_angle}, Speed: {speed}")

        # Publish the drive command
        self.publish_drive(steering_angle, speed)

    def get_closest_point_index(self, position):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return
        """Find the closest point on the path to the given position."""
        min_distance = float('inf')
        closest_index = 0

        for i, waypoint in enumerate(self.path):
            waypoint_position = waypoint.pose.position
            distance = self.euclidean_distance(position, waypoint_position)
            if distance < min_distance:
                min_distance = distance
                closest_index = i

        return closest_index

    def compute_steering_angle(self, target_point):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return
        """Compute the steering angle to the target point."""
        car_position = self.current_pose.position
        yaw = self.get_yaw_from_orientation(self.current_pose.orientation)

        # Compute heading angle
        target_angle = math.atan2(target_point.y - car_position.y, target_point.x - car_position.x)
        steering_angle = math.degrees(target_angle - yaw)

        # Normalize to [-180, 180]
        steering_angle = (steering_angle + 180) % 360 - 180
        return max(-45, min(45, steering_angle))  # Clamp to steering limits

    def compute_speed(self, steering_angle):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return
        """Compute speed based on the steering angle."""
        max_speed = 0.25  # m/s
        min_speed = 0.20  # m/s

        # Reduce speed when turning sharply
        speed = max_speed - (abs(steering_angle) / 40) * (max_speed - min_speed)
        return speed

    def publish_drive(self, steering_angle, speed):
        if self.current_state not in ["Platoon_Moving_Autonomous"]:
            self.get_logger().info("Ignoring updates due to invalid state.")
            return
        """Publish Ackermann drive commands."""
        drive_msg = AckermannDrive()
        drive_msg.steering_angle = float(steering_angle)
        drive_msg.speed = speed
        self.drive_pub.publish(drive_msg)

    def publish_stop(self):
        """Publish a stop command."""
        drive_msg = AckermannDrive()
        drive_msg.steering_angle = 0.0
        drive_msg.speed = 0.0
        self.drive_pub.publish(drive_msg)
        self.get_logger().info("Published STOP command to /ackermann_drive.")

    @staticmethod
    def euclidean_distance(p1, p2):
        """Compute Euclidean distance between two points."""
        return math.sqrt((p1.x - p2.x)**2 + (p1.y - p2.y)**2)

    @staticmethod
    def get_yaw_from_orientation(orientation):
        """Convert a quaternion to a yaw angle (in radians)."""
        siny_cosp = 2 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cosy_cosp = 1 - 2 * (orientation.y**2 + orientation.z**2)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
