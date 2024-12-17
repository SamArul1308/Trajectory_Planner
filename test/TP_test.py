import pytest
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Pose
from std_msgs.msg import Int8
from ackermann_msgs.msg import AckermannDrive
import time

# Import the TrajectoryPlanner node
from ks_test_planner.test import TrajectoryPlanner


@pytest.fixture(scope="module")
def rclpy_init():
    """Fixture to initialize and shutdown rclpy."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node_and_executor(rclpy_init):
    """Fixture to create a test node and executor for the planner."""
    planner = TrajectoryPlanner()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(planner)
    yield planner, executor
    planner.destroy_node()


@pytest.fixture
def ackermann_drive_subscriber():
    """Subscriber fixture to capture published AckermannDrive messages."""
    class AckermannDriveListener(Node):
        def __init__(self):
            super().__init__("ackermann_drive_listener")
            self.subscription = self.create_subscription(
                AckermannDrive, "/ackermann_drive", self.callback, 10
            )
            self.msg = None

        def callback(self, msg):
            self.msg = msg

    listener = AckermannDriveListener()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(listener)
    yield listener, executor
    listener.destroy_node()


def publish_message(publisher, msg, delay=0.1):
    """Helper function to publish a message and wait."""
    publisher.publish(msg)
    time.sleep(delay)


def test_tc_tp001_pose_update(node_and_executor):
    """Test case TC_TP001: Validate pose update functionality."""
    planner, executor = node_and_executor

    # Create a PoseStamped message
    pose_publisher = planner.create_publisher(PoseStamped, "/ego_pose5", 10)
    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 1.0
    pose_msg.pose.position.y = 2.0
    pose_msg.pose.orientation.w = 1.0  # Valid orientation

    # Publish the PoseStamped message
    publish_message(pose_publisher, pose_msg)

    # Spin to allow callbacks to trigger
    for _ in range(5):
        executor.spin_once(timeout_sec=0.1)

    assert planner.current_pose is not None
    assert planner.current_pose.position.x == 1.0
    assert planner.current_pose.position.y == 2.0


def test_tc_tp002_obstacle_detection(node_and_executor, ackermann_drive_subscriber):
    """Test case TC_TP002: Validate obstacle detection and stopping."""
    planner, executor = node_and_executor
    listener, listener_executor = ackermann_drive_subscriber

    # Create an obstacle_status publisher
    obstacle_publisher = planner.create_publisher(Int8, "/obstacle_status", 10)

    # Publish obstacle detected (data = 0)
    obstacle_msg = Int8()
    obstacle_msg.data = 0  # No obstacle detected (to test stopping)
    print("Publishing obstacle status: ", obstacle_msg.data)  # Debug log
    publish_message(obstacle_publisher, obstacle_msg)

    # Add logging to confirm that we're publishing
    print("Obstacle message published.")

    # Spin both nodes for a longer duration to ensure callback is processed
    for _ in range(50):  # Increased the number of spins for more time
        executor.spin_once(timeout_sec=0.1)
        listener_executor.spin_once(timeout_sec=0.1)

    # Check if listener received the message
    if listener.msg is None:
        print("Listener did not receive any message.")
    else:
        print(f"Listener received message with speed: {listener.msg.speed}, steering angle: {listener.msg.steering_angle}")

    # Verify stop command after obstacle detection
    assert listener.msg is not None, "Listener did not receive a message"
    assert listener.msg.speed == 0.0, f"Expected speed to be 0.0, but got {listener.msg.speed}"
    assert listener.msg.steering_angle == 0.0, f"Expected steering angle to be 0.0, but got {listener.msg.steering_angle}"


def test_tc_tp003_valid_path_and_commands(node_and_executor, ackermann_drive_subscriber):
    """Test case TC_TP003: Validate steering and speed commands for waypoints."""
    planner, executor = node_and_executor
    listener, listener_executor = ackermann_drive_subscriber

    # Publish a valid PoseStamped message
    pose_publisher = planner.create_publisher(PoseStamped, "/ego_pose5", 10)
    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 0.5
    pose_msg.pose.position.y = 0.5
    pose_msg.pose.orientation.w = 1.0

    publish_message(pose_publisher, pose_msg)

    # Spin nodes
    for _ in range(5):
        executor.spin_once(timeout_sec=0.1)
        listener_executor.spin_once(timeout_sec=0.1)

    # Verify the AckermannDrive message has valid values
    assert listener.msg is not None
    assert -43 <= listener.msg.steering_angle <= 43
    assert listener.msg.speed > 0.0


def test_tc_tp004_speed_reduction_on_turns(node_and_executor, ackermann_drive_subscriber):
    """Test case TC_TP004: Validate speed reduction during sharp turns."""
    planner, executor = node_and_executor
    listener, listener_executor = ackermann_drive_subscriber

    # Publish a PoseStamped message simulating a sharp turn
    pose_publisher = planner.create_publisher(PoseStamped, "/ego_pose5", 10)
    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 1.0
    pose_msg.pose.position.y = 2.0
    pose_msg.pose.orientation.z = 0.5  # Simulating sharp yaw
    pose_msg.pose.orientation.w = 0.5

    publish_message(pose_publisher, pose_msg)

    # Spin nodes
    for _ in range(5):
        executor.spin_once(timeout_sec=0.1)
        listener_executor.spin_once(timeout_sec=0.1)

    # Verify reduced speed for sharp turns
    assert listener.msg is not None
    assert listener.msg.speed < 0.25  # Expect speed reduction


if __name__ == "__main__":
    pytest.main()

