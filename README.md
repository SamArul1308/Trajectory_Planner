# ks_Trajectory_Planner

## Description
The Trajectory Planner is a important component for autonomous vehicle navigation. It computes a path for the vehicle to follow based on a predefined set of waypoints and dynamically adjusts steering and speed commands to ensure smooth motion. Additionally, it incorporates obstacle detection to halt vehicle movement when necessary, ensuring safety during navigation.

## Author

Nauman Maqsood | Rochan Kumar

# Component Interface

## Input

| Topic           | Message                      |   Description               	                                                        |
|-----------------|------------------------------|---------------------------------------------------------------------------------|
|/ego_pose5       | geometry_msgs/msg/PoseStamped| Provides the current position and orientation of the vehicle.|
|/obstacle_status | std_msgs/msg/Int8            | Indicates the presence of obstacles near the vehicle. (1: Obstacle, 0: No Obstacle) |


## Processing

+ Node Initialization:

The Trajectory Planner node initializes, setting up publishers and subscribers for key topics: 
1) Subscribes to /ego_pose5 to receive the current pose of the vehicle.
2) Subscribes to /obstacle_status to monitor obstacle detection status.
3) Publishes Ackermann drive commands to /ackermann_drive.

+ Path Generation:

A predefined list of waypoints is used to generate a path that the vehicle will follow. Each waypoint is represented as a PoseStamped message.

+ Callback Handling:

Pose Callback (pose_callback):
1) Invoked when a new pose is received on /ego_pose5.
2) Determines the vehicle's position relative to the path and computes the next target waypoint.
3) Initiates path-following if no obstacles are detected.

Obstacle Status Callback (obstacle_status_callback):
1) Triggered by updates on /obstacle_status.
2) Stops the vehicle if an obstacle is detected by publishing a zero-speed Ackermann command.
3) Resumes path-following when the obstacle is cleared.

+ Path Following:

The node computes the closest waypoint to the vehicle’s current position and sets it as the target waypoint.
It calculates: 
1) Steering Angle: Based on the relative angle between the vehicle’s heading and the target waypoint.
2) Speed: Adjusted dynamically based on the steering angle to ensure safe turns.
Publishes the computed Ackermann drive commands to move the vehicle towards the target waypoint.

+ Safety Measures:

If an obstacle is detected, the node immediately halts the vehicle by publishing a zero-speed command.
Ensures the vehicle stays stationary until the obstacle is cleared.

+ Node Lifecycle Management:

The main function initializes the ROS 2 environment, creates and spins the Trajectory Planner node to handle incoming messages, and ensures graceful shutdown upon termination.


## Output

| Topic           | Message                      |   Description               	                                                   |
|-----------------|------------------------------|---------------------------------------------------------------------------------|
|/ackermann_drive | ackermann_msgs/msg/AckermannDrive| Commands for steering angle and speed to control the vehicle’s motion.|


## Block Diagram

<div align="center">
    <img src="images/BloackDiagramTP.png" width=1200 height=300>
</div>

