# ks_Trajectory_Planner

## Description
The Trajectory Planner is a important component for autonomous vehicle navigation. It computes a path for the vehicle to follow based on a predefined set of waypoints and dynamically adjusts steering and speed commands to ensure smooth motion. Additionally, it incorporates obstacle detection to halt vehicle movement when necessary, ensuring safety during navigation.

##  Criteria 6: Host vehicle is able to drive on curved lanes
### User Story  M5.6.1 : Navigation on Curved Lanes
As the trajectory planning component of the host vehicle,
I want the vehicle to navigate curved lanes by following a predefined set of waypoints,so that the host vehicle can travel along curved paths.

### Acceptance Criteria:
1. [x] The trajectory planning component must generate a path from a predefined list of hardcoded waypoints.
2. [x] The system must accurately identify the current position of the vehicle using the /ego_pose5 topic and map it to the nearest waypoint.
3. [x] The trajectory planner must compute and publish Ackermann steering commands (/ackermann_drive) based on the next waypoint in the path.
+
## Module 6: 
### User Story  M6.6 : Lead Vehicle Coordination based on left, right and straight movement

### Acceptance Criteria:

1. [x] The system tracks the lead vehicle's position using the /other_vehicle_pose topic.The system updates the target waypoint based on the lead vehicle's position.
2. [x] If no updates from the lead vehicle are received for more than 1 second, the follower vehicle stops.
3. [x] The system logs updates on the lead vehicle's position for monitoring and debugging.


## Author

Nauman Maqsood | Rochan Kumar

# Component Interface

## Input

| Topic           | Message                      |   Description               	                                                        |
|-----------------|------------------------------|---------------------------------------------------------------------------------|
|/ego_pose5       | geometry_msgs/msg/PoseStamped| Provides the current position and orientation of the vehicle.|
|/obstacle_status | std_msgs/msg/Int8            | Indicates the presence of obstacles near the vehicle. (1: Obstacle, 0: No Obstacle) |
|/other_vehicle_pose | /geometry_msgs/PoseStamped.msg |Provides the postion of other vehicle in local coordinates. |


## Processing

+ Node Initialization:

The Trajectory Planner node initializes, setting up publishers and subscribers for key topics: 
1) Subscribes to /ego_pose5 to receive the current pose of the vehicle.
2) Subscribes to /obstacle_status to monitor obstacle detection status.
3) Subscribes to /other_vehicle_pose to receive the position of other vehicles in local coordinates.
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

# Installation

+ To begin setting up the ROS 2 environment, it is essential to ensure that the package lists on your system are up to date. This can be accomplished by executing the following commands.

```
      sudo apt update
      cd ros2_ws
```
+ The next step involves cloning the necessary repositories into your workspace. This includes the ks_Trajectory_Planner repository, v2x repository, the ks_msgs repository, and the ks_v2x_receiver repository. Execute the following commands to accomplish this:

```
       git clone https://git.hs-coburg.de/KickStart/Ks_Trajectory_Planner.git
       git clone https://git.hs-coburg.de/Autonomous_Driving/v2x.git
       git clone https://git.hs-coburg.de/KickStart/ks_msgs.git
       git clone https://git.hs-coburg.de/KickStart/ks_v2x_receiver.git
       git clone https://git.hs-coburg.de/KickStart/ks_loc.git
```
+ Once the packages have been cloned into the workspace, the next step is to build and source the workspace. This can be done by executing the following commands:

```
      colcon build
      source install/setup.bash
```

+ In the terminal we will run the following command to run the file, which publish the ego_pose5, and obstacle_status.
```
      ros2 run ks_test_planner trajectory_planner
      ros2 run ks_loc ks_loc
```

# Rqt Node Graph

+ For the Visualization of node graph, we use the rqt command and adjust the desired parameter. Below can be seen the desired node graph with topics and node.

```
    rqt
```
<div align="center">
    <img src="images/nodegraph.png" width=800 height=400>
</div>

# Test Case Results

<div align="center">
    <img src="images/TestCaseResults.png" width=800 height=200>
</div>