# ks_trajectory_planner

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

## Module 6: 

### User Story M6.3: The Follower Vehicle follows predefined route
As a developer, I want the follower vehicle to follow the lead vehicle along predefined routes, so that it stays on the designated road and avoids obstacles.
#### Rochan Kumar Saravanakannan
### Acceptance Criteria:
1. [x] Path Following: The vehicle follows a predefined path using waypoints instead of heading directly to the lead vehicle.
2. [x] Waypoint Tracking: The system assigns the closest waypoint to the follower and updates it dynamically.
3. [x] Lead Vehicle Handling: The vehicle stops within 0.5m of the lead vehicle’s waypoint.
4. [x] Obstacle Detection: The vehicle stops if an obstacle is detected within 0.65m based on sensor data.

### User Story  M6.6 : Lead Vehicle Coordination based on left, right and straight movement
As the follower vehicle, I want to coordinate with the lead vehicle position by following its left, right, and straight movements, so that I can maintain a safe distance and stay aligned with the lead vehicle's trajectory.
#### Nauman Maqsood
### Acceptance Criteria:

1. [x] The system tracks the lead vehicle's position using the /other_vehicle_pose topic.The system updates the target waypoint based on the lead vehicle's position.
2. [x] If no updates from the lead vehicle are received for more than 1 second, the follower vehicle stops.
3. [x] The system logs updates on the lead vehicle's position for monitoring and debugging.


## Author

Nauman Maqsood | Rochan Kumar Saravanakannan

# Component Interface

## Input

| Topic           | Message                      |   Description               	                                                        |
|-----------------|------------------------------|---------------------------------------------------------------------------------|
|/ego_pose5       | geometry_msgs/msg/PoseStamped| Provides the current position and orientation of the vehicle.|
|/obstacle_status | std_msgs/msg/Int8            | Indicates the presence of obstacles near the vehicle. (1: Obstacle, 0: No Obstacle) |
|/other_vehicle_pose | /geometry_msgs/PoseStamped.msg |Provides the postion of other vehicle in local coordinates. |
|/current_state  | std_msgs/msg/String | Receives the current state of the vehicle (e.g., "Platoon_Moving_Autonomous") |
|/selected_path  | std_msgs/msg/Int8 | Receives the selected path type (0 = Left, 1 = Straight, 2 = Right, 3 = Manual Drive) |


## Processing

### Node Initialization:

The Trajectory Planner node initializes, setting up publishers and subscribers for key topics: 

#### Subscribers:

1. [x] /ego_pose5 to receive the current pose of the  follower vehicle.
2. [x] /obstacle_status to monitors obstacle detection status.
3. [x] /other_vehicle_pose to receive the position of other vehicles in local coordinates.
4. [x] /current_state to tracks the current operational state of the vehicle (e.g., autonomous mode, manual driven).
5. [x] /selected_path to determines which predefined path (left, straight, right, or manual) the vehicle should follow.

#### Publisher

1. [x] /ackermann_drive Sends computed steering and speed commands to control the vehicle

#### Path Generation:

The node dynamically generates a trajectory based on predefined waypoints, selecting one of the following modes based on the /path_type input:

1. [x] Left Path (0)
2. [x] Straight (1)
3. [x] Right Path (2)
4. [x] Manual Drive (3)

Each waypoint is stored as a PoseStamped message, and the path is re-generated when the path_type changes.

#### Callback Handling:

Pose Callback (pose_callback):
1. [x] Triggered when a new pose update is received from /ego_pose5.
2. [X] Determines the vehicle's position relative to the path and computes the next target waypoint.
3. [X] Ignores updates if the vehicle is not in an appropriate state.

Obstacle Status Callback (obstacle_status_callback):
1. [X] If an obstacle is detected (msg.data == 1), it immediately stops the vehicle by publishing a zero-speed command.
2. [X] If no obstacle is detected, it resumes normal trajectory planning.

Other Vehicle Pose Callback (other_vehicle_pose_callback):
1. [X] Updates the vehicle's target waypoint based on the closest predefined point to the detected other vehicle's position.
2. [X] Updates a timestamp to track how recently /other_vehicle_pose was updated.

State Callback (state_callback):
1. [X] Updates the internal state (current_state) of the vehicle.
2. [X] Ensures trajectory updates only happen when in Platoon_Moving_Autonomous mode.

Path Type Callback (path_type_callback):
1. [X] Updates the path type (path_type) and regenerates the trajectory accordingly.

#### Path Following:

1. [X] The vehicle determines the closest waypoint on the path and follows it.
2. [X] If /other_vehicle_pose has not been updated in more than 30 seconds, the vehicle stops as a safety measure.

Steering Angle Computation:
1. [X] Calculates the heading difference between the vehicles orientation and the target waypoint.
2. [X] Clamps the steering angle to ±45°.

Speed Control:
1. [X] Adjusts speed dynamically based on the steering angle.
2. [X] Limits speed between 0.20 m/s and 0.30 m/s for safe navigation.


Safety Measures:
1. [X] The vehicle immediately stops upon obstacle detection.
2. [X] Ignores trajectory updates if the vehicle is not in Platoon_Moving_Autonomous mode.
3. [X] Monitors /other_vehicle_pose updates and halts movement if updates stop.


#### Node Lifecycle Management:

The main function initializes the ROS 2 environment, creates and spins the Trajectory Planner node to handle incoming messages, and ensures graceful shutdown upon termination.

## Output

| Topic           | Message                      |   Description               	                                                   |
|-----------------|------------------------------|---------------------------------------------------------------------------------|
|/ackermann_drive | ackermann_msgs/msg/AckermannDrive| Commands for steering angle and speed to control the vehicle’s motion.|


## Block Diagram (Old)

<div align="center">
    <img src="images/BloackDiagramTP.png" width=1200 height=300>
</div>

## Block Diagram (New)

<div align="center">
    <img src="images/BlockDiagramTP(New).png" width=1200 height=500>
</div>


# Installation

+ To begin setting up the ROS 2 environment, it is essential to ensure that the package lists on your system are up to date. This can be accomplished by executing the following commands.

```
      sudo apt update
      cd ros2_ws
```
+ The next step involves cloning the necessary repositories into your workspace. This includes the ks_Trajectory_Planner, v2x, ks_msgs, ks_v2x_receiver,lv_cam, ks_loc and lv_loc repositories.  Execute the following commands to accomplish this:

```
       git clone https://git.hs-coburg.de/KickStart/Ks_Trajectory_Planner.git
       git clone https://git.hs-coburg.de/Autonomous_Driving/v2x.git
       git clone https://git.hs-coburg.de/KickStart/ks_msgs.git
       git clone https://git.hs-coburg.de/KickStart/ks_v2x_receiver.git
       git clone https://git.hs-coburg.de/KickStart/lv_cam.git
       git clone https://git.hs-coburg.de/KickStart/ks_loc.git
       git clone https://git.hs-coburg.de/KickStart/lv_loc.git
```
+ Once the packages have been cloned into the workspace, the next step is to build and source the workspace. This can be done by executing the following commands:

```
      colcon build
      source install/setup.bash
```

+ In the terminal we will run the following command to run the nodes.
```
      ros2 launch ks_trajectory_planner multi_node_launch2.py
      ros2 run lv_cam v2xcam
      ros2 run lv_loc lv_loc

```

+ Now to follow the movement of lead vehicle based on the direction where it is going left, straight and right. Following command will be run in new terminal:

```
      ros2 topic pub /selected_path std_msg/Int8 "data:0"        # To follow the lead vehile in left direction
      ros2 topic pub /selected_path std_msg/Int8 "data:1"        # To follow the lead vehile in straight direction
      ros2 topic pub /selected_path std_msg/Int8 "data:2"        # To follow the lead vehile in right direction
      ros2 topic pub /selected_path std_msg/Int8 "data:3"        # For manual Driven

```
# Test Cases
The following test cases are designed to validate the functionality of the object detection component. By running the test script, it can be ensured that the component behaves as expected under different scenarios. These tests ensure robust and accurate performance of the trajectory planner system under various operating conditions.

For checking the test cases, run the code below
```
python -m pytest -v test/TP_test.py
```
For test and coverage report to be included
```
python3 -m pytest --cov=ks_trajectory_planner --cov-report html:./test/reports/html_cov        --cov-report xml:./test/reports/coverage.xml        --html=./test/reports/test_report.html --self-contained-html -v test/TP_test.py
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
    <img src="images/TestCaseResultsUpdated.png" width=1200 height=500>
</div>