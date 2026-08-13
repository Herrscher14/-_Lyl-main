# Smart Healthcare Intelligent Vehicle Project

## Competition Overview

This project was designed and developed by the "Fresh Orange Fast Run" team from Xi'an Polytechnic University for the D-Robotics Smart Healthcare Challenge of the 21st National Undergraduate Smart Car Competition.

Instructor: Xun Li  
Team Captain: Huichun Wang  
Team Members: Jinheng Yuan, Xinqing Liu, Chang Liu, and Jiaqiang Li

## Project Objectives

The project targets a simulated healthcare environment and develops an intelligent vehicle with environmental perception, autonomous navigation, target recognition, dynamic obstacle avoidance, task decision-making, and human-machine interaction capabilities. Within the 180-second competition period, the vehicle is expected to complete the following tasks autonomously:

1. Start from the launch point in Area A, avoid obstacles safely, reach the task publishing point, and obtain the patrol direction from a QR code.
2. Enter Area C through the passage in Area B and complete one clockwise or counterclockwise patrol lap along the yellow channel.
3. Recognize a human-shaped stand during the patrol, invoke a large model for image understanding, and report the result through voice or an on-board display.
4. Leave Area C after the patrol, reach the passage entrance in Area B, and complete the competition sequence.

## System Design

The system uses a layered architecture consisting of perception, localization, decision-making, control, and interaction. Each function runs as a ROS 2 node and communicates through topics, parameters, and state messages. A task state machine coordinates the subsystems and switches vehicle behaviors according to its position, perception results, and the current competition task.

### 1. Hardware Platform

The vehicle is built on the OriginCar intelligent robot kit, retaining its original chassis and vehicle components. The main controller is the D-Robotics RDK X5, which is equipped with the Sunrise 5 chip and provides 10 TOPS of computing power for visual perception, navigation control, and large-model interaction.

The main sensing and actuation components are:

- **Vision camera:** Captures track images for yellow-channel extraction, QR localization and decoding, obstacle detection, and human-target recognition.
- **LiDAR:** Provides surrounding distance measurements for localization, front and rear safety checks, wall constraints, and obstacle avoidance.
- **Odometry and TF:** Provide vehicle motion state and coordinate transforms for waypoint tracking, area detection, and attitude adjustment.
- **Ackermann chassis:** Receives linear velocity and steering commands for forward motion, steering, stopping, and recovery by reversing.

### 2. Software Architecture and Task Scheduling

The software is built on ROS 2 and includes chassis drivers, sensor acquisition, navigation and localization, visual recognition, motion control, task state-machine, and large-model interaction modules. The state machine starts or stops functional nodes based on odometry, QR results, navigation progress, and visual trigger signals.

When switching between stages, the previous control process is stopped before control of the chassis is handed to the next node. This prevents multiple nodes from publishing velocity commands simultaneously. If a child process exits unexpectedly, navigation fails, or task information is invalid, the state machine can abort the current sequence and publish zero velocity commands to keep the vehicle safe.

### 3. Environmental Perception and Localization

The system obtains environmental information from the camera and LiDAR. The vision nodes perform color segmentation, object detection, and QR decoding, producing channel-center, target-position, obstacle-range, and task-direction information. LiDAR detects traversable space in front of, behind, and on both sides of the vehicle, providing safety constraints for visual decisions.

During navigation, the vehicle pose is estimated from the map, odometry, LiDAR, and TF transforms. The modules exchange position information in a common coordinate system, allowing global waypoints to be transformed into the vehicle frame for real-time control.

### 4. Path Patrol and Motion Control

Clockwise and counterclockwise waypoint sets are stored in configuration files. After the QR code provides the task direction, the corresponding route is selected. During patrol, the controller does not simply follow the current waypoint. It dynamically selects a look-ahead point from the path according to the vehicle position. This reduces frequent steering caused by dense waypoints and improves trajectory continuity and passing efficiency.

The controller first transforms the look-ahead point from the map frame to the vehicle frame, calculates the difference between the target direction and the current heading, and generates the steering command with a PD controller. When the heading error is large or the target is behind the vehicle, the system reduces the forward speed and enters an attitude-adjustment mode. Patrol resumes after the vehicle is aligned with the route. Waypoint pass radius, endpoint tolerance, and waypoint-skipping logic are also used to balance arrival accuracy and driving efficiency.

### 5. Vision-LiDAR Fusion for Obstacle Avoidance

The obstacle-avoidance system combines visual target information with LiDAR measurements. The vision side estimates obstacle direction and distance trends from horizontal image offset, bottom position, and area changes, then calculates a steering correction for active bypassing. The LiDAR side checks the forward safety distance and the positions of walls on both sides, restricting unsafe steering and preventing the vehicle from approaching an obstacle while driving close to a boundary.

When an obstacle is too close in front, the vehicle immediately stops moving forward. If the rear space is safe, it performs a short reverse maneuver to create room for subsequent steering. After the obstacle leaves the effective area, the system enters a short buffer stage and then resumes waypoint tracking, QR tracking, or endpoint tracking according to the interrupted task state.

### 6. QR Recognition and Route Decision

When the vehicle approaches the task publishing point in Area A, the patrol state switches to QR tracking. The controller calculates the offset between the QR center and the image center so that the vehicle remains aligned with the target while approaching. It also reduces the speed according to the QR area, leaving enough time for stable decoding.

After decoding, the system selects the clockwise or counterclockwise waypoint set and enters the selected route from a common transition point. If decoding still fails after the QR reaches the close-range threshold, or if the target is continuously lost during tracking, the system exits QR tracking and restores the original navigation flow instead of leaving the vehicle stopped in a local area.

### 7. Yellow-Channel Following

After entering Areas B and C, the vehicle switches to visual following of the yellow channel. The system converts the image color space, applies threshold segmentation to extract the drivable yellow region, and defines a visual look-ahead point in front of the vehicle. The controller calculates steering from the deviation between the look-ahead point and the image center, while adjusting speed according to the curvature so that the vehicle remains within the yellow area.

During the patrol, the state machine continues monitoring visual markers and object-detection results. Once the exit conditions are met, it stops yellow-channel control and enters the subsequent return sequence.

### 8. Human Recognition and Large-Model Interaction

When a human-shaped stand is detected at a configured waypoint or in a designated area, the vehicle first slows down or briefly stops, then sends a capture and image-understanding trigger. An upper-layer service obtains the current image and invokes a large model to analyze the scene and human target semantically, converting the result into readable text. The result can be spoken by a text-to-speech module or displayed on the on-board screen.

The system also connects the QR direction result to the voice module. After receiving the task information, it can announce the selected patrol direction, making the task execution more visible and interactive.

### 9. End-to-End Task Flow

1. The vehicle starts from point P and travels to the task publishing point in Area A using visual following or configured waypoints, while using vision and LiDAR for obstacle avoidance.
2. At the task point, it tracks and decodes the QR code to obtain the clockwise or counterclockwise patrol instruction.
3. The state machine loads the corresponding waypoint set and guides the vehicle through Area B toward Area C.
4. After entering the yellow channel, the vehicle switches to visual following and completes one patrol lap in the selected direction.
5. During the patrol, it recognizes the human-shaped stand, triggers large-model image understanding, and reports the result through voice or display.
6. After the patrol, the vehicle leaves Area C along the yellow channel, reaches the passage entrance in Area B, publishes a stop command, and ends the task.

Through this design, the system closes the loop from environmental perception and autonomous localization to path tracking, obstacle avoidance, task recognition, and interaction feedback. It enables the intelligent vehicle to complete inspection and patrol tasks continuously and reliably in the simulated healthcare environment.
