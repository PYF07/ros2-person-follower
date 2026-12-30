# ROS 2 Person Follower with YOLOX and TurtleBot3

This project demonstrates a person-following robot using ROS 2 Humble, YOLOX, OpenCV, TurtleBot3, Gazebo, and RViz2.

The robot searches for a person with its camera, estimates how far away they are, and follows them at a safe distance. It needs only one normal camera for this, no depth camera and no graphics card.

It builds on two earlier projects: [face tracking](https://github.com/PYF07/face_tracker) (finding something in an image) and the [turtle catcher](https://github.com/PYF07/catch-them-all-ros2) (driving towards a target).

## Demo

![Person Follower Demo](media/demo.gif)

## Screenshots

The robot turns until a person comes into view:

![Searching](media/searching.png)

Following at a safe distance. The map view shows only what the LiDAR sees at this moment, the robot does not build a map:

![Following](media/following.png)

## Features

* Person detection with YOLOX-Nano on the CPU
* Distance estimation from a single camera
* Follows at 2.2 m, and backs away when the person comes closer
* Turns to the side where the person was last seen when it loses them
* Slows down and steers around obstacles with LiDAR
* Live camera view with detection box, state, distance, and angle
* Prints a summary and saves every run to a CSV file

## Results

Measured in Gazebo simulation. Each run lasts 120 s. The person walks in a loop at 0.2 m/s, and the robot starts with its back to them.

| Start | Found after | Kept in view | Times lost | Mean distance | Distance estimate error |
| --- | --- | --- | --- | --- | --- |
| Person far ahead | 5.7 s | 100 % | 0 | 2.84 m | 0.10 m |
| Person on the other side of the room | 8.5 s | 100 % | 0 | 2.39 m | 0.13 m |
| Person walking towards the robot | 8.2 s | 97 % | 1 | 2.44 m | 0.16 m |

The estimate error is the mean difference to the true position of the person in the simulation. The mean distance is above the goal of 2.2 m because the robot first has to catch up.

## Problem and Solution: The Lost Person

With all windows open, the robot kept losing a person who was clearly visible. The detector was not the problem. The camera images were 640 x 480 (920 KB), larger than the 512 KB shared memory of Fast DDS, the default ROS 2 middleware. On a busy computer they arrived late or got lost.

The solution was a smaller image of 416 x 312, which is also exactly what the detector needs:

| Camera image | Detections per second | Times lost | Kept in view |
| --- | --- | --- | --- |
| 640 x 480 | 3.4 | 9 | 66 % |
| 416 x 312 | 4.9 | 0 | 100 % |

## System

Tested with:

* ROS 2 Humble
* TurtleBot3 Waffle Pi (camera tilted up by 19 degrees)
* Gazebo Classic 11
* OpenCV 5.0
* RViz2

The commands below are for Ubuntu 22.04.

## Dependencies

```bash
sudo apt update
sudo apt install ros-humble-turtlebot3-gazebo ros-humble-gazebo-ros-pkgs ros-humble-vision-msgs ros-humble-cv-bridge python3-opencv
```

## Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/PYF07/ros2-person-follower.git
cd ~/ros2_ws
colcon build --packages-select person_follower
source install/setup.bash
```

## Run the Project

### Terminal 1: Start Gazebo, the Detector, and RViz2

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch person_follower simulation.launch.py
```

### Terminal 2: Start Following

Wait until the camera image is visible in RViz2, then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch person_follower follow.launch.py
```

### Options

| Option | Effect |
| --- | --- |
| `run_time:=0.0` | Follow until Ctrl+C (terminal 2) |
| `gui:=false` | No Gazebo window (terminal 1) |

The follow distance, speeds, and safety distances are in `config/params.yaml`. Build again after editing.

## How It Works

```text
Camera image
     ↓
detector_node (YOLOX: where is a person?)
     ↓
/person_detections
     ↓
follower_node (how far? which direction?)  ←  /scan (is the way free?)
     ↓
/cmd_vel
```

**Direction:** the horizontal position of the box gives the angle to the person.

**Distance:** the top and bottom of the box give two viewing angles. With a known body height of 1.7 m, these two angles give the distance.

**Control:** two P controllers. One turns the robot towards the person, the other keeps the distance.

## Topics

| Topic | Type | Used for |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | Camera input |
| `/person_detections` | `vision_msgs/Detection2DArray` | Boxes of all detected people |
| `/person_image` | `sensor_msgs/Image` | Camera view with boxes and state |
| `/follower_status` | `std_msgs/String` | Current state as text |
| `/person_marker` | `visualization_msgs/Marker` | Estimated person in RViz2 |
| `/scan` | `sensor_msgs/LaserScan` | Obstacle check |
| `/cmd_vel` | `geometry_msgs/Twist` | Robot movement |

## Project Structure

```text
ros2-person-follower/
├── config/            # Parameters
├── launch/            # Simulation and follower
├── media/             # Demo and screenshots
├── models/            # Waffle Pi with tilted camera
├── person_follower/   # Detector, follower, geometry
├── rviz/
├── test/
├── weights/           # YOLOX-Nano model
├── worlds/            # Room with a walking person
├── package.xml
├── setup.py
└── README.md
```

## Limits

* Simulation only, not yet tested on a real robot
* The distance is wrong if the person sits, is partly hidden, or is much taller or shorter than 1.7 m
* With several people, the robot stays with the closest box in the image and can switch by mistake
* The simulated person is visible to the camera but not to the LiDAR

## Future Improvements

* Test on a real TurtleBot3
* Recognize one specific person
* Explore an unknown room and search for an object

## License

This project is licensed under the MIT License.

The YOLOX-Nano weights are from [Megvii YOLOX](https://github.com/Megvii-BaseDetection/YOLOX), and the robot model is based on [ROBOTIS turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations). Both use the Apache License 2.0.

## Author

Parsa Yadollahi
