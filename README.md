# Patrol Robot - Perception Module

> **Autonomous Patrol Robot - Person Following & Obstacle Detection System**

> Developed as part of internship project at **Daegu Catholic University**<br>
> **September - December 2025**


## Overview 
This module handles the perception part for the patrol robot using ROS 2 Humble.
- **Person Detection** : Detect and track people using YOLO11 + RealSense Depth Camera.
- **Obstacle Detection** : Monitors 3 zones (left, center, right) with distance warnings.
- **Goal Publishing** : Publish 3D goal coordinates.

## Prerequisites
### Hardware Requirements
- **Camera** : Intel RealSense Depth Camera D435if
- **Connection** : USB 3.0 port

### Software Requirements
- ROS 2 Humble
- Python 3.10+
- **WSL2 (Ubuntu 22.04)**

**\* NOTE** : This project is set up on **WSL** due to hardware constraints. If you are using Ubuntu, you can adjust as you need.

## Installation (WSL2)
### 1. Install build tools & dependencies

```
sudo apt update
sudo apt install -y git libssl-dev libusb-1.0-0-dev libudev-dev pkg-config libgtk-3-dev cmake build-essential
sudo apt install -y ros-humble-vision-msgs ros-humble-cv-bridge ros-humble-image-transport ros-humble-tf-transformations
```

Install python libraries :
 
```
pip3 install ultralytics opencv-python numpy ros2-numpy transforms3d
```

### 2. Build Librealsense (RSUSB Backend)

**\* NOTE** : For my case, if I don't use RSUSB backend method, the kernel cannot find the realsense camera.

```
cd ~
git clone https://github.com/IntelRealSense/librealsense.git
cd librealsense
mkdir build && cd build

cmake ../ -DFORCE_RSUSB_BACKEND=true -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=false -DBUILD_GRAPHICAL_EXAMPLES=false
```

```
make -j$(nproc)
sudo make install
sudo ldconfig
```

### 3. Setup workspace & clone repository

```
mkdir -p ~/patrol_robot_ws/src
cd ~/patrol_robot_ws/src

git clone https://github.com/Pichanokk/patrol-robot-perception.git perception_pkg
```

Clone RealSense ROS wrapper (Use specific version that compatible with driver) :
```
git clone https://github.com/IntelRealSense/realsense-ros.git
cd realsense-ros
git checkout 4.56.4
cd ../..
```

Build the workspace :
```
colcon build
source install/setup.bash
```

### 4. Setup USB permission

```
# Copy udev rules to allow non-root access to the camera
cd ~/librealsense
sudo cp config/99-realsense-libusb.rules /etc/udev/rules.d/
```

## Run System (Real-World)
### 1. Attach camera (Windows PowerShell)
    
Open **PowerShell as Administrator** and run : 

```
# List devices to find USBID (e.g. 2-14)
usbipd list

# Attach device to WSL
usbipd attach --wsl Ubuntu --busid 2-14 
```

Troubleshooting - If the device is not found :

```
usbipd detach --busid 2-14
usbipd attach --wsl Ubuntu --busid 2-14 

# If still fails 
usbipd bind --busid 2-14 --force
```

### 2. Launch camera (Terminal 1)

```
source install/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true depth_module.profile:=1280x720x30 rgb_camera.profile:=1280x720x30
```

### 3. Run person detector (Terminal 2)

```
source install/setup.bash
ros2 run perception_pkg person_detector
```

### 4. Run obstacle detector (Terminal 3)

```
source install/setup.bash
ros2 run perception_pkg obstacle_detector
```

### 5. Run rviz

```
rviz2
```

## Run Simulation (person_detector_rgb_only)
Testing detection logic without real hardware using Gazebo.
### 1. Launch gazebo

```
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

### 2. Run person detector

```
source install/setup.bash
ros2 run perception_pkg person_detector_rgb_only
```

### 3. Run rviz

```
rviz2
```

## To Integrate with this module
- Topic : ```/perception/person_goal```
- Type : ```geometry_msgs/msg/PointStamped```

    ```
    self.goal_sub = self.create_subscription(
        PointStamped,
        '/perception/person_goal',
        self.goal_callback,
        10
    )
    ```
**\* NOTE** : This module does not publish ```/cmd_vel```.

## Development workflow

To avoid rebuilding every time you change a line of code, use the ```--symlink-install``` flag.

### 1. Build with symlinks

```
cd ~/patrol_robot_ws
colcon build --packages-select perception_pkg --symlink-install
source install/setup.bash
```

### 2. Applying changes

- **For logic changes** : (e.g. modifying ```person_detector.py```) No rebuild needed.
Just restart the node (```Ctrl + C``` -> Run).

- **For structure changes** : (e.g. adding new files, modifying ```setup.py```) Rebuild required.