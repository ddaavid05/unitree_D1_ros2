# unitree_D1_ros2

ROS 2 workspace sources for operating the Unitree D1 arm via a direct motor bridge.

## Robot setup and usage

### 1) Connect and SSH into the robot
First, connect your computer to the robot via Ethernet, then SSH into the robot:

```bash
ssh ubuntu@192.168.123.100
```

### 2) Start the bridge
Run the bridge script on the robot:

```bash
./marm_bridge_start_v2.sh
```

This script:
- stops the default DDS-based control running on the robot
- provides direct access to the motors for external control

## Build this repository as a ROS 2 workspace

### 1) Create a workspace and clone into `src/`
On your machine, create a workspace and clone this repo so that it becomes the `src/` folder:

```bash
mkdir -p ~/unitree_D1_ws
cd ~/unitree_D1_ws
git clone <REPO_URL> src
```

Replace `<REPO_URL>` with the GitHub URL of this repository.

### 2) Build with colcon
```bash
colcon build
```

(Optional, recommended) source the workspace:
```bash
source install/setup.bash
```

## Run

Launch everything using the main bringup launch file:

```bash
ros2 launch unitree_d1_bringup unitree_d1.launch.py
```

