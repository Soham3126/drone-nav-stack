# Installing on the Raspberry Pi 5

Ubuntu Server 24.04 (64-bit) + ROS 2 Jazzy. Fit the active cooler first: without it the Pi slows itself down under
load. No Gazebo and no ArduPilot SITL here.

**What this gives you:** the navigation code installed and its simulator-free tests running on the Pi, including the
CPU cost on the real hardware. **What it does not:** a flying drone. The repository has only a simulation launch file
so far (`sim.launch.py`); see "Still missing for the drone".

## 1. Ubuntu and ROS
1. Raspberry Pi Imager: *Other general-purpose OS -> Ubuntu -> Ubuntu Server 24.04 LTS (64-bit)*.
2. ROS 2 Jazzy: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>, installing `ros-jazzy-ros-base`
   (not desktop) and `ros-dev-tools`; then `sudo rosdep init; rosdep update`.

## 2. Packages
```
sudo apt update
sudo apt install -y \
  ros-jazzy-cartographer ros-jazzy-cartographer-ros \
  ros-jazzy-nav2-planner ros-jazzy-nav2-smac-planner ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-nav2-map-server ros-jazzy-nav2-msgs ros-jazzy-nav2-util \
  ros-jazzy-robot-state-publisher ros-jazzy-tf2-tools ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge \
  python3-numpy python3-scipy python3-pandas python3-matplotlib python3-opencv python3-yaml python3-psutil \
  python3-pip python3-pytest tmux stress-ng
python3 -m pip install --user --break-system-packages pymavlink
```

## 3. This repository
`drone_bringup` and `drone_sim` list Gazebo and RViz as dependencies, so skip `rosdep install` here: step 2 has
everything the Pi needs.
```
mkdir -p ~/drone_ws && git clone https://github.com/<your-account>/<this-repo>.git ~/drone_ws/src
echo "source ~/drone_ws/src/setup/env.sh" >> ~/.bashrc && source ~/.bashrc
ros_env
cd ~/drone_ws && colcon build --symlink-install --parallel-workers 2
```

## 4. Check, and measure the Pi
```
cd ~/drone_ws && colcon test --packages-select drone_bridge drone_frontier drone_mission
colcon test-result --verbose                 # 105 tests, 0 failures
cd src
scripts/run_c.sh C1                          # planner: PASS, and its planning time on the Pi
scripts/run_c.sh C7                          # one mission in the full arena at real-time speed (about 15 minutes)
```
C7 prints the CPU use of the planner, frontier server and mission brain on the Pi. It does not include Cartographer,
the bridge, the sensors, the camera or survivor detection.

## Still missing for the drone
* A launch file for the real drone: no Gazebo, `use_sim_time:=false`, `/scan` from the RPLIDAR C1 driver
  ([`sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2), built from source), the IMU driver publishing
  `/imu_raw`, and the bridge's `fc_url` pointing at the flight controller's serial port instead of
  `tcp:127.0.0.1:5762`.
* The values marked `RE-SET` in `drone_bringup/params/ardupilot/sitl_extnav.parm`, measured on the drone.
* Ground station: `ros_env` keeps ROS traffic on the Pi. Set `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` before calling it
  when the ground station has to see the map.
