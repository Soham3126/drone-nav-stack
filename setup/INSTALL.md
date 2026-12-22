# Installing on a fresh computer

For **Ubuntu 24.04 + ROS 2 Jazzy**. For the drone's Raspberry Pi 5 use [`INSTALL_PI5.md`](INSTALL_PI5.md) instead: the
Pi does not need Gazebo or ArduPilot SITL. Takes about 1-2 hours, most of it downloads and ArduPilot's build. Follows
the guidebook's chapter 3; the differences are in [`../JAZZY_NOTES.md`](../JAZZY_NOTES.md). The Ubuntu 22.04 + Humble
instructions are in this file on the Humble branches.

## 1. ROS 2 Jazzy and tools
Follow the official guide: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> (desktop install),
then:
```
sudo apt install -y ros-dev-tools
sudo rosdep init; rosdep update
```

## 2. Gazebo Harmonic, SLAM, planning and test packages
Harmonic is Jazzy's own Gazebo, so it comes with `ros-jazzy-ros-gz`; the separate OSRF repository is not needed.
```
sudo apt update
sudo apt install -y ros-jazzy-ros-gz \
  ros-jazzy-cartographer ros-jazzy-cartographer-ros \
  ros-jazzy-nav2-planner ros-jazzy-nav2-smac-planner ros-jazzy-nav2-theta-star-planner \
  ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-msgs ros-jazzy-nav2-util \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-tf2-tools \
  ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge ros-jazzy-topic-tools
```

## 3. Python libraries and tools
```
sudo apt install -y python3-numpy python3-scipy python3-pandas python3-matplotlib python3-opencv python3-yaml \
  python3-psutil python3-pip tmux stress-ng
python3 -m pip install --user --break-system-packages pymavlink evo py-spy
```
Ubuntu 24.04's own numpy (1.26) and scipy (1.11) work together, so scipy no longer comes from pip. Do not install
MAVProxy this way: it pulls in numpy 2, which does not match ROS's own packages. It belongs in ArduPilot's
environment (step 5).

## 4. NVIDIA driver (only on a computer with an NVIDIA GPU)
```
sudo ubuntu-drivers install && sudo reboot
nvidia-smi
```

## 5. ArduPilot SITL, pinned to Copter 4.7.2
```
cd ~ && git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
source ~/venv-ardupilot/bin/activate
git fetch --tags && git checkout Copter-4.7.2 && git submodule update --init --recursive
./waf configure --board sitl && ./waf copter
git describe --tags --exact-match --match 'Copter-*'     # must print Copter-4.7.2
deactivate
```
On 24.04 the installer creates `~/venv-ardupilot` and may add a line to `~/.bashrc` that activates it: comment that
line out (ROS needs the system Python). `ap_env` activates it where it is needed.

## 6. ArduPilot's Gazebo plugin
```
sudo apt install -y rapidjson-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-gl
source /opt/ros/jazzy/setup.bash          # Gazebo's development files come from ROS's packages
cd ~ && git clone https://github.com/ArduPilot/ardupilot_gazebo
cd ardupilot_gazebo && mkdir -p build && cd build
GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo && make -j$(nproc)
```

## 7. This repository
The scripts expect it at `~/drone_ws/src`. A workspace built on Humble cannot be reused: delete its `build/`,
`install/` and `log/` first.
```
mkdir -p ~/drone_ws && git clone https://github.com/<your-account>/<this-repo>.git ~/drone_ws/src
echo "source ~/drone_ws/src/setup/env.sh" >> ~/.bashrc && source ~/.bashrc
ros_env
cd ~/drone_ws && rosdep install --from-paths src --ignore-src -r -y && colcon build --symlink-install
```

## 8. Check
```
cd ~/drone_ws && colcon test --packages-select drone_bridge drone_frontier drone_mission
colcon test-result --verbose                                      # 105 tests, 0 failures
cd src && scripts/run_c.sh C1                                     # planner: 36 of 36 cases, PASS
scripts/run_test.sh B8 w0_box_room truth 1500                     # 7 take-offs in Gazebo, PASS
```
