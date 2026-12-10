# Required Libraries & Dependencies

This document lists all system tools, ROS 2 packages, and external libraries required to build and run the **YELLOW_ROVER** workspace on **Ubuntu 24.04 LTS (Noble Numbat)**.

> **Note:** This file is updated incrementally as new packages and features are added to the workspace.

---

## 1. Target Platform

- **Operating System:** Ubuntu 24.04 LTS (Noble Numbat)
- **ROS 2 Distribution:** ROS 2 Jazzy Jalisco
- **Build System:** `colcon` (`ament_cmake` / `ament_python`)

---

## 2. Base System & ROS 2 Jazzy Setup

### 2.1 Locale Configuration
Ensure UTF-8 locale is enabled:
```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 2.2 Enable Universe & Add the ROS 2 Apt Repository (`ros2-apt-source`)
```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe

export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```
*(Ensure `/etc/apt/sources.list.d/ubuntu.sources` includes `noble-updates` and `noble-backports` alongside `noble`.)*

### 2.3 Install ROS 2 Jazzy & Build Tools
Update package index and install either the full desktop suite (for development workstations with RViz/GUI tools) or `ros-base` (for headless onboard rover computers):

- **Workstation (GUI + RViz + tools):**
  ```bash
  sudo apt update && sudo apt upgrade -y
  sudo apt install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions python3-rosdep
  ```

- **Onboard Rover (headless):**
  ```bash
  sudo apt update && sudo apt upgrade -y
  sudo apt install -y ros-jazzy-ros-base ros-dev-tools python3-colcon-common-extensions python3-rosdep
  ```

### 2.4 Initialize `rosdep` & Source Environment
Run `rosdep init` once on a fresh machine:
```bash
sudo rosdep init
rosdep update
```

Add ROS 2 sourcing to `~/.bashrc` (or source manually per terminal):
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 3. Core Workspace Tooling Summary

| Package / Tool | Purpose | Install Method |
| :--- | :--- | :--- |
| `ros-jazzy-desktop` / `ros-jazzy-ros-base` | Core ROS 2 Jazzy runtime & middleware | `apt` |
| `ros-dev-tools` | ROS 2 development & build utilities | `apt` |
| `python3-colcon-common-extensions` | `colcon` workspace build tool | `apt` |
| `python3-rosdep` | Automated ROS package dependency resolver | `apt` |

---

## 4. Hardware-Specific Drivers & Libraries

The following dependencies support the rover's hardware stack on **Raspberry Pi 5 (Ubuntu 24.04 / ROS 2 Jazzy)**.

### 4.1 ESP32 DDSM Driver HAT (A) + 4× DDSM115 Motors (40-Pin GPIO UART JSON Bridge)
- **System / Python & Debug packages (`apt`):**
  ```bash
  sudo apt install -y python3-serial minicom
  ```
- **Raspberry Pi 5 Ubuntu 24.04 GPIO UART enablement (`/dev/ttyAMA0`):**
  - Add `dtoverlay=uart0-pi5` under `[all]` in `/boot/firmware/config.txt`.
  - Ensure `/boot/firmware/cmdline.txt` does not contain `console=serial0,115200` or `console=ttyAMA0,115200`.
  - Disable `serial-getty@ttyAMA0.service` if active (`sudo systemctl disable --now serial-getty@ttyAMA0.service`).
- **Serial port permissions:**
  ```bash
  sudo usermod -aG dialout,tty $USER
  # Log out and back in (or reboot) for group membership to take effect
  ```

### 4.2 YDLIDAR G4 (2D LiDAR)
- **Build prerequisites (`apt`):**
  ```bash
  sudo apt install -y cmake build-essential git
  ```
- **Core C++ SDK (`YDLidar-SDK` — built from source):**
  ```bash
  git clone https://github.com/YDLIDAR/YDLidar-SDK.git
  cd YDLidar-SDK
  mkdir build && cd build
  cmake ..
  make -j4
  sudo make install
  ```
- **ROS 2 Driver (`ydlidar_ros2_driver` — built from source in `src/`):**
  Use a ROS 2 Jazzy-compatible fork/branch (such as `fordft/ydlidar_ros2_driver_jazzy` or `NamaiBest/YDLidar_Jazzy-Patched`) so it compiles cleanly on Ubuntu 24.04, then run `startup/initenv.sh` for the persistent `/dev/ydlidar` udev symlink.

### 4.3 BNO086 9-DOF IMU
- **System tools & I2C permissions (`apt`):**
  ```bash
  sudo apt install -y i2c-tools
  sudo usermod -aG i2c $USER
  ```
- **Raspberry Pi 5 Ubuntu I2C enablement:** Ensure `dtparam=i2c_arm=on` is present in `/boot/firmware/config.txt` (or `/boot/firmware/usercfg.txt`), then verify detection (`0x4A` or `0x4B`) with `i2cdetect -y 1`.
  *(If high-rate I2C clock stretching issues occur, set `dtparam=i2c_arm=on,i2c_arm_baudrate=100000` or use UART/SPI.)*
- **ROS 2 Driver (`bno08x_driver` — native C++ SH-2 driver for ROS 2 Jazzy):**
  - Clone `https://github.com/bnbhat/bno08x-ros2-driver.git` into `src/` and build via `colcon` (supports up to 200–400 Hz `sensor_msgs/Imu` + `sensor_msgs/MagneticField` over I2C).

### 4.4 OBSBOT Meet 2 Camera (USB UVC)
- **System inspection tool (`apt`):**
  ```bash
  sudo apt install -y v4l-utils
  ```
- **ROS 2 Camera & Image Transport (`apt`):**
  ```bash
  sudo apt install -y ros-jazzy-v4l2-camera ros-jazzy-image-transport ros-jazzy-image-transport-plugins
  ```
  *(Alternative driver: `ros-jazzy-usb-cam`.)*

---

## 5. Workspace Package Dependencies

### 5.1 `rover_description`
- **ROS 2 Jazzy packages (`apt`):**
  ```bash
  sudo apt install -y \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-xacro \
    ros-jazzy-urdf \
    ros-jazzy-rviz2 \
    liburdfdom-tools
  ```
  *(Note: `ros-jazzy-joint-state-publisher-gui` and `ros-jazzy-rviz2` are only required on the development workstation for GUI visualization; `robot-state-publisher`, `xacro`, and `urdf` are needed on the Raspberry Pi 5.)*

### 5.2 `motor_control`
- **ROS 2 Jazzy & Python packages (`apt`):**
  ```bash
  sudo apt install -y \
    ros-jazzy-rclpy \
    ros-jazzy-diagnostic-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-nav-msgs \
    ros-jazzy-sensor-msgs \
    ros-jazzy-tf2-ros \
    ros-jazzy-teleop-twist-keyboard \
    python3-serial \
    python3-pytest
  ```
  *(Note: `ros-jazzy-teleop-twist-keyboard` is optional for manual keyboard driving tests.)*

### 5.3 `camera_control`
- **ROS 2 Jazzy & system packages (`apt`):**
  ```bash
  sudo apt install -y \
    ros-jazzy-v4l2-camera \
    ros-jazzy-image-transport \
    ros-jazzy-image-transport-plugins \
    ros-jazzy-camera-info-manager \
    v4l-utils
  ```
  *(Optional viewer for quick desktop testing: `sudo apt install -y ros-jazzy-rqt-image-view`.)*

### 5.4 `lidar_control`
- **Source dependencies (not in `apt` — required on Raspberry Pi 5 / LiDAR host):**
  - `YDLidar-SDK` (built and installed via CMake, see Section 4.2)
  - `ydlidar_ros2_driver` (Jazzy-compatible branch cloned into `src/`)
- *(Tip for Ubuntu 24 dev laptop without `ydlidar_ros2_driver` cloned: run `rosdep install --from-paths src --ignore-src -r -y --skip-keys "ydlidar_ros2_driver bno08x_driver"`.)*

### 5.5 `imu_control`
- **Source & system dependencies (required on Raspberry Pi 5 / IMU host):**
  - `bno08x_driver` (`https://github.com/bnbhat/bno08x-ros2-driver.git` cloned into `src/`)
  - `i2c-tools` (`apt`) and user in `i2c` group (`sudo usermod -aG i2c $USER`)
  - Raspberry Pi 5 I2C enabled (`dtparam=i2c_arm=on` in `/boot/firmware/config.txt`)

### 5.6 `rover_localization`
- **ROS 2 Jazzy packages (`apt`):**
  ```bash
  sudo apt install -y \
    ros-jazzy-robot-localization \
    ros-jazzy-rf2o-laser-odometry
  ```

### 5.7 `rover_navigation`
- **ROS 2 Jazzy packages (`apt`):**
  ```bash
  sudo apt install -y \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup
  ```

### 5.8 `rover`
- **Workspace & Python packages (`apt`):**
  - Workspace packages (`rover_description`, `motor_control`, `camera_control`, `lidar_control`, `imu_control`, `rover_localization`, `rover_navigation`)
  - `python3-yaml` (`apt`) and `ament_index_python` (for reading `config/modes.yaml` in `rover.launch.py` and `modes`)

### Automated Install (`rosdep`)
```bash
rosdep install --from-paths src --ignore-src -r -y
```

---

## 6. Dependency Update Log

| Step | Added Libraries / Packages | Reason |
| :--- | :--- | :--- |
| **Step 1** | Base Ubuntu 24.04 + ROS 2 Jazzy (`ros-jazzy-desktop` / `ros-jazzy-ros-base`, `ros-dev-tools`, `python3-colcon-common-extensions`, `python3-rosdep`) | Initial workspace and build tooling setup. |
| **Step 2** | `python3-serial`, `cmake`, `build-essential`, `git`, `YDLidar-SDK` + `ydlidar_ros2_driver`, `i2c-tools` + `bno08x_driver` / `adafruit-circuitpython-bno08x`, `v4l-utils`, `ros-jazzy-v4l2-camera`, `ros-jazzy-image-transport`, `ros-jazzy-image-transport-plugins` | Hardware driver & system dependencies for ESP32 DDSM HAT + DDSM115 motors, YDLIDAR G4, BNO086 IMU, and OBSBOT Meet 2 camera on Raspberry Pi 5. |
| **Step 3** | `minicom`, `tty` group, `dtoverlay=uart0-pi5` (`/dev/ttyAMA0`) | Added serial debugging tool and Raspberry Pi 5 40-pin GPIO UART configuration for DDSM Driver HAT (A). |
| **Step 4** | `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher`, `ros-jazzy-joint-state-publisher-gui`, `ros-jazzy-xacro`, `ros-jazzy-urdf`, `ros-jazzy-rviz2`, `liburdfdom-tools` | Dependencies for `src/rover_description` URDF/Xacro expansion, TF publishing, and RViz2 visualization. |
| **Step 5** | `ros-jazzy-rclpy`, `ros-jazzy-geometry-msgs`, `ros-jazzy-nav-msgs`, `ros-jazzy-sensor-msgs`, `ros-jazzy-tf2-ros`, `ros-jazzy-teleop-twist-keyboard`, `python3-pytest` | ROS 2 Python runtime, message types, TF2 broadcaster, teleop testing, and unit test dependencies for `src/motor_control`. |
| **Step 6** | *No new dependencies* | Refactored `motor_control` so all parameter values live solely in `config/motor_control.yaml`. |
| **Step 7** | `ros2-apt-source` repo setup, `bno08x_driver` primary IMU driver | Modernized Ubuntu 24.04 ROS 2 repository setup to `ros2-apt-source` and standardized BNO086 on native `bno08x_driver` (also added `use_stamped_cmd_vel` toggle in `motor_control`). |
| **Step 8** | `ros-jazzy-camera-info-manager`, `ros-jazzy-rqt-image-view` *(optional viewer)* (plus `ros-jazzy-v4l2-camera`, `ros-jazzy-image-transport`, `ros-jazzy-image-transport-plugins`, `v4l-utils`) | Dependencies for `src/camera_control` (`v4l2_camera_node` + compressed image transport + desktop image testing). |
| **Step 9** | `YDLidar-SDK` + Jazzy-patched `ydlidar_ros2_driver` (`src/lidar_control` runtime dep) | Source dependencies and `rosdep` skip-key guidance for `src/lidar_control` (YDLIDAR G4). |
| **Step 10** | `bno08x_driver` (`src/imu_control` runtime dep, plus `i2c-tools`, `i2c` group, `dtparam=i2c_arm=on`) | Source and system dependencies for `src/imu_control` (BNO086 9-DOF IMU over I2C). |
| **Step 11** | `ros-jazzy-robot-localization`, `ros-jazzy-rf2o-laser-odometry` | EKF sensor fusion (`ekf_node`) and 2D LiDAR scan-matching odometry (`rf2o_laser_odometry_node`) for `src/rover_localization`. |
| **Step 12** | `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup` | 2D SLAM mapping and autonomous navigation stack dependencies for `src/rover_navigation`. |
| **Step 13** | *No new external dependencies* | Added `src/rover` master launch package tying together all workspace packages. |
| **Step 14** | *No new dependencies* | Set `use_slam` and `use_nav` defaults to `true` in `src/rover/launch/rover.launch.py`. |
| **Step 15** | *No new dependencies* | Documented workspace `Commands` section in `README.md`. |
| **Step 16** | `ament_index_python` *(explicit `<exec_depend>` in `src/rover/package.xml`)* | Added `modes` CLI script in `src/rover` to list launch flags and defaults. |
| **Step 17** | `python3-yaml` | YAML parsing dependency for `src/rover/config/modes.yaml` in `rover.launch.py` and `modes`. |
| **Step 18** | *No new dependencies* | Added automatic `map`/SLAM guard and Nav2 `/odometry/filtered` → `/odom` fallback remap in `rover.launch.py`. |
| **Step 19** | `ros-jazzy-diagnostic-msgs` | Standard ROS 2 diagnostics messages (`DiagnosticArray`) for `motor_control` health and serial recovery telemetry. |
| **Step 20** | *No new dependencies* | Added detailed hardware `Connections` pinout and wiring section to `README.md`. |
| **Step 21** | *No new dependencies* | Added DDSM115 directional V-grip placement details under `Hardware Architecture` in `README.md`. |
| **Step 22** | *No new dependencies* | Fixed `motor_control` deferred serial startup retry and aligned `collision_monitor` `enable_stamped_cmd_vel: false` in `nav2_params.yaml`. |
| **Step 23** | *No new dependencies (`nav2_mppi_controller` ships with `ros-jazzy-navigation2`)* | Configured `nav2_mppi_controller::MPPIController` (`DiffDrive`) in `src/rover_navigation/config/nav2_params.yaml`. |
| **Step 24** | *No new dependencies* | Extended `rover_setup_checklist.txt` with Steps 9–12 for end-to-end Pi 5 driver setup, calibration updates, subsystem bring-up, SLAM, and Nav2. |
