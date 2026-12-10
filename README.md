# YELLOW_ROVER

ROS 2 workspace for the **Yellow Rover**, targeting **Ubuntu 24.04 LTS (Noble Numbat)** and **ROS 2 Jazzy Jalisco**.

---

## Workspace Structure

```text
YELLOW_ROVER/
├── src/                         # ROS 2 packages
│   ├── camera_control/          # V4L2/UVC camera config & launch (OBSBOT Meet 2 / UVC webcams)
│   ├── imu_control/             # BNO086 9-DOF IMU I2C config & launch wrapper (bno08x_driver)
│   ├── lidar_control/           # YDLIDAR G4 config & launch wrapper (ydlidar_ros2_driver)
│   ├── motor_control/           # Python DDSM Driver HAT (A) driver, diff-drive kinematics & odometry
│   ├── rover/                   # Master launch package (rover.launch.py) with per-subsystem toggles
│   ├── rover_description/       # URDF/Xacro model, TF tree, RViz2 & description launch files
│   ├── rover_localization/      # EKF (robot_localization) + optional RF2O LiDAR odometry fusion
│   └── rover_navigation/        # SLAM Toolbox mapping (slam_params.yaml) + Nav2 autonomous navigation
├── .gitignore                   # Ignores colcon build/install/log artifacts and OS/IDE files
├── libraries.md                 # Complete list of required system, ROS 2, and Python dependencies
├── README.md                    # Workspace documentation and step-by-step change log
└── rover_setup_checklist.txt    # Step-by-step on-hardware setup & bringup checklist for the rover
```

*(After building on Ubuntu 24.04, `colcon` will generate `build/`, `install/`, and `log/` directories at the workspace root.)*

---

## Hardware Architecture

| Component | Model / Hardware | Interface to Compute | Planned ROS 2 Role |
| :--- | :--- | :--- | :--- |
| **Onboard Compute** | Raspberry Pi 5 (Ubuntu 24.04 LTS) | — | Runs ROS 2 Jazzy nodes & drivers |
| **Motor Driver** | Waveshare ESP32 DDSM Driver HAT (A) | 40-pin GPIO UART (`/dev/ttyAMA0` @ 115200 baud, JSON) | Converts `/cmd_vel` to 4-wheel RPM & publishes wheel odometry |
| **Wheel Actuators** | 4× DDSM115 Direct-Drive Servo Hub Motors | Connected via ESP32 DDSM HAT | 4-wheel differential / skid-steer drive |
| **2D LiDAR** | YDLIDAR G4 | USB-Serial (230400 baud) | Publishes `/scan` (`sensor_msgs/msg/LaserScan`) |
| **IMU** | BNO086 9-DOF IMU | I2C (`/dev/i2c-1`, addr `0x4A`/`0x4B`) or SPI/UART | Publishes `/imu/data` (`sensor_msgs/msg/Imu`) |
| **Camera** | OBSBOT Meet 2 | USB UVC (`/dev/video*`) | Publishes `/image_raw` & `/camera_info` |

### Wheel Tread Direction (DDSM115 V-Grip Placement)
- **Electrically:** All 4 DDSM115 hub motors are identical; any motor can take any ID (`1–4`).
- **Mechanically (directional V-tread tires):**
  - Viewed from the **top** looking down onto the tire, the tip of the **`^` (V-chevron)** must point **forward** (toward the front of the rover); viewed straight from the **front**, the `V` points **down** toward the floor so dust/debris is pushed outward rather than trapped under the center.
  - If you have two mirrored tread types (2 Left-hand + 2 Right-hand grips), pair the two matching **Left** tires on **Front-Left (`ID 1`) & Rear-Left (`ID 3`)** and the two matching **Right** tires on **Front-Right (`ID 2`) & Rear-Right (`ID 4`)** so all 4 chevron tips point forward uniformly.

---

## Connections

Detailed physical wiring and interface mapping for every component on the Yellow Rover:

### 1. Power & Compute (`Raspberry Pi 5` ↔ `Waveshare DDSM Driver HAT (A)`)
- **Power Input to HAT:** Connect the main rover battery/DC supply (**12V–24V DC** for DDSM115; HAT accepts `9V–28V DC`) to the HAT's **XT60** or **DC5525** power jack.
- **40-Pin GPIO Connection:** Mount the **DDSM Driver HAT (A)** squarely onto the **Raspberry Pi 5 40-pin GPIO header** (recommend using a **40-pin stacking/pass-through header** or GPIO breakout adapter so I2C pins remain accessible for the BNO086 IMU).
  - **UART0 Pins:** Pi 5 **Pin 8 (GPIO14 / TXD0)** and **Pin 10 (GPIO15 / RXD0)** → `/dev/ttyAMA0` at **`115200` baud** (requires `dtoverlay=uart0-pi5` in `/boot/firmware/config.txt` and no serial login console in `cmdline.txt`).
  - **5V Pi Power:** The HAT's onboard 5V buck regulator can power the Raspberry Pi 5 through the 40-pin header (`Pins 2/4` 5V, `Pin 6/9/...` GND). *(Watch `vcgencmd get_throttled` once LiDAR + camera are plugged in; use a separate 5V/5A USB-C PD supply if undervoltage occurs under heavy load.)*
- **HAT UART Control Switch:** Set the physical switch on the DDSM Driver HAT (A) to the **`ESP32`** position so the Pi 5 communicates with the ESP32 JSON bridge over GPIO UART.

### 2. Wheel Actuators (`Waveshare DDSM Driver HAT (A)` ↔ `4× DDSM115 Hub Motors`)
Connect each DDSM115 motor to the HAT's **4-ch DDSM115** 4-pin ports (only connect **one motor at a time** when assigning IDs via `{"T":10011,"id":X}`):

| Wheel Position | Assigned Motor ID | URDF Joint Name | HAT Connector |
| :--- | :---: | :--- | :--- |
| **Front-Left (FL)** | `1` | `base_front_left_wheel_joint` | DDSM115 Channel 1 (4-pin: GND, RS485-A, RS485-B, Reserved) |
| **Front-Right (FR)** | `2` | `base_front_right_wheel_joint` | DDSM115 Channel 2 (4-pin: GND, RS485-A, RS485-B, Reserved) |
| **Rear-Left (RL)** | `3` | `base_rear_left_wheel_joint` | DDSM115 Channel 3 (4-pin: GND, RS485-A, RS485-B, Reserved) |
| **Rear-Right (RR)** | `4` | `base_rear_right_wheel_joint` | DDSM115 Channel 4 (4-pin: GND, RS485-A, RS485-B, Reserved) |

*(Note: Left and right motors are physically mirrored on the chassis, handled via `sign: 1` / `sign: -1` in `src/motor_control/config/motor_control.yaml`.)*

### 3. 2D LiDAR (`YDLIDAR G4` ↔ `Raspberry Pi 5`)
- **Connection:** YDLIDAR G4 → YDLIDAR USB-to-Serial adapter board → **Raspberry Pi 5 USB-A port** (USB 2.0 or 3.0).
- **Linux Device & Baud:** Appears as `/dev/ttyUSB0` (or persistent `/dev/ydlidar` after running `ydlidar_ros2_driver/startup/initenv.sh` udev script) at **`230400` baud**.
- **URDF Frame:** `lidar_link` (check physical `xyz` and yaw `rpy` in `rover_base.xacro`).

### 4. 9-DOF IMU (`BNO086` ↔ `Raspberry Pi 5` via I2C)
Because the DDSM Driver HAT sits on the 40-pin header, tap into the pass-through/stacking header pins (or a GPIO splitter) on the Raspberry Pi 5 (`dtparam=i2c_arm=on` in `/boot/firmware/config.txt`):

| BNO086 Pin | Raspberry Pi 5 40-Pin GPIO | Notes |
| :--- | :--- | :--- |
| **3V3 / VIN** | **Pin 1** (or Pin 17) — `3.3V` | Use `3.3V` logic power (do not feed 5V unless board specifies) |
| **GND** | **Pin 6** (or Pin 9 / any GND) | Common Ground |
| **SDA** | **Pin 3** (`GPIO2 / SDA1`) | Linux bus `/dev/i2c-1` |
| **SCL** | **Pin 5** (`GPIO3 / SCL1`) | Linux bus `/dev/i2c-1` |
| **PS0, PS1** | Left open / LOW | Selects **I2C mode** on BNO086 breakout |
| **ADR / SA0** | Default (`0x4A`) | Confirm address (`0x4A` or `0x4B`) with `i2cdetect -y 1` |

- **URDF Frame:** `imu_link` (align board silkscreen axes with ROS ENU: `+X` forward, `+Y` left, `+Z` up, or set `rpy` in `imu_joint`).

### 5. Camera (`OBSBOT Meet 2` ↔ `Raspberry Pi 5`)
- **Connection:** OBSBOT Meet 2 USB-C port → USB-C-to-USB-A cable → **Raspberry Pi 5 USB 3.0 (blue) port** (recommended for higher bandwidth/resolutions).
- **Linux Device:** Standard UVC/V4L2 video device (`/dev/video0`; verify with `v4l2-ctl --list-devices`).
- **URDF Frame:** `camera_link` → `camera_optical_frame` (`+Z` forward out the lens, `+X` right, `+Y` down).

---

## Planned Package Layout (`src/`)

As we build the workspace step by step, packages are organized under `src/`:

- `rover_description/` *(Ready)* — URDF/Xacro model (`rover.urdf.xacro`), TF tree (`base_footprint` → `base_link`, 4 wheels, `lidar_link`, `imu_link`, `camera_link`, `camera_optical_frame`), and launch/RViz2 configs
- `motor_control/` *(Ready)* — Python (`ament_python`) node bridging `/cmd_vel` to the ESP32 DDSM Driver HAT (A) + 4× DDSM115 motors, publishing `/odom`, `/tf`, and `/joint_states` (with `mock_hardware` support)
- `camera_control/` *(Ready)* — V4L2/UVC camera config (`camera_control.yaml`) and launch for OBSBOT Meet 2 / laptop UVC webcams
- `lidar_control/` *(Ready)* — YDLIDAR G4 config (`lidar_control.yaml`) and launch wrapper for `ydlidar_ros2_driver`
- `imu_control/` *(Ready)* — BNO086 9-DOF IMU config (`imu_control.yaml`) and launch wrapper for `bno08x_driver`
- `rover_localization/` *(Ready)* — `robot_localization` (`ekf_node`) + optional `rf2o_laser_odometry` fusing wheel `/odom`, `/imu/data`, and `/odom_rf2o` into `/odometry/filtered` & `odom → base_footprint`
- `rover_navigation/` *(Ready)* — `slam_toolbox` (`slam_params.yaml`), `nav2` (`nav2_params.yaml`), and `maps/` for 2D mapping and autonomous driving
- `rover/` *(Ready)* — Master launch package (`rover.launch.py`) starting all subsystems with individual enable/disable flags
- *(Optional later)* `rover_gazebo/` (Gazebo Harmonic test world)

---

## Prerequisites

See [libraries.md](./libraries.md) for the complete list of system packages, ROS 2 Jazzy installation steps, and dependencies required to build and run this workspace on Ubuntu 24.04.

---

## Build & Run (Ubuntu 24.04 / ROS 2 Jazzy)

1. **Source ROS 2 Jazzy:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ```

2. **Install package dependencies via `rosdep`:**
   ```bash
   cd ~/YELLOW_ROVER   # or path to this workspace
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. **Build the workspace:**
   ```bash
   colcon build --symlink-install
   ```

4. **Source the workspace overlay:**
   ```bash
   source install/setup.bash
   ```

5. **Visualize the URDF in RViz2 (Workstation):**
   ```bash
   ros2 launch rover_description display.launch.py
   ```
   *(On the headless Raspberry Pi 5, use `ros2 launch rover_description description.launch.py`.)*

6. **Run `motor_control`:**
   - **On the real rover (Raspberry Pi 5 over `/dev/ttyAMA0`):**
     ```bash
     ros2 launch motor_control motor_control.launch.py
     ```
   - **Offline test without hardware (`mock_hardware:=true`):**
     ```bash
     ros2 launch motor_control motor_control.launch.py mock_hardware:=true
     ```
     Then drive with keyboard teleop in another terminal:
     ```bash
     ros2 run teleop_twist_keyboard teleop_twist_keyboard
     ```

7. **Run `camera_control` (OBSBOT Meet 2 or laptop UVC webcam):**
   ```bash
   v4l2-ctl --list-devices   # verify /dev/video0
   ros2 launch camera_control camera_control.launch.py
   ```
   View the stream in RViz2 (`Image` / `Camera` display on `/camera/image_raw`) or `ros2 run rqt_image_view rqt_image_view`.

8. **Run `lidar_control` (YDLIDAR G4 on Raspberry Pi 5):**
   *(Requires `YDLidar-SDK` + `ydlidar_ros2_driver` installed; see [libraries.md](./libraries.md).)*
   ```bash
   ros2 launch lidar_control lidar_control.launch.py
   ```
   Verify `/scan` (`ros2 topic echo /scan --once`). In RViz2, set the LaserScan **Reliability Policy** to **Best Effort**.

9. **Run `imu_control` (BNO086 IMU on Raspberry Pi 5):**
   *(Requires `bno08x_driver` built in `src/` and I2C enabled; see [libraries.md](./libraries.md).)*
   ```bash
   i2cdetect -y 1            # verify BNO086 at 0x4a (or 0x4b)
   ros2 launch imu_control imu_control.launch.py
   ```
   Verify `/imu/data` (`ros2 topic echo /imu/data --once`).

10. **Run `rover_localization` (EKF + optional RF2O sensor fusion):**
    *(Launch `motor_control` with `publish_odom_tf:=false` so EKF owns `odom → base_footprint` TF.)*
    ```bash
    ros2 launch motor_control motor_control.launch.py publish_odom_tf:=false
    ros2 launch rover_localization localization.launch.py            # with RF2O enabled
    # Or without RF2O (wheels + IMU only):
    ros2 launch rover_localization localization.launch.py use_rf2o:=false
    ```
    Verify `/odometry/filtered` (`ros2 topic echo /odometry/filtered --once`).

11. **Run `rover_navigation` (SLAM mapping & Nav2 autonomous driving):**
    - **Build a 2D map (`slam_toolbox`):**
      ```bash
      ros2 launch rover_navigation slam.launch.py
      # Drive around with teleop, then save the map:
      ros2 run nav2_map_server map_saver_cli -f src/rover_navigation/maps/my_map
      ```
    - **Autonomous navigation (live SLAM mode or with a saved map):**
      ```bash
      ros2 launch rover_navigation navigation.launch.py
      # Or on a saved map:
      ros2 launch rover_navigation navigation.launch.py map:=$PWD/src/rover_navigation/maps/my_map.yaml
      ```

12. **Run the whole rover in one command (`rover`):**
    ```bash
    # Full autonomous SLAM + Nav2 + sensors + motors + EKF/RF2O (all enabled by default):
    ros2 launch rover rover.launch.py

    # Saved-map autonomous mode (disable live SLAM when supplying a saved map):
    ros2 launch rover rover.launch.py use_slam:=false map:=$PWD/src/rover_navigation/maps/my_map.yaml

    # Disable any part individually (e.g., offline mock motors, no SLAM/Nav2/sensors):
    ros2 launch rover rover.launch.py mock_hardware:=true use_slam:=false use_nav:=false use_camera:=false use_lidar:=false use_imu:=false use_ekf:=false
    ```

---

## Package Details

### 1. `rover_description` (`src/rover_description/`)

Defines the physical 3D structure, TF coordinate tree, and sensor mounting frames of the Yellow Rover.

- **Key Files:**
  - `urdf/rover.urdf.xacro` — Top-level entry point. Supports optional `use_gazebo:=false`, `use_ros2_control:=false`, and `rover_ns:=""` arguments so real-hardware runs stay free of simulation/mock tags.
  - `urdf/Properties.xacro` — Centralized material colors (`yellow`, `grey`, `dark_grey`, `blue`, `red`, `black`) and computed `box_inertia` / `cylinder_inertia` macros.
  - `urdf/rover_base.xacro` — Chassis (`base_footprint` → `base_link`), 4 continuous wheel joints (`base_front_left_wheel_joint`, `base_rear_left_wheel_joint`, `base_front_right_wheel_joint`, `base_rear_right_wheel_joint`), and sensor links (`lidar_link`, `imu_link`, `camera_link`, `camera_optical_frame`).
  - `urdf/gazebo_control.xacro` & `urdf/mobile_base.ros2_control.xacro` — Optional Gazebo Harmonic / `ros2_control` extensions (disabled by default on the real rover).
  - `launch/description.launch.py` — Runs `xacro` and `robot_state_publisher` headlessly (publishes `/robot_description` and `/tf_static`, and listens to `/joint_states`).
  - `launch/display.launch.py` + `rviz/view_rover.rviz` — Workstation preview launching `description.launch.py` + `joint_state_publisher_gui` + RViz2.
- **Current Prefilled URDF Dimensions (verify once rover arrives):**
  - `wheel_radius = 0.0435 m` (check against physical tire/DDSM115 outer radius)
  - `track_width = 0.182 m` (`base_width 0.137 m + wheel_length 0.045 m`)
  - `base_length = 0.323 m`, `base_height = 0.078 m`

---

### 2. `motor_control` (`src/motor_control/`)

Python (`ament_python`) differential-drive motor driver and odometry package for the **Waveshare ESP32 DDSM Driver HAT (A)** and **4× DDSM115** direct-drive hub motors.

- **What It Does:**
  1. **Serial JSON Bridge (`ddsm_hat_driver.py`):**
     - Connects to `/dev/ttyAMA0` at `115200` baud (Raspberry Pi 5 40-pin GPIO UART) using deferred port opening (`open_on_init=False`) and automatic reconnect recovery (`reconnect_interval_sec`), so missing or transient serial errors at startup or mid-run retry cleanly instead of crashing the node.
     - On startup, puts all 4 motors into **Speed Loop Mode** (`{"T":10012,"id":X,"mode":2}`) and enables the HAT's **hardware heartbeat watchdog** (`{"T":11001,"time":1000}` ms) so wheels stop automatically if the Pi crashes.
     - Sends target RPMs at `20 Hz` (`{"T":10010,"id":X,"cmd":RPM,"act":3}`), queries/parses JSON telemetry (`{"T":10032,"id":X}`), and commands `0 RPM` on shutdown or `/cmd_vel` timeout (`0.5 s`).
     - Provides `MockDdsmHatClient` when `mock_hardware: true` so the full ROS 2 pipeline (`/cmd_vel` → `/odom` + `/joint_states` + `/diagnostics`) can be tested offline without the HAT.
  2. **4-Wheel Differential-Drive Kinematics (`kinematics.py`):**
     - Subscribes to `/cmd_vel` (`geometry_msgs/msg/Twist`) and computes left/right wheel linear velocities:
       $$v_{\text{left}} = v_x - \omega_z \cdot \frac{\text{track\_width}}{2}, \qquad v_{\text{right}} = v_x + \omega_z \cdot \frac{\text{track\_width}}{2}$$
     - Converts $\text{m/s}$ to RPM using `wheel_radius`, scales both sides proportionally if peak RPM exceeds `max_rpm` (`115.0` rated), and applies per-wheel direction signs (`+1`/`-1`).
  3. **Odometry, TF, Joint States & Diagnostics (`motor_control_node.py`):**
     - Averages measured Front + Rear RPM per side, computes actual $(v_x, \omega_z)$, and advances 2D pose via midpoint integration.
     - Publishes **`/odom`** (`nav_msgs/msg/Odometry`, `odom` → `base_footprint`), **`/tf`** (`odom → base_footprint`, toggleable via `publish_odom_tf` for future EKF fusion), **`/joint_states`** (`sensor_msgs/msg/JointState`) for all 4 URDF wheel joints, and **`/diagnostics`** (`diagnostic_msgs/msg/DiagnosticArray` reporting serial status, RPM, temperature, current, and motor faults).
- **Configured Parameters (`config/motor_control.yaml` — single source of truth):**
  All runtime parameters live exclusively in `config/motor_control.yaml` (no hardcoded defaults inside Python code):
  - **Mode & Serial:** `mock_hardware` (`false` on Pi 5, `true` for offline simulation), `serial_port` (`/dev/ttyAMA0`), `baudrate` (`115200`), `serial_timeout` (`0.03`), `reconnect_interval_sec` (`1.0`)
  - **Motor IDs & Polarity:** Front-Left = `1` (`sign: 1`), Front-Right = `2` (`sign: -1`), Rear-Left = `3` (`sign: 1`), Rear-Right = `4` (`sign: -1`)
  - **Dimensions & Limits:** `wheel_radius` (`0.0435`), `track_width` (`0.182`), `max_rpm` (`115.0`), `angular_scale` (`1.0`)
  - **Topics, Frames & Diagnostics:** `cmd_vel_topic` (`/cmd_vel`), `use_stamped_cmd_vel` (`false` for `Twist`, `true` for `TwistStamped`), `odom_topic` (`/odom`), `joint_states_topic` (`/joint_states`), `diagnostics_topic` (`/diagnostics`), `diagnostics_period_sec` (`1.0`), `warn_temperature_c` (`70.0`), `odom_frame` (`odom`), `base_frame` (`base_footprint`), `publish_odom_tf` (`true`), and 6-DOF pose/twist diagonal covariances
- **ROS 2 Interfaces:**
  - **Subscribes:** `/cmd_vel` (`geometry_msgs/msg/Twist` or `TwistStamped` via `use_stamped_cmd_vel`)
  - **Publishes:** `/odom` (`nav_msgs/msg/Odometry`), `/joint_states` (`sensor_msgs/msg/JointState`), `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`), `/tf` (`odom → base_footprint`, optional)

---

### 3. `camera_control` (`src/camera_control/`)

V4L2/UVC camera configuration and launch package (`ament_cmake`) wrapping ROS 2's `v4l2_camera` driver. Because both standard laptop webcams and the **OBSBOT Meet 2** use Linux V4L2/UVC (`/dev/video*`), the exact same package works for testing on an Ubuntu 24 laptop and running on the Raspberry Pi 5.

- **What It Does:**
  1. Launches `v4l2_camera_node` inside the `camera` namespace (`camera_ns` launch arg, default `"camera"`).
  2. Loads all camera settings strictly from `config/camera_control.yaml` (`video_device`, `camera_frame_id`, `image_size`, `pixel_format`, `output_encoding`, `time_per_frame`, `camera_info_url`).
  3. Tags outgoing images with `camera_optical_frame` to match `src/rover_description/urdf/rover_base.xacro`, and exposes compressed image transport (`/camera/image_raw/compressed`) via `image_transport_plugins`.
- **ROS 2 Interfaces:**
  - **Publishes:** `/camera/image_raw` (`sensor_msgs/msg/Image`), `/camera/image_raw/compressed` (`sensor_msgs/msg/CompressedImage`), `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`)
  - **Service:** `/camera/set_camera_info` (`sensor_msgs/srv/SetCameraInfo`)

---

### 4. `lidar_control` (`src/lidar_control/`)

Configuration and launch wrapper package (`ament_cmake`) for the **YDLIDAR G4** 2D triangulation laser scanner using `ydlidar_ros2_driver`.

- **What It Does:**
  1. Launches `ydlidar_ros2_driver_node` as a standard ROS 2 `Node` (not a `LifecycleNode`, matching upstream `ydlidar_ros2_driver`).
  2. Loads all YDLIDAR G4 parameters strictly from `config/lidar_control.yaml`:
     - **Port & Frame:** `port: "/dev/ydlidar"` (udev symlink, or `/dev/ttyUSB0`), `frame_id: "lidar_link"` (matching `rover_base.xacro`).
     - **G4 Hardware Profile:** `baudrate: 230400`, `lidar_type: 1` (`TYPE_TRIANGLE`), `device_type: 0`, `sample_rate: 9`, `isSingleChannel: false`.
     - **Scan Limits:** `-180°` to `+180°`, `range_min: 0.12 m`, `range_max: 16.0 m`, `frequency: 10.0 Hz`, `fixed_resolution: true`, `auto_reconnect: true`.
- **ROS 2 Interfaces:**
  - **Publishes:** `/scan` (`sensor_msgs/msg/LaserScan`, Best Effort QoS)

---

### 5. `imu_control` (`src/imu_control/`)

Configuration and launch wrapper package (`ament_cmake`) for the **BNO086 9-DOF IMU** over I2C using `bno08x_driver` (`bnbhat/bno08x-ros2-driver`).

- **What It Does:**
  1. Launches `bno08x_driver` and remaps its default `imu` and `magnetic_field` topics to `/imu/data` and `/imu/mag` so real hardware matches `gazebo_control.xacro` and standard EKF/navigation conventions.
  2. Loads all BNO086 settings strictly from `config/imu_control.yaml`:
     - **Frame & Bus:** `frame_id: "imu_link"` (matching `rover_base.xacro`), `i2c.enabled: true`, `i2c.device: "/dev/i2c-1"`, `i2c.address: "0x4A"`.
     - **Publish Rates:** `publish.imu.enabled: true` at `100 Hz`, `publish.magnetic_field.enabled: true` at `100 Hz`.
- **ROS 2 Interfaces:**
  - **Publishes:** `/imu/data` (`sensor_msgs/msg/Imu`), `/imu/mag` (`sensor_msgs/msg/MagneticField`)

---

### 6. `rover_localization` (`src/rover_localization/`)

Real-time 2D sensor-fusion package (`ament_cmake`) combining **`robot_localization` (`ekf_node`)** and optional **`rf2o_laser_odometry`**.

- **What It Does:**
  1. **LiDAR Odometry (`config/rf2o.yaml`, optional via `use_rf2o:=true`):**
     - Runs `rf2o_laser_odometry_node` on YDLIDAR G4 `/scan` (`10 Hz`) to publish slip-free `/odom_rf2o` (`publish_tf: false` so it never conflicts with EKF).
  2. **Extended Kalman Filter (`config/ekf.yaml`):**
     - Runs `ekf_node` (`30 Hz`, `two_d_mode: true`) fusing:
       - `odom0` (`/odom` from `motor_control`) → linear forward speed `VX`
       - `odom1` (`/odom_rf2o` from RF2O, when running) → planar velocities `VX`, `VY`, `V_yaw`
       - `imu0` (`/imu/data` from `imu_control` / Gazebo) → relative `yaw` and `V_yaw`
     - Publishes `/odometry/filtered` and broadcasts the fused **`odom → base_footprint`** TF.
- **Launch Arguments (`launch/localization.launch.py`):**
  - `use_sim_time` (`false` on real rover, `true` in Gazebo)
  - `use_rf2o` (`true` by default; set `false` outdoors or when testing wheels + IMU only)
- **ROS 2 Interfaces:**
  - **Subscribes:** `/odom` (`nav_msgs/msg/Odometry`), `/imu/data` (`sensor_msgs/msg/Imu`), `/scan` (`sensor_msgs/msg/LaserScan`, via RF2O)
  - **Publishes:** `/odom_rf2o` (`nav_msgs/msg/Odometry`), `/odometry/filtered` (`nav_msgs/msg/Odometry`), `/tf` (`odom → base_footprint`)

---

### 7. `rover_navigation` (`src/rover_navigation/`)

2D SLAM mapping and autonomous navigation package (`ament_cmake`) configured for the Yellow Rover using **`slam_toolbox`** and **`nav2`**.

- **What It Does:**
  1. **2D SLAM Mapping (`config/slam_params.yaml` + `launch/slam.launch.py`):**
     - Runs `slam_toolbox`'s `online_async_launch.py` on `/scan` (`0.12–16.0 m` YDLIDAR G4) and EKF `odom → base_footprint` to build `/map` (`0.05 m` resolution) and broadcast `map → odom` loop closures.
  2. **Autonomous Navigation (`config/nav2_params.yaml` + `launch/navigation.launch.py`):**
     - Runs Nav2 (`MPPIController` with `DiffDrive` motion model, `NavfnPlanner`, `collision_monitor`, `velocity_smoother`, `behavior_server`, and `amcl` when a saved `map` is provided).
     - Uses Yellow Rover's footprint (`~0.36 × 0.26 m` padded around `0.323 × 0.227 m`), `base_footprint`, `/odometry/filtered`, `/scan`, Pi-5-tuned MPPI rollouts (`batch_size: 1000`, `time_steps: 40`, `model_dt: 0.05`), and `enable_stamped_cmd_vel: false` consistently across `controller_server`, `behavior_server`, `velocity_smoother`, and `collision_monitor` to match `motor_control.yaml`.
  3. **Map Storage (`maps/`):**
     - Dedicated folder inside the package for saving mapped floorplans (`<name>.yaml` + `<name>.pgm`).
- **ROS 2 Interfaces:**
  - **Subscribes:** `/scan` (`sensor_msgs/msg/LaserScan`), `/odometry/filtered` (`nav_msgs/msg/Odometry`)
  - **Publishes:** `/map` (`nav_msgs/msg/OccupancyGrid`), `/tf` (`map → odom`), `/plan` (`nav_msgs/msg/Path`), `/cmd_vel` (`geometry_msgs/msg/Twist`)

---

### 8. `rover` (`src/rover/`)

Top-level master launch package (`ament_cmake`) that starts the entire Yellow Rover stack from a single command (`ros2 launch rover rover.launch.py`) with individual toggles for every subsystem.

- **What It Does:**
  1. Conditionally includes any combination of `rover_description`, `motor_control`, `lidar_control`, `imu_control`, `camera_control`, `rover_localization`, and `rover_navigation` (`slam.launch.py` / `navigation.launch.py`).
  2. Automatically prevents TF and topic clashes:
     - Sets `motor_control`'s `publish_odom_tf` to `false` whenever `use_ekf:=true` (and `true` if `use_ekf:=false`).
     - Skips live `slam_toolbox` automatically whenever a saved `map` YAML is provided (so AMCL owns `map → odom`).
     - Remaps Nav2's `/odometry/filtered` → `/odom` automatically if `use_ekf:=false`.
  3. Provides `config/modes.yaml` as the single source of truth for every flag's `default` value and one-line `description`, shared by both `rover.launch.py` and the `modes` helper CLI (`scripts/modes`, installed to `PATH` and `ros2 run rover modes`).
- **Launch Arguments (`config/modes.yaml`):**
  - `use_description:=true`, `use_motors:=true`, `mock_hardware:=false`
  - `use_lidar:=true`, `use_imu:=true`, `use_camera:=true`
  - `use_ekf:=true`, `use_rf2o:=true`
  - `use_slam:=true`, `use_nav:=true`, `map:=""`, `use_sim_time:=false`

---

## Progress & Change Log

| Step | Summary | Details |
| :--- | :--- | :--- |
| **Step 1** | **Workspace Initialization** | Created the ROS 2 Jazzy `colcon` workspace skeleton (`src/`, `.gitignore`, `README.md`, `libraries.md`) targeting Ubuntu 24.04 LTS. |
| **Step 2** | **Hardware Specification & Stack Plan** | Documented rover hardware (Raspberry Pi 5, ESP32 DDSM HAT + 4× DDSM115 motors, YDLIDAR G4, BNO086 IMU, OBSBOT Meet 2 camera), planned package layout, and hardware driver dependencies in `README.md` and `libraries.md`. |
| **Step 3** | **On-Hardware Setup Checklist** | Added `rover_setup_checklist.txt` covering HAT firmware/switch check, solo DDSM115 ID assignment (`1–4`), RPi 5 40-pin GPIO UART (`/dev/ttyAMA0`) & I2C setup on Ubuntu 24.04, serial verification, dimension measurements, and sensor checks. Updated `README.md` and `libraries.md` for DDSM Driver HAT (A) GPIO UART and `motor_control` package naming. |
| **Step 4** | **`rover_description` Package & URDF Updates** | Created `src/rover_description/` (`package.xml`, `CMakeLists.txt`, `launch/`, `rviz/`), moved and updated the URDF/Xacro files (`rover.urdf.xacro`, `Properties.xacro`, `rover_base.xacro`, `gazebo_control.xacro`, `mobile_base.ros2_control.xacro`): gated Gazebo/mock `ros2_control` behind optional args (`use_gazebo:=false`, `use_ros2_control:=false`), added `camera_optical_frame`, centralized materials & computed inertia macros, and aligned sensor configs to YDLIDAR G4, BNO086 IMU, and OBSBOT Meet 2. |
| **Step 5** | **`motor_control` Package (Python) & Detailed Docs** | Created `src/motor_control/` (`ament_python`) with `ddsm_hat_driver.py` (Waveshare ESP32 JSON UART + `MockDdsmHatClient`), `kinematics.py` (4WD differential-drive kinematics & midpoint odometry), `motor_control_node.py` (`/cmd_vel` → `/odom`, `/tf`, `/joint_states`), `config/motor_control.yaml` (custom IDs FL=1, FR=2, RL=3, RR=4 and prefilled URDF dimensions), `launch/motor_control.launch.py`, and unit tests. Expanded `README.md` with detailed package architecture, updated `libraries.md` and `rover_setup_checklist.txt`. |
| **Step 6** | **YAML-Only Parameterization for `motor_control`** | Moved all remaining hardcoded values (topic names, serial defaults, odometry covariance diagonals) exclusively into `config/motor_control.yaml`, enforced typed parameter declarations without Python fallback values in `motor_control_node.py`, and updated `motor_control.launch.py` so YAML edits apply directly without being overwritten by launch defaults. |
| **Step 7** | **Jazzy Modernization (`ros2-apt-source`, `bno08x_driver`, `TwistStamped`)** | Updated `libraries.md` to the official `ros2-apt-source` repository setup for Ubuntu 24.04 and standardized BNO086 on native `bno08x_driver`. Added `use_stamped_cmd_vel` toggle in `motor_control.yaml` and `motor_control_node.py` to support both `Twist` and ROS 2 Jazzy `TwistStamped`. |
| **Step 8** | **`camera_control` Package (UVC / OBSBOT Meet 2)** | Created standalone `src/camera_control/` (`ament_cmake`) package with YAML-only config (`config/camera_control.yaml` using `camera_optical_frame`, `/dev/video0`, `640x480 YUYV @ 30fps`) and `launch/camera_control.launch.py` wrapping `v4l2_camera_node`. Updated `README.md` and `libraries.md` (and updated planned sensor layout to separate packages). |
| **Step 9** | **`lidar_control` Package (YDLIDAR G4)** | Created standalone `src/lidar_control/` (`ament_cmake`) package with YAML-only config (`config/lidar_control.yaml`: `lidar_link`, `baudrate: 230400`, `lidar_type: 1` (`TYPE_TRIANGLE`), `sample_rate: 9`, `0.12–16.0 m`, `10 Hz`) and `launch/lidar_control.launch.py` launching `ydlidar_ros2_driver_node` as a standard ROS 2 `Node`. Updated `README.md` and `libraries.md`. |
| **Step 10** | **`imu_control` Package (BNO086 9-DOF IMU)** | Created standalone `src/imu_control/` (`ament_cmake`) package with YAML-only config (`config/imu_control.yaml`: `imu_link`, `/dev/i2c-1`, `0x4A`, `100 Hz` IMU + magnetometer) and `launch/imu_control.launch.py` wrapping `bno08x_driver` with remaps to `/imu/data` and `/imu/mag`. Updated `README.md` and `libraries.md`. |
| **Step 11** | **`rover_localization` Package (EKF + RF2O)** | Created `src/rover_localization/` (`ament_cmake`) with YAML-only configs (`config/ekf.yaml` fusing `/odom` `VX` + `/odom_rf2o` `VX/VY/V_yaw` + `/imu/data` `yaw/V_yaw` in `two_d_mode`, and `config/rf2o.yaml` with `publish_tf: false`) and `launch/localization.launch.py` (`use_rf2o`, `use_sim_time`). Updated `README.md` and `libraries.md`. |
| **Step 12** | **`rover_navigation` Package (SLAM + Nav2)** | Created `src/rover_navigation/` (`ament_cmake`) with `config/slam_params.yaml` (`slam_toolbox` for YDLIDAR G4 + `base_footprint`), `config/nav2_params.yaml` (ROS 2 Jazzy Nav2 with `RegulatedPurePursuitController`, `collision_monitor`, `docking_server`, Yellow Rover footprint, and `enable_stamped_cmd_vel: false`), `maps/`, and `launch/slam.launch.py` + `launch/navigation.launch.py`. Updated `README.md` and `libraries.md`. |
| **Step 13** | **`rover` Master Launch Package** | Created `src/rover/` (`ament_cmake`) with `launch/rover.launch.py` to launch all rover subsystems in one command with individual on/off flags (`use_description`, `use_motors`, `mock_hardware`, `use_lidar`, `use_imu`, `use_camera`, `use_ekf`, `use_rf2o`, `use_slam`, `use_nav`, `map`, `use_sim_time`) and automatic `publish_odom_tf` coordination. Updated `README.md` and `libraries.md`. |
| **Step 14** | **Default SLAM & Nav2 Enabled in `rover`** | Updated `use_slam` and `use_nav` defaults to `'true'` in `src/rover/launch/rover.launch.py` and updated `README.md` and `libraries.md`. |
| **Step 15** | **Added `Commands` Cheat Sheet to `README.md`** | Added a dedicated `Commands` section at the end of `README.md` documenting build/source, master `rover` launches, per-package tests, and teleop/inspection/map-saving commands with descriptions. |
| **Step 16** | **Added `modes` 1-Word Helper CLI** | Added `src/rover/scripts/modes` (installed to both `bin/modes` and `lib/rover/modes`) to print all `rover.launch.py` flags, current defaults, and one-line use cases by typing `modes` (or `ros2 run rover modes`). Updated `README.md` and `libraries.md`. |
| **Step 17** | **YAML-Driven Modes Config (`config/modes.yaml`)** | Moved all launch mode defaults and descriptions into `src/rover/config/modes.yaml` as the single source of truth read by both `rover.launch.py` and `scripts/modes`. Updated `CMakeLists.txt`, `package.xml`, `README.md`, and `libraries.md`. |
| **Step 18** | **Master Launch Guards (`map` & `use_ekf` Safety)** | Updated `src/rover/launch/rover.launch.py` to automatically skip live SLAM when a saved `map` is provided and remap Nav2 `/odometry/filtered` → `/odom` when `use_ekf:=false`. Updated `README.md` and `libraries.md`. |
| **Step 19** | **`motor_control` Serial Recovery & `/diagnostics`** | Added `DdsmSerialError` + automatic throttled serial reconnection (`reconnect_interval_sec`) and standard `/diagnostics` (`diagnostic_msgs/DiagnosticArray`) telemetry publishing in `motor_control`. Updated `package.xml`, `motor_control.yaml`, unit tests, `README.md`, and `libraries.md`. |
| **Step 20** | **Added Detailed `Connections` Section to `README.md`** | Documented full hardware wiring, GPIO pinouts, power/switch settings, RS485 motor channels, USB mappings, and BNO086 I2C connections in `README.md`. |
| **Step 21** | **Documented DDSM115 V-Grip Tire Placement** | Added directional V-tread mounting guidelines under `Hardware Architecture` in `README.md` and updated `libraries.md`. |
| **Step 22** | **Fixed Serial Startup Retry & Nav2 `collision_monitor` Command Type** | Added `open_on_init=False` in `SerialDdsmHatClient` and moved initial port open inside the `try/except DdsmSerialError` reconnect guard in `motor_control_node.py` (with unit test coverage), and added `enable_stamped_cmd_vel: false` to `collision_monitor` in `src/rover_navigation/config/nav2_params.yaml`. Updated `README.md` and `libraries.md`. |
| **Step 23** | **Switched Nav2 Controller to MPPI (`DiffDrive`)** | Replaced `RegulatedPurePursuitController` with `nav2_mppi_controller::MPPIController` (`DiffDrive` motion model, `batch_size: 1000`, `time_steps: 40`, `model_dt: 0.05`, velocity/accel bounds matched to `velocity_smoother`, and footprint-aware `CostCritic`) in `src/rover_navigation/config/nav2_params.yaml`. Updated `README.md` and `libraries.md`. |
| **Step 24** | **Completed End-to-End `rover_setup_checklist.txt`** | Extended `rover_setup_checklist.txt` with **Steps 9–12** covering Pi source-driver cloning (`ydlidar_ros2_driver`, `bno08x_driver`), config & URDF measurement updates, ordered subsystem verification, SLAM map saving, and autonomous MPPI launch. Updated `README.md` and `libraries.md`. |

---

## Commands

### 1. Build & Source (Run After Pulling or Editing)

- **Navigate to workspace and load ROS 2 Jazzy:**
  ```bash
  cd ~/YELLOW_ROVER
  source /opt/ros/jazzy/setup.bash
  ```
  Enters the workspace root and exposes ROS 2 Jazzy core tools (`ros2`, `colcon`, `rosdep`).

- **Install dependencies on Raspberry Pi 5** *(when `ydlidar_ros2_driver` and `bno08x_driver` are cloned in `src/`)*:
  ```bash
  rosdep install --from-paths src --ignore-src -r -y
  ```
  Automatically resolves and installs all missing ROS/system dependencies declared in every `package.xml`.

- **Install dependencies on Ubuntu 24 dev laptop** *(without Pi-only sensor drivers cloned)*:
  ```bash
  rosdep install --from-paths src --ignore-src -r -y --skip-keys "ydlidar_ros2_driver bno08x_driver"
  ```
  Installs all workspace dependencies while skipping the two source-built Raspberry Pi sensor driver packages.

- **Build all packages and source the workspace overlay:**
  ```bash
  colcon build --symlink-install
  source install/setup.bash
  ```
  Compiles the workspace (Python and YAML edits apply immediately thanks to `--symlink-install`) and registers all packages in your current terminal.

---

### 2. Master One-Command Launch (`rover`)

- **List all launch modes, defaults, and one-line use cases (`modes`):**
  ```bash
  modes
  # Or via ros2 run:
  ros2 run rover modes
  ```
  Prints a quick table of all `rover.launch.py` toggles and their current defaults so you can see which flags to disable before launching.

- **Full autonomous rover** *(URDF + motors + LiDAR + IMU + camera + EKF/RF2O + SLAM + Nav2 — all on by default)*:
  ```bash
  ros2 launch rover rover.launch.py
  ```
  Starts the complete Yellow Rover stack in one command, automatically handing `odom → base_footprint` TF to EKF.

- **Autonomous driving on a saved map:**
  ```bash
  ros2 launch rover rover.launch.py use_slam:=false map:=$PWD/src/rover_navigation/maps/my_map.yaml
  ```
  Disables live SLAM mapping and starts Nav2 + AMCL localized against your saved `.yaml`/`.pgm` map.

- **Manual driving + sensors + EKF only** *(no SLAM or Nav2)*:
  ```bash
  ros2 launch rover rover.launch.py use_slam:=false use_nav:=false
  ```
  Starts the URDF, motor controller, sensors, and EKF fusion so you can drive manually or record data without mapping/autonomous planning.

- **Disable specific subsystems on the fly** *(example: disable camera and RF2O)*:
  ```bash
  ros2 launch rover rover.launch.py use_camera:=false use_rf2o:=false
  ```
  Turns off any unwanted nodes individually (`use_description`, `use_motors`, `use_lidar`, `use_imu`, `use_camera`, `use_ekf`, `use_rf2o`, `use_slam`, `use_nav`).

- **Offline test on Ubuntu 24 laptop without physical rover hardware:**
  ```bash
  ros2 launch rover rover.launch.py mock_hardware:=true use_lidar:=false use_imu:=false use_camera:=false use_ekf:=false use_slam:=false use_nav:=false
  ```
  Runs `rover_description` + `motor_control` in mock mode so you can test `/cmd_vel` → `/odom` + `/joint_states` without any hardware attached.

---

### 3. Test Each Package Individually

- **URDF 3D preview with interactive wheel sliders:**
  ```bash
  ros2 launch rover_description display.launch.py
  ```
  Launches `robot_state_publisher`, `joint_state_publisher_gui`, and RViz2 to inspect the 3D model, TF frames, and wheel rotations offline.

- **Motor controller only** *(offline mock mode, or `mock_hardware:=false` on Pi 5)*:
  ```bash
  ros2 launch motor_control motor_control.launch.py mock_hardware:=true
  ```
  Starts only `motor_control_node` to test differential-drive kinematics, `/odom`, `/joint_states`, and DDSM HAT serial JSON commands.

- **Camera only** *(works with your laptop webcam today or OBSBOT Meet 2 on Pi 5)*:
  ```bash
  ros2 launch camera_control camera_control.launch.py
  ```
  Starts `v4l2_camera_node` publishing `/camera/image_raw`, `/camera/image_raw/compressed`, and `/camera/camera_info` in `camera_optical_frame`.

- **2D LiDAR only** *(YDLIDAR G4 on Pi 5)*:
  ```bash
  ros2 launch lidar_control lidar_control.launch.py
  ```
  Starts `ydlidar_ros2_driver_node` publishing 360° `/scan` messages in `lidar_link`.

- **IMU only** *(BNO086 on Pi 5)*:
  ```bash
  ros2 launch imu_control imu_control.launch.py
  ```
  Starts `bno08x_driver` over `/dev/i2c-1` publishing `/imu/data` and `/imu/mag` in `imu_link`.

- **Sensor fusion only** *(EKF + RF2O)*:
  ```bash
  ros2 launch rover_localization localization.launch.py
  ```
  Starts `rf2o_laser_odometry_node` and `ekf_node` to fuse `/odom`, `/odom_rf2o`, and `/imu/data` into `/odometry/filtered` and `odom → base_footprint`.

- **SLAM mapping only:**
  ```bash
  ros2 launch rover_navigation slam.launch.py
  ```
  Starts `slam_toolbox` (`config/slam_params.yaml`) to build a 2D `/map` from `/scan` and EKF odometry.

- **Nav2 autonomous navigation only:**
  ```bash
  ros2 launch rover_navigation navigation.launch.py
  ```
  Starts the Nav2 planners, controllers, costmaps, and collision monitor (`config/nav2_params.yaml`) for autonomous goal navigation.

---

### 4. Driving, Viewing, Saving Maps & Inspection (Laptop / Debug Terminals)

*(Ensure both the Raspberry Pi 5 and your Ubuntu 24 laptop share the same `ROS_DOMAIN_ID`, e.g., `export ROS_DOMAIN_ID=0`.)*

- **Drive manually with your keyboard:**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
  Publishes `geometry_msgs/msg/Twist` commands on `/cmd_vel` using keyboard keys (`i`, `j`, `l`, `,`, `k`).

- **Open RViz2 manually:**
  ```bash
  rviz2
  ```
  Opens the ROS 2 3D visualizer (remember to set `Fixed Frame` to `odom` or `map`, and set LaserScan `Reliability Policy` to `Best Effort` for `/scan`).

- **View the live camera stream:**
  ```bash
  ros2 run rqt_image_view rqt_image_view
  ```
  Opens a lightweight window to preview `/camera/image_raw` or `/camera/image_raw/compressed`.

- **Save a mapped room to disk:**
  ```bash
  ros2 run nav2_map_server map_saver_cli -f ~/YELLOW_ROVER/src/rover_navigation/maps/my_map
  ```
  Saves the current `/map` topic into `my_map.yaml` and `my_map.pgm` inside `src/rover_navigation/maps/`.

- **Inspect live ROS 2 topics:**
  ```bash
  ros2 topic list
  ros2 topic echo /odometry/filtered --once
  ros2 topic echo /scan --once
  ros2 topic echo /imu/data --once
  ```
  Lists active topics and prints one sample message from fused odometry, LiDAR, or IMU to verify data flow.

- **Run `motor_control` unit tests:**
  ```bash
  colcon test --packages-select motor_control --event-handlers console_direct+
  ```
  Executes the Python unit tests covering kinematics, RPM clamping, odometry integration, mock driver, and JSON feedback parsing.
