# AMR Workspace — Ubuntu 26 / ROS 2 Lyrical

Complete single-command guide for **mapping**, **autonomous navigation**, **PS5 DualSense Bluetooth teleop**, **MPU6050 IMU calibration**, and **LiDAR pillar filtering** on `ar08-pi`.

---

## Quick Commands (Single Command Each)

> `~/.bashrc` already sources `/opt/ros/lyrical/setup.bash` and `~/amr_ws/install/setup.bash`.

### 1. Map a New Room (Bringup + LiDAR Filter + PS5 Teleop + SLAM + RViz2)
```bash
ros2 launch amr_nav mapping.launch.py
```
- Drive slowly around the room holding **L1 + Left Stick** (hold **R1** too for turbo).
- Close a loop back near your starting spot so `slam_toolbox` snaps the walls cleanly.
- Optional flags: `use_rviz:=false` (headless SSH), `use_teleop:=false`.

### 2. Save the Map (While Mapping Is Still Running)
Open a **second terminal** and replace `my_room` with your map name:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_nav/maps/my_room
```
Register any newly added map file in `install/` once so `amr_nav` sees it:
```bash
cd ~/amr_ws && colcon build --symlink-install --packages-select amr_nav --allow-overriding amr_nav
```
Then press **`Ctrl+C`** in the mapping terminal before starting navigation.

### 3. Run Autonomous Navigation (Bringup + LiDAR Filter + PS5 Teleop + Nav2 + RViz2)
Default map (`cabin1.yaml`):
```bash
ros2 launch amr_nav navigation.launch.py
```
Or pass a specific map:
```bash
ros2 launch amr_nav navigation.launch.py map:=$HOME/amr_ws/src/amr_nav/maps/my_room.yaml
```
In RViz2:
1. Click **2D Pose Estimate** and drag to match the robot's real position & heading.
2. Click **Nav2 Goal** and drag where you want the robot to go.

> **Teleop safety note:** PS5 teleop runs in parallel on `/cmd_vel`. Cancel or pause an active Nav2 goal in RViz2 before driving manually (for strict automatic priority override, install `ros-lyrical-twist-mux`).

Optional flags: `use_rviz:=false`, `use_teleop:=false`, `launch_bringup:=false`.

---

## Workspace Layout

| Package / Path | Purpose |
|---|---|
| `src/amr_nav/` | Main launch files (`mapping.launch.py`, `navigation.launch.py`, `ps5_teleop.launch.py`), configs (`nav2_params.yaml`, `ps5_teleop.yaml`), and saved maps (`cabin1`, `roomtest`). |
| `src/amr_base/` | `base_node` (ESP32 serial driver, odometry, TF, `/imu/data`, `calibrate_imu` service) and `scan_filter` (filters the 4 chassis pillars from `/scan_raw` → `/scan`). |
| `src/amr_assembly_description/` | URDF (`amr_assembly_description.urdf`), meshes, RViz configs (`mapping.rviz`, `amr_assembly_description.rviz`, `display.rviz`), SLAM config (`mapper_params_online_async.yaml`), and `bringup.launch.py`. |
| `src/sllidar_ros2/` | RPLiDAR A1 ROS 2 driver (patched `CMakeLists.txt` for ROS 2 Lyrical / CMake 4.x). |
| `~/firmware/amr_base/amr_base.ino` | ESP32 firmware: 40 kHz steppers + PCNT encoders + MPU6050 IMU (`SDA=GPIO 21`, `SCL=GPIO 22`, `0x68`) + NVS calibration. |

USB symlinks are configured in `/etc/udev/rules.d/99-amr-usb.rules`:
- `/dev/rplidar` → CP2102 serial `RPLIDAR01`
- `/dev/esp32` → CP2102 serial `0001`

---

## Data Pipeline

```text
RPLiDAR A1 (/dev/rplidar)
  └─ sllidar_node ──(/scan_raw)──► scan_filter (min_range=0.35 m -> NaN) ──(/scan)──► SLAM / AMCL / Costmaps / Collision Monitor

ESP32 (/dev/esp32)
  └─ amr_base/base_node
       ├── publishes /odom, /joint_states, TF (odom -> base_footprint)
       ├── publishes /imu/data (50 Hz, calibrated MPU6050 in imu_link)
       └── subscribes /cmd_vel (geometry_msgs/msg/Twist, unstamped)

PS5 DualSense (Bluetooth -> /dev/input/event5)
  └─ joy_node ──(/joy)──► teleop_twist_joy_node ──(/cmd_vel)──► amr_base
```

*(In ROS 2 Lyrical, Nav2 defaults `enable_stamped_cmd_vel` to `true`; `nav2_params.yaml` sets `enable_stamped_cmd_vel: false` across all velocity nodes so Nav2 matches `amr_base` and `teleop_twist_joy`.)*

---

## Key Tuned Settings

- **Drive direction (`src/amr_base/amr_base/base_node.py`):**
  `swap_wheels:=true`, `invert_left:=true`, `invert_right:=true` (fixes forward/backward while keeping left/right CCW/CW turns correct for both teleop and Nav2).
- **LiDAR pillar filter (`src/amr_base/amr_base/scan_filter.py`):**
  Default `min_range: 0.35 m` replaces all 4 pillar returns (`0.217–0.317 m`) with `NaN` (neither marks obstacles nor erases walls behind them) — works even if the LiDAR zero-angle shifts.
- **Nav2 inflation & dynamic obstacle avoidance (`src/amr_nav/config/nav2_params.yaml`):**
  - `inflation_radius: 0.37` *(minimum valid value above padded circumscribed radius `0.361 m`)*
  - `cost_scaling_factor: 10.0` *(sharp drop-off so doorways stay open)*
  - `local_costmap`: `obstacle_layer`, `4×4 m` rolling window, `10 Hz`, `4.5 m` obstacle range
  - `global_costmap`: `3 Hz` update, `5.0 m` obstacle range
  - `MPPIController`: `batch_size: 600`, `CostCritic: 6.0`, `PathAlignCritic: 10.0`, `consider_footprint: true`
  - `collision_monitor`: `FootprintApproach` `time_before_collision: 0.6 s`
- **PS5 controls (`src/amr_nav/config/ps5_teleop.yaml`):**
  - Hold **L1** (`buttons[4]`) + **Left Stick** to drive (Up = Forward, Left = Turn Left).
  - Hold **L1 + R1** (`buttons[5]`) for turbo (`0.45 m/s`, `1.0 rad/s`).

---

## Hardware Calibration & Utilities

### Recalibrate MPU6050 IMU (Robot Flat & Still)
With bringup/mapping/navigation running:
```bash
ros2 service call /amr_base/calibrate_imu std_srvs/srv/Trigger {}
```
Look for `esp32: ok imu cal up=+Z |g|=...` in the launch log (saved to ESP32 NVS automatically).

### Re-flash ESP32 Firmware (Stop ROS First!)
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 ~/firmware/amr_base
arduino-cli upload -p /dev/esp32 --fqbn esp32:esp32:esp32 ~/firmware/amr_base
```

### Rebuild ROS 2 Workspace (Always From `~/amr_ws`, Never Inside `src/`)
```bash
cd ~/amr_ws && colcon build --symlink-install
```

### Re-pair PS5 DualSense Controller (If Needed)
1. Hold **Create + PS** until the light bar **double-blinks rapidly**.
2. Run:
   ```bash
   bluetoothctl
   power on
   pairable on
   scan on
   # wait for DualSense Wireless Controller MAC
   pair <MAC>
   trust <MAC>
   connect <MAC>
   scan off
   quit
   ```
*(Make sure `id` includes `input` and `dialout`.)*

---

## Troubleshooting

| Symptom | Root Cause | Fix |
|---|---|---|
| **RViz2: `Fixed Frame [map] does not exist`** | Either `slam_toolbox`/Nav2 isn't running, **or** `sllidar_node` isn't publishing `/scan` (so `slam_toolbox` never creates `map -> odom`). | Check `ros2 topic hz /scan`. If no scan, check the RPLiDAR error below. |
| **`sllidar_node`: `SL_RESULT_OPERATION_TIMEOUT!`** | CP2102 USB bridge is visible (`/dev/rplidar`), but the RPLiDAR A1 head isn't replying (loose JST cable, brownout, or hung adapter). | **Unplug the RPLiDAR USB cable, check the white JST cable to the LiDAR head, wait 3 s, plug back in**, then relaunch. `bringup.launch.py` now also auto-respawns `sllidar_node`. |
| **`amr_base`: `imu=FAIL addr=0x69 id=0x00`** | MPU6050 didn't answer on `0x68` or `0x69` at boot. | Check loose jumper wires: `SDA=GPIO 21`, `SCL=GPIO 22`, `VCC`, `GND`, `AD0=GND`. |
| **`package 'joy' not found`** | Missing joy packages. | `sudo apt install -y ros-lyrical-joy ros-lyrical-teleop-twist-joy` |
| **`/joy` shows nothing / permission denied** | User missing `input` group in current shell. | `sudo usermod -aG input $USER`, then log out and back in (check `id`). |
| **StaticLayer: `origin coordinates are not perfectly aligned`** | Harmless IEEE-754 `fmod` check on `0.05` resolution. | Safe to ignore. |
| **`docking_server`: `Dock database filepath nor dock parameters set`** | No charging dock configured. | Safe to ignore unless using docking. |
| **LiDAR angle shifts between restarts** | Loose RPLiDAR mount or slipping zero-angle encoder. | Tighten/align the mount and verify in RViz2 that standing straight ahead shows hits on `+X`. |
