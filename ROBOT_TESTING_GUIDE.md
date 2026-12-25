# ADAM ServiceBot — Field Setup, Testing & Troubleshooting Guide

Complete step-by-step instructions for powering up, running, testing, and debugging the **ADAM ServiceBot** autonomous navigation system (`amr_fleet` + VDA5050 + Hybrid Room Node Graph + Web Dashboard).

> **Why this setup is fast & lag-free:** RViz2 and desktop mirroring are no longer used during robot operation. You only open **Remmina** for 30 seconds to run one startup command on the Raspberry Pi, then minimize/close Remmina and operate everything smoothly from a **web browser** on your laptop (or tablet).

---

## 1. Pre-Flight Hardware & Network Checklist

> **Platform Details:** The Raspberry Pi runs **Ubuntu 26.05 / ROS 2 Lyrical** (`~/amr_ws`). The operator laptop only needs a web browser for **Method A**, or Ubuntu with ROS 2 (`jazzy` / `lyrical`) for **Method B/C**.

Before turning anything on, verify:

1. **Same Wi-Fi Network:** Connect your **laptop** and the **Raspberry Pi** to the same Wi-Fi router or mobile hotspot.
2. **Clear Test Area:** Ensure at least **1 meter** of clear space around the robot. Keep the **PS5 DualSense controller** nearby (holding **L1 + Left Stick** overrides autonomous driving at any time).
3. **USB & Sensor Cables on the Robot:**
   - **RPLiDAR A1** USB cable is plugged into the Pi, and the white JST connector on the LiDAR head is firmly seated.
   - **ESP32 Motor Controller** USB cable is plugged into the Pi.
4. **Power-On Order:**
   1. Switch **ON** Raspberry Pi power first. Wait **30–45 seconds** for Ubuntu to finish booting.
   2. Switch **ON** motor driver power.

---

## 2. Connect via Remmina (Only to Start the Robot)

1. Open **Remmina** on your laptop and connect to the Raspberry Pi desktop.
2. Open a **Terminal** inside the Pi desktop (`Ctrl + Alt + T`, or click **Activities / Menu → Terminal**).

*(Once the launch command starts in Section 4, minimize or close the Remmina window so desktop mirroring does not consume Pi CPU.)*

---

## 3. One-Time Setup on Raspberry Pi (After Updating Code)

Do this **once** whenever new code is added to the repository:

1. **Put the latest repository files into `~/amr_ws`** on the Pi:
   - If pulling via Git:
     ```bash
     cd ~/amr_ws
     git pull
     ```
   - Or if copying from a USB drive, replace `~/amr_ws/src/amr_fleet` and `~/amr_ws/src/amr_nav/config/nav2_params_pi.yaml` with the updated files from the repository.
2. **Verify required Python packages exist on the Pi:**
   ```bash
   python3 -c "import PIL, yaml, numpy; print('ALL_OK')"
   ```
   If any module is missing, install it once:
   ```bash
   sudo apt update && sudo apt install -y python3-pil python3-yaml python3-numpy
   ```
3. **Build the ROS 2 workspace on the Pi (always from `~/amr_ws`, never inside `src/`):**
   ```bash
   source /opt/ros/lyrical/setup.bash
   cd ~/amr_ws
   colcon build --symlink-install --allow-overriding amr_fleet amr_nav
   source install/setup.bash
   ```
   Wait until it finishes with `Summary: ... packages finished` (no errors). *(Note: `--allow-overriding` prevents warnings when `~/amr_ws/install/setup.bash` is already sourced in `~/.bashrc`.)*

---

## 4. Launch the Robot & Open the Dashboard

Choose **Method A** (works on **any laptop** — Windows, macOS, or Linux, even with no ROS 2 installed on the laptop) or **Method B** (if the laptop also has Ubuntu + ROS 2 installed and built).

### Method A — Browser-Only from Any Laptop (Recommended & Easiest)

Works on **any laptop** (Windows, macOS, Ubuntu 24.04 Jazzy, or Ubuntu 26.05 Lyrical) with **no ROS 2 setup needed on the laptop** and **no cross-distro DDS issues**. Because all map/LiDAR/graph rendering happens inside your laptop's browser and Remmina is closed right after launch, the Pi stays fast and lag-free.

1. **In the Pi Terminal (inside Remmina), check the Pi's IP address:**
   ```bash
   hostname -I
   ```
   Note the first IP address shown (for example: `192.168.1.45`).

2. **Start the robot (with the web server enabled on the Pi):**
   - Using the default map (`cabin1`):
     ```bash
     ros2 launch amr_fleet pi_robot.launch.py launch_dashboard:=true
     ```
   - Or using another saved map (for example `roomtest.yaml`):
     ```bash
     ros2 launch amr_fleet pi_robot.launch.py map:=$HOME/amr_ws/src/amr_nav/maps/roomtest.yaml launch_dashboard:=true
     ```

3. **Wait ~5–8 seconds** until you see lines similar to:
   - `VDA5050 Bridge active (...)`
   - `ADAM Web Dashboard running at http://0.0.0.0:8080`
   - `Managed nodes are active` (from Nav2)

4. **Close or minimize Remmina now.** Do **not** press `Ctrl+C` in the Pi terminal — leave it running.

5. **On your laptop**, open Chrome / Firefox / Edge and go to:
   ```text
   http://<PI_IP>:8080
   ```
   *(Example: `http://192.168.1.45:8080`)*

---

### Method B — Full Laptop Offload (Laptop Has Ubuntu + ROS 2 Lyrical)

> **Important:** Use this method when the laptop also runs **ROS 2 Lyrical** (matching the Pi). If the laptop runs a different ROS 2 distro (such as Jazzy) or Windows/macOS, use **Method A** above instead.

1. **On the Pi Terminal (inside Remmina):**
   ```bash
   source /opt/ros/lyrical/setup.bash
   source ~/amr_ws/install/setup.bash
   export ROS_DOMAIN_ID=42
   ros2 launch amr_fleet pi_robot.launch.py
   ```
   *(With `launch_dashboard` left `false`, the Pi runs zero web/visualization code.)*
   Minimize or close Remmina once `Managed nodes are active` appears.

2. **On your Laptop Terminal** (check your ROS 2 distro with `ls /opt/ros`, e.g. `lyrical` or `jazzy`):
   ```bash
   cd ~/service_robot/ADAM-SERVICE-ROBOT
   source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash
   source install/setup.bash
   export ROS_DOMAIN_ID=42
   ros2 launch amr_fleet laptop_dashboard.launch.py
   ```
   *(Add `use_rviz:=true` at the end if you ever want RViz2 running on the laptop instead of the Pi.)*

3. **Open your laptop browser** to:
   ```text
   http://localhost:8080
   ```

---

### Method C — Laptop Simulation Mode (Test Without Robot Hardware)

If you want to practice using the dashboard, editing graphs, and testing VDA5050 before turning on the physical robot:

```bash
cd ~/service_robot/ADAM-SERVICE-ROBOT
source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash
source install/setup.bash
ros2 launch amr_fleet demo_sim.launch.py map:=$(pwd)/src/amr_nav/maps/roomtest.yaml
```
Open `http://localhost:8080` in your browser.

---

## 5. Step-by-Step Robot Testing Checklist

Follow these steps **in order** in the web dashboard (`http://<IP>:8080`).

### Step 1: Verify System Health (Top Status Bar)
Check the 5 status pills at the top of the page:
- **CONN:** Green dot + `ONLINE`
- **MODE:** `SEMIAUTOMATIC` (idle), `AUTOMATIC` (navigating), or `MANUAL` (teleop active)
- **LIDAR:** Should show **`5.0` – `10.0 Hz`** (not `0.0 Hz` or `--`)
- **LOC:** Localization confidence percentage
- **PI:** Raspberry Pi temperature / load

If **CONN** is `OFFLINE` or **LIDAR** is `0.0 Hz`, jump to **Section 6 (Troubleshooting)** before driving.

### Step 2: Test Safety Controls & Manual Drive First
1. **PS5 Controller Test (if paired):**
   - Hold **L1** + push **Left Stick Up** → robot drives gently forward.
   - Hold **L1** + push **Left Stick Left** → robot turns left (counter-clockwise).
   - Verify the **Manual Drive** badge in the dashboard switches to `MANUAL` while driving and overrides Nav2.
2. **Dashboard D-Pad Test:**
   - Briefly press and hold **`▲`**, **`↺`**, **`↻`** under **Manual Drive**. Release to stop.
3. **E-STOP Test:**
   - Click the red **`E-STOP`** button in the top-right corner. Confirm the button turns dark red (`CLEAR E-STOP`) and D-Pad/navigation cannot move the robot.
   - Click **`CLEAR E-STOP`** to unlock.

### Step 3: Localize the Robot on the Map (`Set Pose`)
The robot must know where it is standing before autonomous navigation will work properly.
1. In the map toolbar, click **`Set Pose`**.
2. Find the robot's real physical location on the map.
3. **Click and hold** on that spot on the map, **drag the mouse** in the direction the front of the robot (LiDAR side) is facing, and release.
4. Look at the **bright cyan LiDAR dots** on the map:
   - **Good:** Cyan dots sit right on top of the **gray map walls**.
   - **Needs adjustment:** If the cyan dots are shifted or rotated relative to the walls, repeat **`Set Pose`** until they align cleanly.
5. *(Tip: Use mouse scroll wheel to zoom in/out, and right-click drag or Shift+drag to pan the map.)*

### Step 4: Set Up or Edit the Hybrid Room Node Graph
Nodes represent rooms/dock/corridors; edges define safe travel lanes and per-corridor speed limits.
1. **Add a Node:**
   - Click **`+ Node`** in the map toolbar.
   - In the bottom bar, type **Node Name** (e.g., `Room 2`), pick **Category** (`Room`, `Corridor`, `Doorway`, `Home Dock`, or `Kitchen / Pickup`).
   - Click on an **open floor** location on the map (**keep at least 0.5 m away from walls**).
2. **Connect Nodes with Edges:**
   - Click **`+ Edge`** in the map toolbar.
   - Set **Edge Max m/s** (use `0.18–0.20` through doorways, `0.25` in hallways) and check **Bidirectional**.
   - Click the **first node** (e.g. `Main Corridor`), then click the **second node** (e.g. `Room 2`).
3. **Delete Mistakes:**
   - Click **`Delete`**, then click any unwanted node or edge.
4. **Save:**
   - Click **`Save Graph`** in the toolbar. *(Saved to `~/.amr_fleet/graphs/<map_id>.json` so it persists across reboots.)*

### Step 5: Test Autonomous Room Navigation ("Go to Room 2")
1. **Operator View:** Click **`Go`** next to `Room 2` in the left panel (or select **`Tap Node`** tool and click `Room 2` directly on the map).
2. **Service Kiosk View (Customer UI):** Click **`Service Kiosk`** in the top bar, then tap the large **`Go to Room 2`** card.
3. Observe:
   - Top bar **MODE** changes to `AUTOMATIC`.
   - A **green dashed path** appears on the map from the robot to the destination.
   - In the right-hand **VDA5050 Inspector**, `Order ID`, `Last Node`, and `Velocity` update live.
4. **Dynamic Obstacle Check:** Walk slowly into the robot's path (~1 m ahead) to confirm it slows down / stops or replans smoothly around you.
5. Keep your finger ready on **Pause**, **Cancel**, or **E-STOP** (or PS5 **L1**) during the first test run.

### Step 6: Test a Multi-Stop Delivery Mission
1. In the left panel under **Multi-Stop Mission Queue**:
   - Select `Room 2`, choose **`Confirm Delivery`** in the dropdown, and click **`+ Add`**.
   - Select `Home Dock`, choose **`Pass / Stop`**, and click **`+ Add`**.
2. Click **`Dispatch VDA5050 Mission`**.
3. When the robot arrives at `Room 2`, a green banner appears at the top:
   **"Robot Arrived — Waiting for Delivery Confirmation"**
4. Click **`Confirm Delivery & Continue`** → the robot automatically navigates back to `Home Dock`.

---

## 5B. Optional: Mapping & Testing a Brand-New Room

If you are testing in a new area instead of the default `cabin1` map:

1. **Start SLAM mapping** on the Pi Terminal (via Remmina):
   ```bash
   ros2 launch amr_nav mapping.launch.py
   ```
   *(If Remmina feels slow, run `ros2 launch amr_nav mapping.launch.py use_rviz:=false` instead.)*
2. **Drive slowly around the whole room** using the PS5 controller (**hold `L1` + Left Stick**). Return near your starting point so `slam_toolbox` closes the loop and aligns the walls cleanly.
3. **Save the new map** (while mapping is STILL running, open a **second Pi terminal** and replace `new_room` with your map name):
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/src/amr_nav/maps/new_room
   cd ~/amr_ws
   colcon build --symlink-install --packages-select amr_nav --allow-overriding amr_nav
   ```
4. **Stop mapping** by pressing **`Ctrl + C`** in the first Pi terminal and waiting 3–5 seconds.
5. **Launch navigation on the new map** (and close Remmina):
   ```bash
   ros2 launch amr_fleet pi_robot.launch.py map:=$HOME/amr_ws/src/amr_nav/maps/new_room.yaml launch_dashboard:=true
   ```
   Open `http://<PI_IP>:8080` in your laptop browser. The dashboard automatically selects `new_room` — use **`Set Pose`**, then add your room nodes (`+ Node`) and corridors (`+ Edge`) and click **`Save Graph`**.

---

## 6. Debugging & Troubleshooting Playbook

When something goes wrong, open a **Terminal on the Pi** (via Remmina) and follow the matching symptom below.

### Problem 1: Browser cannot open `http://<PI_IP>:8080`
**Possible causes:** Wrong IP, `launch_dashboard:=true` wasn't passed, firewall blocking port 8080, or laptop/Pi on different Wi-Fi networks.

1. Check the Pi's current IP and whether port `8080` is listening:
   ```bash
   hostname -I
   ss -tulnp | grep 8080
   ```
2. Verify the laptop can reach the Pi (run on **laptop** terminal/CMD):
   ```bash
   ping -c 3 <PI_IP>
   ```
3. If `ss` shows `:8080` listening and `ping` works, allow port `8080` through firewall on the Pi:
   ```bash
   sudo ufw allow 8080/tcp
   ```
4. Test locally on the Pi itself:
   ```bash
   curl -s http://127.0.0.1:8080/api/maps
   ```
   If this returns JSON (`{"maps": [...]}`), the server is healthy and the issue is Wi-Fi/firewall between laptop and Pi.

---

### Problem 2: Dashboard opens, but `CONN` is `OFFLINE`
**Possible causes:** `vda5050_bridge` crashed or didn't start, or Method B (`ROS_DOMAIN_ID`) mismatch between Pi and laptop.

1. Check running ROS 2 nodes on the Pi:
   ```bash
   ros2 node list
   ```
   You must see `/vda5050_bridge`, `/cmd_vel_mux`, `/amr_base`, `/sllidar_node`, `/bt_navigator`, `/controller_server`, `/planner_server`, `/amcl`.
2. Check if VDA5050 state is being published:
   ```bash
   ros2 topic echo /vda5050/connection --once
   ros2 topic echo /vda5050/state --once
   ```
3. If using **Method B (Laptop Offload)** and `ros2 node list` on the laptop shows nothing:
   - Check that **both** terminals ran `export ROS_DOMAIN_ID=42`.
   - Confirm both Pi and laptop run the same ROS 2 distro (`lyrical`), or switch to **Method A** (`launch_dashboard:=true` on Pi + browser on laptop).
   - Some Wi-Fi routers block peer-to-peer multicast (AP client isolation). Switch both devices to a phone hotspot or a local router without client isolation.

---

### Problem 3: `LIDAR` shows `0.0 Hz` or no cyan scan points on map
**Possible causes:** Loose RPLiDAR USB or white JST head cable, USB power brownout, or `/dev/rplidar` missing.

1. Check if the LiDAR and ESP32 USB devices are detected by Linux:
   ```bash
   ls -l /dev/rplidar /dev/esp32 /dev/ttyUSB*
   ```
2. Check raw and filtered scan topics:
   ```bash
   ros2 topic hz /scan_raw
   ros2 topic hz /scan
   ```
3. If the launch terminal prints `SL_RESULT_OPERATION_TIMEOUT!`:
   - Press **`Ctrl+C`** in the launch terminal.
   - **Unplug the RPLiDAR USB cable**, firmly check the **white JST connector** going into the LiDAR motor/scanner base, wait **3 seconds**, and plug the USB cable back in.
   - Verify `ls -l /dev/rplidar` reappears, then relaunch.

---

### Problem 4: Robot accepts goal (`AUTOMATIC`) but does NOT move
Run through these checks in order:

1. **Check E-STOP / Pause on Dashboard:** Make sure the top-right button says **`E-STOP`** (not `CLEAR E-STOP`) and **`Pause`** (not `Resume`).
2. **Check Nav2 velocity pipeline:**
   ```bash
   ros2 topic echo /cmd_vel_mux_nav --once
   ros2 topic echo /cmd_vel --once
   ```
   - If `/cmd_vel_mux_nav` is publishing non-zero numbers (`linear.x` or `angular.z`), check `/cmd_vel`:
     - If `/cmd_vel` is all zeros while `/cmd_vel_mux_nav` is moving → `cmd_vel_mux` has E-STOP, Pause, or PS5 teleop active. Check:
       ```bash
       ros2 topic echo /safety/estop_active --once
       ros2 topic echo /safety/manual_active --once
       ```
   - If `/cmd_vel` IS non-zero, but the physical wheels don't turn:
     - Check motor driver power switch & wiring.
     - Check ESP32 serial connection:
       ```bash
       ls -l /dev/esp32
       ros2 topic hz /odom
       ```
       If `/odom` is `0 Hz`, unplug/replug the ESP32 USB cable and restart the launch.
3. **Check if robot footprint is touching/too close to a wall or graph node:**
   - Look at the launch terminal log for warnings like `Failed to make progress`, `Robot to approach for 0.600000 seconds away from collision`, or `Start or goal pose is occupied`.
   - Use **Manual Drive** (PS5 or D-Pad) to drive the robot ~0.5 m into open space, re-run **`Set Pose`**, and retry the goal.
   - Make sure your graph nodes are placed in **clear open space**, at least **0.5 m away from walls/furniture**.
4. **Check that Nav2 lifecycle nodes are actually active:**
   ```bash
   ros2 lifecycle get /bt_navigator
   ros2 lifecycle get /controller_server
   ros2 lifecycle get /amcl
   ```
   All three should print `active [3]`.

---

### Problem 5: Robot drives in wrong direction / drifts off map / turns wildly
1. **Localization mismatch (`Set Pose` wrong):**
   - Look at the cyan LiDAR dots on the dashboard map. If they do not match the gray map walls, click **Cancel**, then use **`Set Pose`** to drag the robot's exact location and facing direction.
2. **IMU calibration drift:**
   - Park the robot on a **flat, still surface** and run:
     ```bash
     ros2 service call /amr_base/calibrate_imu std_srvs/srv/Trigger {}
     ```
   - Wait 2 seconds and confirm `esp32: ok imu cal ...` appears in the launch terminal.
3. **LiDAR mounting angle shifted:**
   - Stand ~1 m directly in front of the robot (ahead of the LiDAR/RealSense side). On the dashboard, the cyan LiDAR points from your legs should appear straight ahead along the robot's heading arrow (`+X`). If skewed, tighten the LiDAR mount.

---

### Problem 6: PS5 DualSense Controller Not Working
1. Check if the controller is connected via Bluetooth and visible to Linux:
   ```bash
   ls -l /dev/input/js* /dev/input/event*
   ros2 topic echo /joy --once
   ```
2. Remember the **safety deadman button**: you MUST **hold `L1`** while pushing the **Left Stick** (hold **`L1 + R1`** for turbo speed). Moving the stick without holding `L1` intentionally does nothing.
3. If the controller light bar is off or flashing without pairing:
   - Hold **Create + PS** buttons until the light bar double-blinks rapidly, then reconnect in Ubuntu Bluetooth settings (or via `bluetoothctl`).

---

### Problem 7: Map looks wrong or newly added map doesn't appear
1. Maps live in `~/amr_ws/src/amr_nav/maps/` as pairs of `<name>.pgm` + `<name>.yaml`.
2. After saving a new map, run:
   ```bash
   cd ~/amr_ws
   colcon build --symlink-install --packages-select amr_nav --allow-overriding amr_nav
   ```
   Then restart the launch command with `map:=$HOME/amr_ws/src/amr_nav/maps/<name>.yaml`.

---

## 7. Quick Diagnostic Cheat Sheet (Copy-Paste Commands)

Run any of these in a second Pi terminal while the robot is running to inspect health instantly:

| What to Check | Command | Healthy Output |
|---|---|---|
| **Pi IP address** | `hostname -I` | LAN IP like `192.168.x.x` |
| **USB hardware links** | `ls -l /dev/rplidar /dev/esp32` | Both symlinks exist |
| **Active ROS 2 nodes** | `ros2 node list` | Includes `amr_base`, `sllidar_node`, `vda5050_bridge`, `cmd_vel_mux`, Nav2 nodes |
| **LiDAR rate** | `ros2 topic hz /scan` | `~5–10 Hz` |
| **Odometry rate** | `ros2 topic hz /odom` | `~50 Hz` |
| **Nav2 → Mux velocity** | `ros2 topic echo /cmd_vel_mux_nav --once` | Non-zero during navigation |
| **Final motor velocity** | `ros2 topic echo /cmd_vel --once` | `Twist` linear.x / angular.z |
| **VDA5050 live state** | `ros2 topic echo /vda5050/state --once` | JSON with `operatingMode`, `agvPosition`, `errors` |
| **Nav2 lifecycle check** | `ros2 lifecycle get /bt_navigator` | `active [3]` |
| **Pi CPU temperature** | `cat /sys/class/thermal/thermal_zone0/temp` | `< 75000` (means `< 75°C`) |

---

## 8. Safe Shutdown Procedure

1. Click **`Cancel`** (or **`E-STOP`**) on the dashboard if the robot is moving.
2. Open the Pi Terminal where `pi_robot.launch.py` is running and press **`Ctrl + C`** once. Wait **3–5 seconds** for all nodes to shut down cleanly (`amr_base` sends stop `S` to the ESP32 on exit).
3. Switch **OFF** motor power, then shut down the Raspberry Pi cleanly (`sudo poweroff`) before cutting Pi power.
