# ADAM ServiceBot Commercial Upgrade (`amr_fleet`)

## Architecture: Pi (Headless Light Runtime) ↔ Laptop (Dashboard & Visualization)

- **Raspberry Pi (`ros2 launch amr_fleet pi_robot.launch.py`)**
  - Runs headless (`use_rviz:=false`, `launch_dashboard:=false` by default — zero Remmina lag!).
  - Uses `amr_nav/config/nav2_params_pi.yaml` (`RegulatedPurePursuitController`, incremental costmaps, reduced AMCL particle count).
  - Enforces safety priority via `cmd_vel_mux` (E-Stop & PS5 DualSense / Dashboard D-Pad always override Nav2).
  - Executes **VDA5050 v2.0.0** Orders & InstantActions via `vda5050_bridge` (`/vda5050/*` ROS2 topics + optional MQTT `uagv/v2/<mfr>/<serial>/...`).

- **Laptop (`ros2 launch amr_fleet laptop_dashboard.launch.py`)**
  - Connects over Wi-Fi using the same `ROS_DOMAIN_ID` (e.g. `export ROS_DOMAIN_ID=42`).
  - Hosts the **Web Fleet & Service Kiosk Dashboard** at `http://localhost:8080` (accessible from any browser/tablet on the LAN).
  - Renders live map, LiDAR scan, planned path, robot footprint, and interactive **Hybrid Node Graph Editor**.

- **Simulation Demo on Laptop (`ros2 launch amr_fleet demo_sim.launch.py`)**
  - Runs virtual differential-drive odometry + occupancy-grid raycast LiDAR + Nav2 + VDA5050 + Dashboard with zero hardware required.
