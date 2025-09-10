# LIMO YOLO – Detect → Localize → Track → Boop (ROS 2 Humble)

This project demonstrates a **modular perception + control pipeline** for the AgileX **LIMO robot** in ROS 2 Humble.  
Using YOLOv8 for object detection, the robot can:

- **Discover**: spin until it spots a target (e.g. a dog model in sim).
- **Localize**: project 2D detections into 3D using the depth camera.
- **Track**: smooth detections over time with a tracker.
- **Boop**: drive toward the target while keeping a safe standoff.
- **State Manager**: publish robot state (`discover | localize | track | boop | idle`).


<img width="1790" height="982" alt="Screenshot 2025-09-10 at 12 23 10 AM" src="https://github.com/user-attachments/assets/ff5f6bbd-5cde-41d6-ba4b-2bf5006f2abe" />

---

## 🛠️ Requirements

- Ubuntu 22.04 + ROS 2 Humble
- Python 3.10
- LIMO simulation (e.g. [The Construct](https://app.theconstruct.ai/))

### System packages
```bash
sudo apt update
sudo apt install -y \
  ros-humble-vision-msgs \
  ros-humble-vision-msgs-rviz-plugins \
  ros-humble-twist-mux
```

### Python packages
```bash
pip install ultralytics==8.2.92 "numpy<2"
```

> ⚠️ Pinning numpy<2 is important because ROS Humble’s cv_bridge and matplotlib aren’t yet NumPy 2.x compatible.

### 📂 Project structure
```bash
limo_yolo/
  ├── src/limo_yolo/          # detector, localizer, tracker, discoverer, booper, state_manager
  ├── launch/                 # launch files
  └── config/                 # twist_mux.yaml
```

### 🚀 Setup

```bash

colcon build --packages-select limo_yolo --symlink-install
source install/setup.bash

# Run the demo hunt
ros2 launch limo_yolo hunt_modular.launch.py
```

This starts:

* detector → /detections, /image_annotated
* localizer → /target_3d
* tracker → /target_3d_tracked, /target_marker, /has_target
* discoverer → /cmd_vel_explore
* booper → /cmd_vel_boop
* twist_mux → merges into /cmd_vel
* state_manager → /behavior_state, /behavior_state_marker




