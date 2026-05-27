# Obstacle Avoidance Robot — ROS 2 Jazzy + Gazebo Harmonic 8

A **purely reactive** (no AI, no SLAM) obstacle avoidance robot using a 2-D LiDAR.

## System Requirements
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim 8 (Harmonic)
- Packages: `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `xacro`

---

## Step 0 — Install missing dependencies (run once)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher
```

---

## Step 1 — Copy the package into your workspace

```bash
# If you don't have a workspace yet:
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Copy the obstacle_avoider folder here (or clone from your repo)
```

Your workspace layout should be:

```
ros2_ws/
└── src/
    └── obstacle_avoider/
        ├── package.xml
        ├── CMakeLists.txt
        ├── obstacle_avoider/
        │   ├── __init__.py
        │   └── avoider_node.py
        ├── launch/
        │   └── obstacle_avoider.launch.py
        ├── urdf/
        │   └── avoider_bot.urdf.xacro
        ├── worlds/
        │   └── obstacle_world.sdf
        └── config/
            └── ros_gz_bridge.yaml
```

---

## Step 2 — Build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select obstacle_avoider
```

If build succeeds you will see:
```
Summary: 1 package finished
```

---

## Step 3 — Source and Launch

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch obstacle_avoider obstacle_avoider.launch.py
```

Gazebo will open with the arena. After ~6 seconds the robot will start moving
and automatically avoid obstacles.

---

## Step 4 — Watch in RViz2 (optional)

In a new terminal:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
rviz2
```

Add displays:
- **RobotModel** → topic `/robot_description`
- **LaserScan**  → topic `/scan`
- **Odometry**   → topic `/odom`

Set **Fixed Frame** to `odom`.

---

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `avoider_node.py: No such file` | Make sure `chmod +x` is set: `chmod +x src/obstacle_avoider/obstacle_avoider/avoider_node.py` |
| Robot does not move | Check `/scan` is publishing: `ros2 topic hz /scan` |
| `gz_ros2_control` errors | Ignore — we use `gz-sim-diff-drive-system` directly |
| Bridge says type mismatch | Rebuild: `colcon build --symlink-install` then re-source |
| Robot falls through ground | Increase spawn z: change `-z 0.1` to `-z 0.15` in launch file |

---

## How It Works (Algorithm)

```
         ┌──────────────┐
         │  LiDAR /scan │  360 rays, 15 m max range
         └──────┬───────┘
                │
         ┌──────▼───────────────────────────────────────────────────────┐
         │  Zone Extraction                                              │
         │   FRONT = min range in  -30° … +30°  (60° cone ahead)       │
         │   LEFT  = min range in  +30° … +90°                          │
         │   RIGHT = min range in  -90° … -30°                          │
         └──────┬───────────────────────────────────────────────────────┘
                │
         ┌──────▼──────────────────────┐
         │  FRONT < 2.0 m ?            │
         └──────┬──────────┬───────────┘
               YES         NO
                │           │
         ┌──────▼──┐   ┌────▼──────────────────┐
         │Obstacle!│   │ Drive straight         │
         │         │   │ linear.x = 0.3 m/s    │
         └──┬──┬───┘   └───────────────────────┘
      L≥R  │  │ L<R
            │  │
    ┌───────▼┐ ┌▼────────────┐
    │Turn    │ │Turn RIGHT   │
    │LEFT    │ │angular.z    │
    │angular │ │= −0.8 rad/s │
    │= +0.8  │ └─────────────┘
    └────────┘
```

**Safe distance = 2.0 m** as specified.  
No map, no path planning, no machine learning — just geometry.
