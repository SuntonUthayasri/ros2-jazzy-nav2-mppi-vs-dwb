# ROS 2 Jazzy: Nav2 Local Controller Benchmark (MPPI vs. DWB)

A reproducible, side-by-side comparison of **Model Predictive Path Integral (MPPI)** and **Dynamic Window Approach (DWB)** local controllers in **ROS 2 Jazzy** and **Gazebo Sim (Harmonic)** using a TurtleBot3 Waffle inside a custom-generated 5×4 mini-maze.

> **Key Takeaway:** Zero C++ code changes. Same world, same map, same global planner, and the exact same goal `(4.4, 4.3)` — only the `FollowPath.plugin` YAML configuration was swapped.

---

## 📊 Benchmark Summary (9 Total Runs)

![ROS 2 Jazzy Nav2 Benchmark Summary](assets/benchmark_summary.jpg)

| Controller | Plugin | Success Rate | Avg Time (`sim`) | Avg Speed | Steering Jitter (`wz_jitter`) | Avg Cmds | Driving Characteristic |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **MPPI** *(Red)* | `nav2_mppi_controller::MPPIController` | **100% (5/5)** | `29.73 s` | `0.335 m/s` | **`0.210 /s`** *(44% smoother)* | `676` | Smooth, predictive trajectory rollouts |
| **DWB** *(Blue)* | `dwb_core::DWBLocalPlanner` | **100% (4/4)** | **`21.14 s`** *(29% faster)* | `0.473 m/s` | `0.375 /s` *(1.8× jitter)* | `471` | Aggressive, rapid grid-based steering |

* **Zero recoveries:** Both controllers achieved a **100% success rate** with `0` recoveries across every run.
* **Simulated time fairness:** All timing metrics are captured from ROS 2's simulated `navigation_time` feedback (rather than raw video wall-clock duration) to avoid bias from WSL2 CPU/RTF differences.

<details>
<summary><strong>View All 9 Individual Runs (from <code>results/comparison.csv</code>)</strong></summary>

| Run ID | Controller | Reached | Time (s) | Recoveries | Avg Speed (m/s) | Steering Jitter (`/s`) | Cmd Msgs |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `MPPI_1` | MPPI | YES | 30.39 | 0 | 0.328 | 0.204 | 627 |
| `DWB_1` | DWB | YES | 21.15 | 0 | 0.474 | 0.391 | 443 |
| `MPPI_2` | MPPI | YES | 28.97 | 0 | 0.342 | 0.211 | 673 |
| `DWB_2` | DWB | YES | 21.17 | 0 | 0.469 | 0.366 | 450 |
| `MPPI_2` | MPPI | YES | 29.97 | 0 | 0.332 | 0.213 | 699 |
| `DWB_2` | DWB | YES | 21.15 | 0 | 0.474 | 0.358 | 497 |
| `MPPI_2` | MPPI | YES | 29.41 | 0 | 0.339 | 0.207 | 683 |
| `MPPI_2` | MPPI | YES | 29.92 | 0 | 0.332 | 0.216 | 700 |
| `DWB_2` | DWB | YES | 21.07 | 0 | 0.473 | 0.386 | 492 |

</details>

---

## 🛠️ Repository Structure

```text
ros2-jazzy-nav2-mppi-vs-dwb/
├── assets/                   # Benchmark summary table & visuals
├── config/
│   ├── nav2_params_mppi.yaml     # MPPI controller config (set_initial_pose: true)
│   ├── nav2_params_dwb.yaml      # DWB controller config (set_initial_pose: true)
│   ├── nav2_params_original.yaml # Clean backup of default ROS 2 Jazzy Nav2 params
│   ├── gz_waffle_red.sdf.xacro   # Red-orange robot chassis for MPPI visuals
│   └── gz_waffle_blue.sdf.xacro  # Blue robot chassis for DWB visuals
├── maps/
│   ├── mini_maze.sdf.xacro   # Gazebo 3D world (5x4 grid, 1.46 m hallways, 29 walls)
│   ├── mini_maze.pgm         # Perfectly aligned 2D occupancy grid map
│   ├── mini_maze.yaml        # Nav2 map metadata
│   └── maze_meta.json        # Fixed start (-2.0, -0.5) and goal (4.4, 4.3) coordinates
├── results/
│   └── comparison.csv        # Logged metrics from all automated benchmark runs
├── build_maze.py             # Generates the aligned Gazebo SDF + Nav2 PGM/YAML maze
└── benchmark_run.py          # Sends fixed goal via NavigateToPose & logs CSV metrics
```

---

## 🚀 How to Reproduce

### 1. Prerequisites
* **OS:** Ubuntu 24.04 (Native or WSL2)
* **ROS 2:** Jazzy Jalisco (`nav2_bringup`, `nav2_minimal_tb3_sim`, `nav2_mppi_controller`, `dwb_core`)
* **Simulator:** Gazebo Sim (Harmonic)

### 2. Clone & Generate the Mini-Maze
```bash
git clone https://github.com/SuntonUthayasri/ros2-jazzy-nav2-mppi-vs-dwb.git ~/nav2_mppi_ws
cd ~/nav2_mppi_ws
python3 build_maze.py
```

### 3. Run MPPI (Red Robot)
**Terminal 1 — Launch Gazebo 3D + RViz2 + Nav2:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=False \
  robot_sdf:=$HOME/nav2_mppi_ws/config/gz_waffle_red.sdf.xacro \
  world:=$HOME/nav2_mppi_ws/maps/mini_maze.sdf.xacro \
  map:=$HOME/nav2_mppi_ws/maps/mini_maze.yaml \
  params_file:=$HOME/nav2_mppi_ws/config/nav2_params_mppi.yaml
```

**Terminal 2 — Confirm Active Plugin & Run Automated Benchmark:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 param get /controller_server FollowPath.plugin
python3 ~/nav2_mppi_ws/benchmark_run.py MPPI_1
```

### 4. Run DWB (Blue Robot)
Stop Terminal 1 (`Ctrl + C`), then launch with the DWB configuration:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=False \
  robot_sdf:=$HOME/nav2_mppi_ws/config/gz_waffle_blue.sdf.xacro \
  world:=$HOME/nav2_mppi_ws/maps/mini_maze.sdf.xacro \
  map:=$HOME/nav2_mppi_ws/maps/mini_maze.yaml \
  params_file:=$HOME/nav2_mppi_ws/config/nav2_params_dwb.yaml
```

In **Terminal 2**:
```bash
source /opt/ros/jazzy/setup.bash
ros2 param get /controller_server FollowPath.plugin
python3 ~/nav2_mppi_ws/benchmark_run.py DWB_1
```

---

## ⚙️ The Only Configuration Difference

Both runs share the exact same world, map, costmaps, and global planner. The only change is swapping the local controller plugin in YAML:

| Setting | MPPI (`nav2_params_mppi.yaml`) | DWB (`nav2_params_dwb.yaml`) |
| :--- | :--- | :--- |
| `FollowPath.plugin` | `nav2_mppi_controller::MPPIController` | `dwb_core::DWBLocalPlanner` |
| RViz2 Local View | `/trajectories` (`MarkerArray`) | `/local_plan` (`Path`) |

---

## License
MIT License — free to use, adapt, and benchmark with your own Nav2 configurations.
