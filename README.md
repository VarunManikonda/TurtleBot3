# turtlebot3_ws — SLAM → Saved Map → Autonomous Navigation

A ROS 2 **Jazzy** workspace that runs a TurtleBot3 in **Gazebo Harmonic**, builds a
map with SLAM, saves it to disk, and then drives the robot autonomously on that
saved map with **Nav2**.

| | |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Simulator | Gazebo Harmonic (`gz sim`, via `ros_gz`) |
| SLAM | Cartographer (default) or slam_toolbox |
| Navigation | Nav2 (AMCL localisation + NavFn/DWB) |
| Robot model | `burger` (also `waffle`, `waffle_pi`) |

---

## 1. Directory layout

```
turtlebot3_ws/
├── README.md                  ← this file
├── .gitignore                 ← keeps build/, install/, log/ and upstream clones out of git
│
├── maps/                      ← saved maps (committed, so Nav2 works on a fresh clone)
│   ├── map.pgm                ← occupancy grid image
│   └── map.yaml               ← resolution / origin / thresholds
│
├── scripts/                   ← the whole pipeline, one script per step
│   ├── env.sh                 ← sourced by the others (ROS_DISTRO, TURTLEBOT3_MODEL, …)
│   ├── setup_workspace.sh     ← install every dependency + clone + build  (run once)
│   ├── 1_bringup_sim.sh       ← start Gazebo with the robot
│   ├── 2_slam.sh              ← start SLAM + RViz
│   ├── 3_teleop.sh            ← drive by keyboard to build the map
│   ├── 4_save_map.sh          ← write the map into maps/
│   ├── 5_navigate.sh          ← Nav2 on the saved map
│   └── 6_send_goal.sh         ← send a goal from the CLI instead of RViz
│
├── src/                       ← upstream sources, NOT committed (see §2)
│   ├── DynamixelSDK/                      servo SDK (needed by turtlebot3_node)
│   │   ├── c/  c++/  python/  ros/        language bindings
│   │   └── control_table/                 Dynamixel register maps
│   │
│   ├── turtlebot3_msgs/                   custom msgs/srvs/actions
│   │   ├── msg/        SensorState, Sound, VersionInfo
│   │   ├── srv/        Dqn, Sound
│   │   └── action/     Patrol
│   │
│   ├── turtlebot3/                        the robot stack
│   │   ├── turtlebot3/                    metapackage
│   │   ├── turtlebot3_bringup/            real-robot bringup launch files
│   │   ├── turtlebot3_cartographer/       ★ SLAM — cartographer.launch.py + *.lua config
│   │   ├── turtlebot3_description/        URDF / meshes
│   │   ├── turtlebot3_example/            demo nodes (patrol, interactive marker)
│   │   ├── turtlebot3_navigation2/        ★ Nav2 — navigation2.launch.py, param/, map/, rviz/
│   │   ├── turtlebot3_node/               OpenCR hardware interface (real robot only)
│   │   └── turtlebot3_teleop/             ★ teleop_keyboard
│   │
│   └── turtlebot3_simulations/            the simulator side
│       ├── turtlebot3_gazebo/             ★ worlds/, models/, launch/ for gz sim
│       ├── turtlebot3_fake_node/          kinematics-only sim, no physics
│       └── turtlebot3_simulations/        metapackage
│
├── build/                     ← colcon intermediates   (git-ignored)
├── install/                   ← colcon install space   (git-ignored)
└── log/                       ← colcon logs            (git-ignored)
```

★ = the four packages the pipeline below actually uses.

### Available Gazebo worlds

`src/turtlebot3_simulations/turtlebot3_gazebo/worlds/`

| World file | Launch file |
|---|---|
| `turtlebot3_world.world` | `turtlebot3_world.launch.py` |
| `turtlebot3_house.world` | `turtlebot3_house.launch.py` |
| `empty_world.world` | `empty_world.launch.py` |
| `turtlebot3_dqn_stage1..4.world` | `turtlebot3_dqn_stage1..4.launch.py` |
| `turtlebot3_autorace_2020.world` | — |

---

## 2. Installation

### 2.1 ROS 2 Jazzy base (skip if already installed)

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

### 2.2 Build tools

```bash
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  build-essential git
```

### 2.3 Simulation, SLAM and navigation packages

```bash
sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  ros-jazzy-nav2-map-server \
  ros-jazzy-cartographer \
  ros-jazzy-cartographer-ros \
  ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-rviz2 \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-dynamixel-sdk \
  ros-jazzy-hls-lfcd-lds-driver \
  ros-jazzy-turtlebot3-msgs
```

### 2.4 This workspace

```bash
cd ~
git clone <this-repo-url> turtlebot3_ws
cd turtlebot3_ws
```

### 2.5 Upstream TurtleBot3 sources

`src/` is deliberately **not** committed — those are four separate ROBOTIS repos.
Clone them with:

```bash
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
```

### 2.6 Resolve dependencies and build

```bash
sudo rosdep init          # first time on the machine only
rosdep update
cd ~/turtlebot3_ws
rosdep install --from-paths src --ignore-src -r -y
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

### 2.7 Shell environment

Append to `~/.bashrc`, then open a new terminal:

```bash
cat >> ~/.bashrc <<'EOF'
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export GZ_VERSION=harmonic
EOF
source ~/.bashrc
```

> **Everything from 2.2 to 2.7 in one command:**
> ```bash
> cd ~/turtlebot3_ws && ./scripts/setup_workspace.sh
> ```

---

## 3. The pipeline

Six steps. Each numbered terminal stays open until the step says otherwise.
**Every terminal needs the environment sourced first:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
```

### Phase A — build and save the map

#### Step 1 · Start the simulator  — *terminal 1*

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

House world instead: `ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py`

> script: `./scripts/1_bringup_sim.sh` · `./scripts/1_bringup_sim.sh house`

#### Step 2 · Start SLAM + RViz  — *terminal 2*

```bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

`use_sim_time:=True` is **required** in simulation — without it the TF tree is
timestamped with wall clock and the map will not form.

slam_toolbox instead:
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
```

> script: `./scripts/2_slam.sh` · `./scripts/2_slam.sh slam_toolbox`

#### Step 3 · Drive the robot to explore  — *terminal 3*

```bash
ros2 run turtlebot3_teleop teleop_keyboard
```

```
w — forward      x — backward
a — turn left    d — turn right
s — stop         (terminal must be focused)
```

Drive slowly along every wall until the RViz map has no grey gaps.
Slow and steady gives a far cleaner map than fast sweeps.

> script: `./scripts/3_teleop.sh`

#### Step 4 · Save the map  — *terminal 4*

```bash
mkdir -p ~/turtlebot3_ws/maps && cd ~/turtlebot3_ws/maps
ros2 run nav2_map_server map_saver_cli -f map
```

Produces `maps/map.pgm` (the occupancy grid) and `maps/map.yaml` (its metadata).
Give it another name to keep several maps: `map_saver_cli -f my_house`.

> script: `./scripts/4_save_map.sh` · `./scripts/4_save_map.sh my_house`

Now **Ctrl+C terminals 2 and 3** (SLAM and teleop). Keep Gazebo running.

### Phase B — navigate autonomously on the saved map

#### Step 5 · Start Nav2 with the map  — *terminal 2*

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True \
  map:=$HOME/turtlebot3_ws/maps/map.yaml
```

`map:=` must be an **absolute path**. Omit it and Nav2 loads the stock map
shipped inside `turtlebot3_navigation2/map/`, which will not match your world.

> script: `./scripts/5_navigate.sh` · `./scripts/5_navigate.sh ~/turtlebot3_ws/maps/my_house.yaml`

#### Step 6 · Localise, then send goals  — *in RViz*

1. **`2D Pose Estimate`** in the RViz toolbar — click where the robot really is in
   Gazebo and drag in the direction it faces. The laser scan (red dots) should
   snap onto the map's walls. AMCL cannot localise until you do this.
2. **`Nav2 Goal`** — click any free cell. The robot plans a path and drives there
   on its own, replanning around obstacles as it goes.

From the command line instead of RViz:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: 1.6, y: -0.5, z: 0.0}, \
orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}" --feedback
```

> script: `./scripts/6_send_goal.sh 1.6 -0.5`

With Python (`nav2_simple_commander`):

```python
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import rclpy

rclpy.init()
nav = BasicNavigator()
nav.waitUntilNav2Active()

goal = PoseStamped()
goal.header.frame_id = 'map'
goal.header.stamp = nav.get_clock().now().to_msg()
goal.pose.position.x = 1.6
goal.pose.position.y = -0.5
goal.pose.orientation.w = 1.0

nav.goToPose(goal)
while not nav.isTaskComplete():
    fb = nav.getFeedback()
    if fb:
        print(f'{fb.distance_remaining:.2f} m to go', end='\r')
print('arrived' if nav.getResult() == TaskResult.SUCCEEDED else 'failed')
```

---

## 4. Quick reference

### The whole thing, copy-paste

```bash
# --- terminal 1 : simulator (leave running the whole time) -------------------
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# --- terminal 2 : SLAM ------------------------------------------------------
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True

# --- terminal 3 : drive around until the map is complete --------------------
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard

# --- terminal 4 : save it ---------------------------------------------------
mkdir -p ~/turtlebot3_ws/maps && cd ~/turtlebot3_ws/maps
ros2 run nav2_map_server map_saver_cli -f map

# Ctrl+C terminals 2 and 3, then in terminal 2:
# --- terminal 2 : autonomous navigation -------------------------------------
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True map:=$HOME/turtlebot3_ws/maps/map.yaml
# then in RViz: 2D Pose Estimate, then Nav2 Goal
```

### Rebuild after editing a package

```bash
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select turtlebot3_navigation2
source install/setup.bash
```

### Useful inspection commands

```bash
ros2 topic list
ros2 topic echo /scan --once          # lidar
ros2 topic echo /odom --once          # odometry
ros2 topic echo /amcl_pose --once     # where AMCL thinks the robot is
ros2 run tf2_tools view_frames        # writes a TF tree PDF
ros2 node list
ros2 param get /controller_server FollowPath.max_vel_x
```

### Tuning files

| What | Where |
|---|---|
| Nav2 params (costmaps, controller, AMCL) | `src/turtlebot3/turtlebot3_navigation2/param/burger.yaml` |
| Cartographer SLAM params | `src/turtlebot3/turtlebot3_cartographer/config/turtlebot3_lds_2d.lua` |
| Nav2 RViz layout | `src/turtlebot3/turtlebot3_navigation2/rviz/tb3_navigation2.rviz` |
| Robot URDF | `src/turtlebot3/turtlebot3_description/urdf/` |

---

## 5. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `KeyError: 'TURTLEBOT3_MODEL'` | `export TURTLEBOT3_MODEL=burger` in that terminal |
| Map stays blank in RViz | `use_sim_time:=True` was omitted from the SLAM launch |
| Gazebo opens empty, no robot | `GZ_SIM_RESOURCE_PATH` not set — source `install/setup.bash`, not just `/opt/ros/jazzy` |
| `map_saver_cli` times out | SLAM is not running, or `/map` not yet published — wait, then retry |
| Robot never moves after a Nav2 Goal | `2D Pose Estimate` was never set, so AMCL is unlocalised |
| Robot spins or drifts off the path | laser does not match the map; re-set the pose estimate, or remap |
| Nav2 lifecycle nodes stay `unconfigured` | stale nodes from an earlier run: `pkill -f nav2_` and relaunch |
| Other machines' robots appear | set the same `ROS_DOMAIN_ID` everywhere, or pick an unused one |
| `package not found` after a build | `source ~/turtlebot3_ws/install/setup.bash` in the new terminal |

---

## 6. Running on the real robot

Same pipeline, with step 1 replaced and `use_sim_time` dropped:

```bash
# on the TurtleBot3 (SBC)
ros2 launch turtlebot3_bringup robot.launch.py

# on the laptop
ros2 launch turtlebot3_cartographer cartographer.launch.py          # SLAM
ros2 run nav2_map_server map_saver_cli -f map                       # save
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  map:=$HOME/turtlebot3_ws/maps/map.yaml                            # navigate
```

Both machines need the same `ROS_DOMAIN_ID` and must be on the same network.

---

## 7. Licence

Workspace scripts: MIT.
TurtleBot3 packages under `src/` are Apache-2.0 (ROBOTIS) — see each repo's own
`LICENSE`.
