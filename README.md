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

**Verified working.** The whole pipeline was run end to end on this setup on
2026-12-09: SLAM built the map, `map_saver_cli` wrote it, Nav2 loaded it, AMCL
localised, and the robot drove itself to two different goals (finishing 0.07 m
and 0.17 m away, both `SUCCEEDED`). You can reproduce that check in one command
with `./scripts/test_pipeline.sh`.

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
│   ├── 2_slam.sh              ← start SLAM (+ RViz)
│   ├── 3_teleop.sh            ← drive by keyboard to build the map
│   ├── 4_save_map.sh          ← write the map into maps/
│   ├── 5_navigate.sh          ← Nav2 on the saved map  (--auto-pose available)
│   ├── 6_send_goal.sh         ← send a goal from the CLI instead of RViz
│   │
│   ├── explore.py             ← wall-follower: maps the arena without driving
│   ├── set_initial_pose.py    ← scripted "2D Pose Estimate"
│   ├── nav_goal_test.py       ← localise, send one goal, report the outcome
│   └── test_pipeline.sh       ← ★ runs all of the above headless, prints PASS/FAIL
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
git clone https://github.com/VarunManikonda/TurtleBot3.git turtlebot3_ws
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

### 2.8 Verify everything in one command

Before working through the pipeline by hand, confirm the whole stack actually
works on your machine:

```bash
cd ~/turtlebot3_ws
./scripts/test_pipeline.sh
```

It runs the real stack headless — Gazebo, Cartographer, `map_saver_cli`, Nav2,
AMCL — explores for about three minutes, then sends a genuine `NavigateToPose`
goal and prints **PASS** only if the robot actually arrived. Takes roughly eight
minutes and needs no display and no driving. Your `maps/` is left untouched
unless you pass `--save-map`.

Logs from a failed run are kept in the scratch directory it names, so
`nav2.log` and `slam.log` are there to read.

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

**Or let it drive itself.** `explore.py` is a wall-follower that covers the
arena without anyone at the keyboard — useful when you just want a map:

```bash
python3 ~/turtlebot3_ws/scripts/explore.py 170     # seconds
```

That is how `maps/map.pgm` in this repo was built: 170 seconds of wall
following gave a closed outer wall, all four inner cylinders, and 39% unknown
cells (the unreachable area outside the arena).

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

> script: `./scripts/5_navigate.sh` · `./scripts/5_navigate.sh --auto-pose`

> ### ⚠ Set the initial pose promptly — there is a time limit
>
> This is the single most confusing failure in the whole pipeline, and it is
> worth understanding before it bites you.
>
> `global_costmap` will not activate until the `map` → `base_link` transform
> exists. AMCL only publishes that transform **after** it receives an initial
> pose. If none arrives in time, the costmap gives up:
>
> ```
> Failed to activate global_costmap because transform from base_link to map
>   did not become available before timeout
> Failed to bring up all requested nodes. Aborting bringup.
> ```
>
> `lifecycle_manager_navigation` then stops, leaving `bt_navigator` and
> `planner_server` stuck in `inactive`. Every goal you send afterwards is
> refused with `Action server is inactive. Rejecting the goal.` — **and setting
> the pose at that point does not help.** AMCL localises happily, which makes it
> look like everything is fine, but navigation stays dead.
>
> **Prevention:** click `2D Pose Estimate` promptly after Nav2 starts, or use
> `./scripts/5_navigate.sh --auto-pose`, which sets it for you.
>
> **Recovery once it has happened:** restart Nav2. Nothing else fixes it. Check
> with `ros2 lifecycle get /bt_navigator` — `active [3]` is healthy,
> `inactive [2]` means you hit this.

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

**The goal has to be inside the map**, or the planner rejects it:

```
GridBased plugin failed to plan from (2.35, 0.62) to (-1.80, -0.50):
  "Goal Coordinates of(-1.800000, -0.500000) was outside bounds"
```

The map frame's origin is **wherever the robot stood when SLAM started**, not
the Gazebo world origin, so coordinates that look reasonable in Gazebo can sit
outside it. Check the bounds your map actually covers:

```bash
python3 - <<'EOF'
import yaml
m = yaml.safe_load(open('maps/map.yaml'))
ox, oy, _ = m['origin']; r = m['resolution']
h = open('maps/map.pgm','rb').read()[:40].split()
w, hh = int(h[1]), int(h[2])
print(f'x: {ox:.2f} .. {ox+w*r:.2f}   y: {oy:.2f} .. {oy+hh*r:.2f}')
EOF
```

Or let `nav_goal_test.py` localise and navigate for you:

```bash
python3 scripts/nav_goal_test.py 1.8 0.45
```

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
# then in RViz, PROMPTLY: 2D Pose Estimate, then Nav2 Goal
#   (slow on the pose estimate and Nav2 aborts bringup -- see step 5)
```

Hands-off equivalent, no RViz clicking:

```bash
./scripts/1_bringup_sim.sh                 # terminal 1
./scripts/2_slam.sh                        # terminal 2
python3 scripts/explore.py 170             # terminal 3 -- drives itself
./scripts/4_save_map.sh                    # terminal 4
# Ctrl+C terminals 2 and 3
./scripts/5_navigate.sh --auto-pose        # terminal 2
python3 scripts/nav_goal_test.py 1.8 0.45  # terminal 3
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

Every entry below is a failure actually hit while testing this workspace, not a
guess.

| Symptom | Cause / fix |
|---|---|
| `KeyError: 'TURTLEBOT3_MODEL'` | `export TURTLEBOT3_MODEL=burger` in that terminal |
| Map stays blank in RViz | `use_sim_time:=True` was omitted from the SLAM launch |
| Gazebo opens empty, no robot | `GZ_SIM_RESOURCE_PATH` not set — source `install/setup.bash`, not just `/opt/ros/jazzy` |
| `map_saver_cli` times out | SLAM is not running, or `/map` not yet published — wait, then retry |
| **`Action server is inactive. Rejecting the goal.`** | The big one. The initial pose arrived too late and Nav2 aborted bringup. **Restart Nav2** — setting the pose now will not help. See the warning in step 5. |
| `ros2 topic echo /map` prints nothing | `/map` uses `TRANSIENT_LOCAL` durability; a default subscriber is QoS-incompatible and silently receives nothing. Use `--qos-durability transient_local --qos-reliability reliable`. SLAM is probably fine. |
| `"Goal Coordinates of(x, y) was outside bounds"` | The goal is outside the saved map. The map frame starts where SLAM started, not at the Gazebo origin. See step 6. |
| `ros2 node list` shows nodes that are dead | Stale daemon cache. `ros2 daemon stop && ros2 daemon start`. |
| Robot never moves after a Nav2 Goal | `2D Pose Estimate` was never set, so AMCL is unlocalised. Check `ros2 lifecycle get /bt_navigator` — if it says `inactive [2]`, you hit the bringup-abort above instead. |
| Robot spins or drifts off the path | laser does not match the map; re-set the pose estimate, or remap |
| `/cmd_vel` publishes do nothing | On Jazzy `/cmd_vel` is **`geometry_msgs/msg/TwistStamped`**, not `Twist`. Check with `ros2 topic info /cmd_vel`. The bundled teleop already handles this. |
| Cartographer warns `"imu_link" ... does not exist` | Harmless on the burger model; mapping still works. |
| Nav2 lifecycle nodes stay `unconfigured` | stale nodes from an earlier run: `pkill -f nav2_` and relaunch |
| Both SLAM and Nav2 running at once | Both publish `/map` and the `map`→`odom` transform and will fight. Stop SLAM before starting Nav2. |
| Other machines' robots appear | set the same `ROS_DOMAIN_ID` everywhere, or pick an unused one |
| `package not found` after a build | `source ~/turtlebot3_ws/install/setup.bash` in the new terminal |
| `ModuleNotFoundError: No module named 'rclpy'` | Running `python3 -I` (isolated mode) strips `PYTHONPATH`. Drop `-I`, and source the workspace. |

### Checking the health of a running stack

```bash
ros2 lifecycle get /bt_navigator      # want: active [3]
ros2 lifecycle get /planner_server    # want: active [3]
ros2 lifecycle get /amcl              # want: active [3]
ros2 topic echo /amcl_pose --once --qos-durability transient_local
```

If `bt_navigator` is `inactive [2]` while `amcl` is `active [3]`, that is the
bringup-abort described in step 5. Restart Nav2.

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
