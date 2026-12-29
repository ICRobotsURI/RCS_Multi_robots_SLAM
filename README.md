# RCS Multi-Robot SLAM: large multi-robot simulation runs

Scripts for running **20–50 iRobot Create 3 robots** in Gazebo on one computer.

The simulation and the robot controllers are started separately, in two terminals:

- `run_sim.sh` starts Gazebo and spawns the robots.
- `run_controllers.sh` drives them and records the logs.

All robot controllers run in **one process**, which keeps ROS 2 light with many robots.

Each run produces one `drift_log<ID>.csv` per robot in the same format as
`run_world.sh`, so the logs go into the existing SLAM pipeline unchanged.

## Files

| File | Purpose |
|---|---|
| `scripts/run_sim.sh` | Starts Gazebo and spawns N robots (5 at a time). Prints `READY`, then the real-time factor every 30 s. Runs until Ctrl+C |
| `scripts/run_controllers.sh` | Waits until all N robots are up, runs their controllers for a given sim time, stops them and saves the logs |
| `my_create3_controller/multi_controller.py` | Runs the controllers of all robots in one process. Started by `run_controllers.sh` |

## Requirements
- Ubuntu 24.04, ROS 2 Jazzy
- **Gazebo Harmonic** (Gazebo Sim 8), the Gazebo version paired with ROS 2 Jazzy.
  Other versions (Garden, Ionic, Gazebo Classic 11) don't work with these packages.
- iRobot Create 3 simulation packages
- `create3_lite_sim` (lite worlds and launch files) and `my_create3_controller` in `~/create3_ws/src`

### Installing Gazebo and the Create 3 packages

With ROS 2 Jazzy already installed ([install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)):

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz                       # Gazebo Harmonic + ROS 2 bridge
sudo apt install ros-jazzy-irobot-create-gz-bringup \
                 ros-jazzy-irobot-create-msgs           # Create 3 robot, plugins and messages
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic itself, so no separate Gazebo install is needed.

Check it:

```bash
source /opt/ros/jazzy/setup.bash
gz sim --version            # should print: Gazebo Sim, version 8.x
```

## Installation
```bash
cp scripts/run_sim.sh scripts/run_controllers.sh ~/create3_ws/scripts/
cp my_create3_controller/multi_controller.py \
   ~/create3_ws/src/my_create3_controller/my_create3_controller/

cd ~/create3_ws && source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select my_create3_controller --symlink-install
```

`multi_controller.py` imports the controller classes from `my_create3_controller`,
so it must sit inside that package.

## Usage

Open two terminals.

**Terminal 1: simulation.** Spawn points are `"x,y"` pairs, one per robot, in free
space and at least 1 m apart.

```bash
cd ~/create3_ws/scripts
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
SPAWN="2.32,5.93 -11.73,-10.73 -5.97,2.32 ..." bash run_sim.sh intel_lite 30
```

Wait for `READY: 30 robots`.

**Terminal 2: controllers.** This example runs 720 s of sim time.

```bash
cd ~/create3_ws/scripts
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CONTROLLER=motion_memory bash run_controllers.sh 30 720 ~/create3_ws/runs/intel_mem_30_run1
```

It stops by itself when the time is up, and stops the robots before exiting.

**Terminal 1:** press Ctrl+C to close Gazebo.

`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keeps the robots' topics on your own
computer, so nothing goes out on your home network. Use it in both terminals.

## Options

| Variable / argument | Script | Default | Meaning |
|---|---|---|---|
| `WORLD`, `N` (arguments) | `run_sim.sh` | – | World name (e.g. `intel_lite`) and number of robots |
| `SPAWN` | `run_sim.sh` | 5 points for `room_a` | Spawn points `"x,y x,y ..."`; at least N points |
| `HEADLESS` | `run_sim.sh` | `true` | `false` opens the Gazebo window (much slower with many robots) |
| `BATCH` | `run_sim.sh` | `5` | Robots spawned together before waiting for their odometry |
| `LOG_DIR` | `run_sim.sh` | `runs/sim_<world>_<time>` | Where Gazebo and spawn output is written |
| `N`, `SIM_SECONDS`, `OUT_DIR` (arguments) | `run_controllers.sh` | `OUT_DIR` = `runs/ctrl_<controller>_<N>_<time>` | Number of robots, sim seconds to run, log folder |
| `CONTROLLER` | `run_controllers.sh` | `motion_segment` | `motion_segment` (bump-and-turn) or `motion_memory` (memory-based exploration) |
| `PROCS` | `run_controllers.sh` | `1` | Split the robots over several processes if one can't keep up |
| `ROS_DOMAIN_ID_RECORD` | both | `78` | ROS domain. Must be the same in both terminals |

`multi_controller.py` can also be started directly:

```bash
python3 -m my_create3_controller.multi_controller --n 20 --first 0 \
    --sim-seconds 720 --out DIR --controller motion_memory [--wait 600] [--verbose]
```

## Output

`OUT_DIR/drift_log<ID>.csv`, one per robot:

```
collision_id, time, odom_x, odom_y, odom_yaw, gt_x, gt_y, gt_yaw, L, FL, F, FR, R
```

- `time` is sim time.
- `gt_*` is the ground-truth pose.
- `L … R` are the bumper one-hot columns.

Copy the logs to wherever the SLAM pipeline reads them (`log_data.py` reads
`~/create3_ws/new_drift_log/drift_log0..19.csv`).

`OUT_DIR` must be new or empty, so existing logs are never overwritten.

## Performance tips

- **Gazebo is the bottleneck.** Run headless and use the lite worlds (`intel_lite`, not `intel`).
- Gazebo physics mostly uses one CPU core, so a CPU with high single-core speed helps most.
- Watch the real-time factor that `run_sim.sh` prints. Above about 0.2 is usable: the
  controllers run on sim time, so a slow simulation only makes the run take longer.
  Example: 720 s of sim time at 0.25 takes about 48 minutes.
- Start with 20 robots, check the real-time factor, then go up to 30 and 50.

## Troubleshooting

| Problem | Likely cause |
|---|---|
| `run_controllers.sh` keeps printing `waiting for N of N robots` | `run_sim.sh` isn't `READY` yet, or the two terminals use different `ROS_DOMAIN_ID_RECORD` / `ROS_AUTOMATIC_DISCOVERY_RANGE` |
| `no odometry from robot_X` in `run_sim.sh` | Spawn point inside or too close to a wall, or the sim is overloaded. See `LOG_DIR/spawn_X.txt` |
| Robots jump or `Detected jump back in time` warnings | Two simulations on the same ROS domain. Run only one at a time (also not `run_world.sh` in parallel) |
| `... already exists: use a new --out folder` | `OUT_DIR` already has logs. Choose a new folder |
| Very slow simulation | Gazebo window open, too many robots for the CPU, or a heavy (non-lite) world |
