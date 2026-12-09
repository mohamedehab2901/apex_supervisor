# apex_supervisor

One ROS 2 node decides who drives the APEX car: the MPC, the backup node, or nobody (stop).
Every team keeps its own checks; the supervisor only reads their flags, picks ONE of 7 states
(worst wins) and copies ONE command to its output.

```
MPC     /drive_proposed    -+
                              +-> supervisor -> /pre_drive -> adapter (Omar) -> /drive -> car
backup  /apex/backup/drive -+
```

> **Status: work in progress (Dec 2026).** Built and tested with fake teammates. Not yet run with
> the real nodes or on the car. Read "What is not final yet" before you build against it.

## States
| State | Who drives | When |
|---|---|---|
| STANDBY | nobody (zero) | at start / after a rearm, until everything is OK for 1 s |
| NOMINAL | MPC | all OK |
| LIMITED | MPC (planning slows to 2.0 m/s, 0.35 m from walls) | a small problem (late message, T6 WARN, ...) |
| RECOVERY | backup node | MPC silent / bad, localization lost, T6 FAIL, ... |
| SAFE_STOP | supervisor brakes | crash / spin / stall / off track, wrong track, no way past |
| STOPPED | nobody (zero) | after SAFE_STOP, car standing still; needs a rearm |
| ESTOP | nobody (zero) | kill switch; needs a rearm |

## Topics
| Direction | Topic | Type | From / to |
|---|---|---|---|
| in | `/state_estimate` | `apex_msgs/StateEstimate` | Fatma (perception) |
| in | `/obstacles/fused` | `apex_msgs/ObstacleArray` | Fatma (perception) |
| in | `/drive_proposed` | `ackermann_msgs/AckermannDriveStamped` | Marwan (MPC) |
| in | `/planning/status` | `apex_planning_msgs/PlanningStatus` | Ehab (planning) |
| in | `/apex/backup/drive` | `ackermann_msgs/AckermannDriveStamped` | Fayrouz (backup) |
| in | `/apex/backup/status` | `std_msgs/String` ("DRIVING" / "CREEPING" / "STOPPED") | Fayrouz (backup) |
| in | `/apex/kill_switch` | `std_msgs/Bool` | Embedded |
| out | `/pre_drive` | `ackermann_msgs/AckermannDriveStamped` (steering_angle + acceleration) | Omar's adapter |
| out | `/supervisor/state` | `std_msgs/String` (state name) | everyone |
| service | `/supervisor/rearm` | `std_srvs/Trigger` | a person, after STOPPED / ESTOP |

The MPC and the backup node do NOT listen to the supervisor to decide whether they drive: they always
publish, and the supervisor chooses which one goes to `/pre_drive`. Planning listens to
`/supervisor/state` only to slow down in LIMITED.

## What is not final yet
- **6 open decisions**, marked `TBD (decision N)` in `config/supervisor.yaml` (starting values in use):
  1. MPC silence limits (30 ms -> LIMITED, 100 ms -> RECOVERY) - Marwan
  2. LIMITED speed / wall margin (2.0 m/s, 0.35 m)
  3. `/state_estimate` silence check (on, 0.5 s -> RECOVERY)
  4. Who brakes in SAFE_STOP (`stop_by: supervisor`) - Marwan
  5. Rearm through the `/supervisor/rearm` service
  6. How the car starts from 0 m/s (the MPC needs >= 0.5 m/s) - Marwan
- **Fatma's flag bits** for CRASH / SPIN / STALL are proposed as bits 12 / 13 / 14 of
  `StateEstimate.flags`, waiting for her confirmation (`null` in the yaml = not checked yet).
- **Placeholder message types**: the backup topics, the kill switch and `/supervisor/state`
  use simple std / ackermann types until the team agrees on real ones.

## Build and run (ROS 2 Humble)
Needs two message packages built first:
- Fatma's `apex_msgs` (perception repo)
- `apex_planning_msgs`, from the planning repo
  ([Path-and-trajectory-planning](https://github.com/fayrouz-moharam/Path-and-trajectory-planning),
  branch `T7_obstacle_avoidance`, folder `ros/apex_planning_msgs`)

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash        # apex_msgs
source ~/planning_ws/install/setup.bash    # apex_planning_msgs
mkdir -p ~/sup_ws/src && cd ~/sup_ws/src
git clone https://github.com/mohamedehab2901/apex_supervisor.git
cd ~/sup_ws && colcon build --packages-select apex_supervisor
source install/setup.bash
ros2 run apex_supervisor supervisor
# options: --ros-args -p config_file:=/path/to/my.yaml -p output_topic:=/pre_drive
```
Rearm after STOPPED / ESTOP: `ros2 service call /supervisor/rearm std_srvs/srv/Trigger`

## Tests
- **Unit tests** (any PC, no ROS): `python -m pytest`
- **Live ROS test with fake teammates** (WSL / Ubuntu): `bash tools/run_fake_test.sh`
  (edit the workspace paths at its top). It drives the supervisor through NOMINAL, LIMITED,
  RECOVERY, back to NOMINAL, SAFE_STOP, STOPPED, rearm and ESTOP.
- **Replay a recording** of Fatma's: `python tools/replay_recording.py <run folder> [--crash-bit N]`

## Layout
| File | What |
|---|---|
| `apex_supervisor/flags.py` | each team's checks -> "I want state X because ..." |
| `apex_supervisor/state_machine.py` | the 7 states and the rules between them |
| `apex_supervisor/switch.py` | which command goes out (MPC / backup / brake / zero) |
| `apex_supervisor/core.py` | one tick: flags -> state machine -> switch |
| `apex_supervisor/node.py` | the ROS wrapper (the only file that imports ROS) |
| `config/supervisor.yaml` | every threshold in one place |
| `test/`, `tools/` | tests and the live / replay tools |
