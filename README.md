# apex_supervisor

One node decides who drives the APEX car: the MPC, the backup node, or nobody (stop).

- **In:** every team's flags (`/state_estimate`, `/drive_proposed`, `/control/status`,
  `/planning/status` (PlanningStatus: T6/T7, track, line errors), `/apex/backup/drive`, `/apex/backup/status`).
  Needs Fatma's `apex_msgs` and our `apex_planning_msgs` (planning repo, `ros/`) built and sourced.
- **Inside:** read the flags -> pick ONE of 7 states (worst wins) -> the switch.
- **Out:** `/pre_drive` (the chosen command) and `/supervisor/state`.
  Omar's adapter converts `/pre_drive` into the car's `/drive`, like it does for MPC commands.

```
MPC     /drive_proposed    -+
                              +-> supervisor -> /pre_drive -> adapter (Omar) -> /drive -> car
backup  /apex/backup/drive -+
```

Design: `APEX_Supervisor_Simple_Plan.pdf` (planning repo, `docs/`).

## Layout
| File | What |
|---|---|
| `apex_supervisor/` | the code; everything except `node.py` is plain Python (no ROS) |
| `config/supervisor.yaml` | every threshold in one place |
| `test/` | pytest tests, run without ROS |

## Run the tests (any PC)
```
python -m pytest
```
