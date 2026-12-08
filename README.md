# apex_supervisor

One node decides who drives the APEX car: the MPC, the backup node, or nobody (stop).

- **In:** every team's flags (`/state_estimate`, `/drive_proposed`, `/control/status`,
  Planning's T6/T7, `/apex/backup/drive`, `/apex/backup/status`).
- **Inside:** read the flags -> pick ONE of 7 states (worst wins) -> the switch.
- **Out:** `/drive` (only the supervisor publishes it) and `/supervisor/state`.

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
