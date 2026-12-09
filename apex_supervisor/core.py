"""One full supervisor tick, without ROS: flags -> state machine -> switch.

node.py only fills an Inputs object from the ROS messages, calls Supervisor.tick()
50 times a second, and publishes what comes back.  Keeping the tick here means the
whole supervisor can be tested on any PC.
"""
from dataclasses import dataclass, field
from typing import List, Optional

from apex_supervisor import flags as F
from apex_supervisor.state_machine import CarIn, StateMachine
from apex_supervisor.states import State
from apex_supervisor.switch import Choice, Switch


@dataclass
class Inputs:
    """The latest message of every source (None = never received). node.py keeps it up to date."""
    estimate: Optional[F.EstimateIn] = None
    obstacles: Optional[F.ObstaclesIn] = None
    mpc: Optional[F.CommandIn] = None
    planning: Optional[F.PlanningIn] = None
    backup_cmd: Optional[F.CommandIn] = None
    backup_status: Optional[F.BackupIn] = None
    car: Optional[CarIn] = None
    kill_pressed: bool = False


@dataclass(frozen=True)
class TickResult:
    state: State                 # the state after this tick
    choice: Choice               # who drives + the command for /pre_drive
    changed: bool                # True if the state changed in this tick (log it)
    reason: str                  # why we are in this state
    requests: List[F.Request] = field(default_factory=list)   # every problem found this tick


class Supervisor:
    def __init__(self, cfg, now):
        self.cfg = cfg
        self.machine = StateMachine(cfg, now)
        self.switch = Switch(cfg)

    @property
    def state(self):
        return self.machine.state

    def tick(self, now, inp: Inputs, rearm=False):
        cfg = self.cfg
        before = self.machine.state

        # ① every source's flags -> requests
        requests = (F.fatma_estimate(cfg, now, inp.estimate)
                    + F.fatma_obstacles(cfg, now, inp.obstacles)
                    + F.marwan_mpc(cfg, now, inp.mpc)
                    + F.ehab_planning(cfg, now, inp.planning)
                    + F.fayrouz_backup(cfg, now, inp.backup_status, backup_driving=before == State.RECOVERY)
                    + F.kill_switch(inp.kill_pressed))

        # ② requests -> ONE state
        state = self.machine.update(now, requests, inp.car, rearm)

        # ③ state -> the command for /pre_drive (Omar's adapter -> /drive)
        choice = self.switch.choose(now, state, inp.mpc, inp.backup_cmd)

        return TickResult(state, choice, state != before, self.machine.reason, requests)
