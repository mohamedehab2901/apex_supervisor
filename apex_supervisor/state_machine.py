"""Step ② of every tick: all the requests -> ONE state, following the 4 rules.

Plain Python, no ROS.
  Rule 1  worst wins, at once         (a worse request is obeyed in the same tick)
  Rule 2  going back up is slow       (only after clean_time_s without the problem)
  Rule 3  STOPPED and ESTOP latched   (only a person's rearm leaves them)
  Rule 4  RECOVERY -> NOMINAL special (only when the return checks hold for return_ok_time_s)
Plus: SAFE_STOP -> STOPPED once the car stands still, and LIMITED for too long -> RECOVERY.
"""
from dataclasses import dataclass
from typing import Optional

from apex_supervisor.states import LATCHED, State


@dataclass(frozen=True)
class CarIn:
    """Where the car is, from Fatma's /state_estimate (None if we have no estimate)."""
    speed_mps: float      # vx, signed
    ey_err_m: float       # e_y - e_y_ref: distance from the racing line
    epsi_rad: float       # heading error to the racing line


class StateMachine:
    def __init__(self, cfg, now):
        self.cfg = cfg
        self.state = State.STANDBY   # every start is STANDBY: nobody drives until all is OK
        self.since = now             # when we entered this state
        self.reason = "start-up"     # why we are in this state (for the log)
        self._true_since = {}        # timers for "this has been true for X s" (see _held)

    # ------------------------------------------------------------ the one public call
    def update(self, now, requests, car: Optional[CarIn] = None, rearm=False):
        """One tick. requests = every Request from flags.py; rearm = a person pressed rearm.
        Returns the state to use now."""
        cfg = self.cfg
        worst_req = max(requests, key=lambda r: r.state, default=None)
        want = worst_req.state if worst_req else State.NOMINAL
        why = worst_req.reason if worst_req else "all OK"
        s = self.state

        # kill switch beats everything, in every state
        if want == State.ESTOP and s != State.ESTOP:
            return self._go(now, State.ESTOP, why)

        # Rule 3: latched states only leave by a person's rearm (and the kill switch released)
        if s in LATCHED:
            if rearm and want != State.ESTOP:
                return self._go(now, State.STANDBY, "rearmed by a person")
            return s

        # SAFE_STOP: never back up; only -> STOPPED once the car stands still
        if s == State.SAFE_STOP:
            still = car is not None and abs(car.speed_mps) < cfg.standstill_speed_mps
            if self._held(now, "still", still) >= cfg.standstill_time_s:
                return self._go(now, State.STOPPED, "car stands still")
            return s

        # STANDBY: arm only when NOTHING asks for anything, for clean_time_s
        if s == State.STANDBY:
            if self._held(now, "clean", want == State.NOMINAL) >= cfg.clean_time_s:
                return self._go(now, State.NOMINAL, "armed: all OK")
            return s

        # ---- driving states: NOMINAL, LIMITED, RECOVERY ----
        # Rule 1: worse -> at once (danger always goes through SAFE_STOP)
        if want >= State.SAFE_STOP:
            return self._go(now, State.SAFE_STOP, why)
        if want > s:
            return self._go(now, want, why)

        # a warning that never clears
        if s == State.LIMITED and now - self.since > cfg.limited_max_s:
            return self._go(now, State.RECOVERY, f"LIMITED for more than {cfg.limited_max_s} s")

        # Rule 4: RECOVERY leaves only through the return checks, straight to NOMINAL
        if s == State.RECOVERY:
            if self._held(now, "return", want == State.NOMINAL and self._back_on_line(car)) >= cfg.return_ok_time_s:
                return self._go(now, State.NOMINAL, "return checks OK: MPC drives again")
            return s

        # Rule 2: LIMITED -> NOMINAL only after clean_time_s
        if self._held(now, "clean", want < s) >= cfg.clean_time_s:
            return self._go(now, want, f"clean for {cfg.clean_time_s} s")
        return s

    # ------------------------------------------------------------ helpers
    def _back_on_line(self, car):
        """Return checks on the car itself (the other 3 -- localization OK, T6 OK, MPC publishing --
        are already in the requests: 'want == NOMINAL')."""
        cfg = self.cfg
        return (car is not None
                and abs(car.ey_err_m) < cfg.return_max_ey_m
                and abs(car.epsi_rad) < cfg.return_max_epsi_rad
                and car.speed_mps >= cfg.return_min_speed_mps)

    def _held(self, now, name, condition):
        """How long `condition` has been true without a break (0 when it is false now)."""
        if not condition:
            self._true_since.pop(name, None)
            return 0.0
        start = self._true_since.setdefault(name, now)
        return now - start

    def _go(self, now, new, reason):
        """Change state; every timer starts again from zero in the new state."""
        self.state, self.since, self.reason = new, now, reason
        self._true_since.clear()
        return new
