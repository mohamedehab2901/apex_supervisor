"""Step ③ of every tick: the state -> the ONE command that goes on /pre_drive.

Plain Python, no ROS.  The switch never changes a controller's command: it copies
the MPC's or the backup's as it is, or sends the supervisor's own brake / zero.

DriveCmd (steering + acceleration) is a placeholder: it has the same fields as the MPC's
command, because Omar's adapter converts our output exactly like an MPC command.
node.py converts it to / from the real ROS message.
"""
from dataclasses import dataclass
from typing import Optional

from apex_supervisor.flags import CommandIn, age, marwan_mpc
from apex_supervisor.states import DRIVER, Driver, State


@dataclass(frozen=True)
class DriveCmd:
    """What goes on /pre_drive (then Omar's adapter -> /drive)."""
    steer_rad: float
    accel_mps2: float


@dataclass(frozen=True)
class Choice:
    """The switch's answer: who drives, the command, and a note when a safety rule overrode the table."""
    driver: Driver
    cmd: DriveCmd
    note: str = ""


class Switch:
    def __init__(self, cfg):
        self.cfg = cfg
        self.last_steer_rad = 0.0     # the last steering we sent: the brake keeps it

    def choose(self, now, state: State, mpc: Optional[CommandIn], backup: Optional[CommandIn]):
        cfg = self.cfg
        driver = DRIVER[state]        # the table from step 1
        note = ""

        # Decision 4: stop_by = controller -> in SAFE_STOP the MPC brakes itself (it reads
        # /supervisor/state), but only while it is healthy; otherwise the supervisor brakes.
        if state == State.SAFE_STOP and cfg.stop_by == "controller":
            if self._mpc_healthy(now, mpc):
                driver = Driver.MPC
            else:
                note = "stop_by=controller, but the MPC is not healthy: supervisor brakes"

        # Safety net: never copy a command that is missing or too old -> brake instead.
        # (flags.py already changes the state when a controller goes silent; this only
        #  covers the tick in between.)
        if driver == Driver.MPC and age(now, mpc) > cfg.mpc_recovery_s:
            driver, note = Driver.BRAKE, "MPC command missing / too old: brake"
        if driver == Driver.BACKUP and age(now, backup) > cfg.backup_silence_s:
            driver, note = Driver.BRAKE, "backup command missing / too old: brake"

        cmd = self._command(driver, mpc, backup)
        self.last_steer_rad = cmd.steer_rad
        return Choice(driver, cmd, note)

    # ------------------------------------------------------------ helpers
    def _command(self, driver, mpc, backup):
        if driver == Driver.MPC:
            return DriveCmd(mpc.steer_rad, mpc.accel_mps2)            # copied, unchanged
        if driver == Driver.BACKUP:
            return DriveCmd(backup.steer_rad, backup.accel_mps2)      # copied, unchanged
        if driver == Driver.BRAKE:
            # brake hard, keep the steering we had: turning the wheels straight at speed
            # in a curve could send the car into the wall
            return DriveCmd(self.last_steer_rad, -self.cfg.brake_decel_mps2)
        return DriveCmd(0.0, 0.0)                                     # ZERO: wheels straight, no drive

    def _mpc_healthy(self, now, mpc):
        """Fresh and valid: flags.py has no complaint about it except, at most, 'late'."""
        return all(r.state < State.RECOVERY for r in marwan_mpc(self.cfg, now, mpc))
