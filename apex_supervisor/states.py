"""The 7 supervisor states, how bad each one is, and who drives the car in each.

Plain Python, no ROS.
"""
from enum import Enum, IntEnum


class State(IntEnum):
    """The 7 states. The number is the severity: a bigger number = worse.

    IntEnum lets us compare states (State.SAFE_STOP > State.LIMITED is True)
    and pick the worst one with max().
    """
    STANDBY = 0    # not armed yet, or just rearmed: nobody drives
    NOMINAL = 1    # normal racing: the MPC drives
    LIMITED = 2    # warning: the MPC drives, Planning sends a slower reference
    RECOVERY = 3   # MPC failed or localization LOST: the backup node drives
    SAFE_STOP = 4  # danger (crash, spin, stall...): the supervisor brakes
    STOPPED = 5    # stood still after SAFE_STOP: zero command, LATCHED
    ESTOP = 6      # kill switch: zero command, LATCHED


class Driver(Enum):
    """Whose command the switch copies to /pre_drive."""
    MPC = "mpc"        # Marwan's command from /drive_proposed
    BACKUP = "backup"  # Fayrouz's command from /apex/backup/drive
    BRAKE = "brake"    # the supervisor's own brake command
    ZERO = "zero"      # the supervisor's own zero command (car stays still)


# Who drives in each state (the table on page 2 of the plan).
DRIVER = {
    State.STANDBY: Driver.ZERO,
    State.NOMINAL: Driver.MPC,
    State.LIMITED: Driver.MPC,
    State.RECOVERY: Driver.BACKUP,
    State.SAFE_STOP: Driver.BRAKE,
    State.STOPPED: Driver.ZERO,
    State.ESTOP: Driver.ZERO,
}

# States only a person can leave (by rearming).
LATCHED = frozenset({State.STOPPED, State.ESTOP})


def worst(requests):
    """Rule 1, "worst wins": return the worst of the states the flags ask for.

    requests: any list of State values, one per flag that was checked.
    If nothing asks for anything, all is fine -> NOMINAL.
    """
    return max(requests, default=State.NOMINAL)
