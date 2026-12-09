"""The ROS 2 wrapper: topics in -> Supervisor.tick() at 50 Hz -> /pre_drive + /supervisor/state out.

The car listens to /drive, but we do NOT publish it: Omar's adapter turns our command into what
/drive expects (the same conversion he already applies to the MPC's commands) and publishes /drive.
  MPC     /drive_proposed    -+
                              +-> supervisor -> /pre_drive -> Omar's adapter -> /drive -> car
  backup  /apex/backup/drive -+

All the logic is in core.py (and flags / state_machine / switch). This file only:
  1. subscribes to every topic and copies the fields we need into core.Inputs,
  2. runs a timer that calls Supervisor.tick(),
  3. publishes the chosen command on /pre_drive (parameter output_topic) and the state on
     /supervisor/state,
  4. offers the /supervisor/rearm service, and logs every state change with its reason.

PLACEHOLDERS (marked "PLACEHOLDER" below) until the team agrees the formats:
  - /drive_proposed, /apex/backup/drive, /pre_drive : ackermann_msgs/AckermannDriveStamped
        (steering_angle + acceleration). Our output must have the SAME type as the MPC's
        /drive_proposed, so Omar's adapter converts it exactly like an MPC command.
  - /planning/status   : apex_planning_msgs/PlanningStatus (ours: T6, T7, track_hash, line errors)
  - /apex/backup/status: std_msgs/String "DRIVING" / "CREEPING" / "STOPPED"
  - /apex/kill_switch  : std_msgs/Bool
  - /supervisor/state  : std_msgs/String with the state name
"""
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped           # PLACEHOLDER (agreement 3)
from ament_index_python.packages import get_package_share_directory
from apex_msgs.msg import ObstacleArray, StateEstimate          # Fatma's messages (contract)
from rclpy.node import Node
from apex_planning_msgs.msg import PlanningStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from apex_supervisor import flags as F
from apex_supervisor.config import load_config
from apex_supervisor.core import Inputs, Supervisor
from apex_supervisor.state_machine import CarIn
from apex_supervisor.states import LATCHED


class SupervisorNode(Node):
    def __init__(self):
        super().__init__("apex_supervisor")

        # ---- config: the yaml installed with the package, unless a path is given
        default_yaml = get_package_share_directory("apex_supervisor") + "/config/supervisor.yaml"
        path = self.declare_parameter("config_file", default_yaml).value
        self.cfg = load_config(path)
        # our command goes to Omar's adapter, which publishes the real /drive for the car
        self.output_topic = self.declare_parameter("output_topic", "/pre_drive").value

        self.sup = Supervisor(self.cfg, self.now())
        self.inp = Inputs()
        self.rearm_pending = False
        # raw values kept until the tick (they combine two sources)
        self.est_msg = None          # Fatma's last StateEstimate
        self.est_received_s = None
        self.plan = None             # our last PlanningStatus
        self.plan_received_s = None
        self.backup_status_text = "DRIVING"   # until the backup says otherwise
        self.last_note = ""

        # ---- inputs
        self.create_subscription(StateEstimate, "/state_estimate", self.on_estimate, 10)
        self.create_subscription(ObstacleArray, "/obstacles/fused", self.on_obstacles, 10)
        self.create_subscription(AckermannDriveStamped, "/drive_proposed", self.on_mpc, 10)
        self.create_subscription(AckermannDriveStamped, "/apex/backup/drive", self.on_backup_cmd, 10)
        self.create_subscription(String, "/apex/backup/status", self.on_backup_status, 10)
        self.create_subscription(PlanningStatus, "/planning/status", self.on_planning, 10)
        self.create_subscription(Bool, "/apex/kill_switch", self.on_kill, 10)

        # ---- outputs
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.output_topic, 10)
        self.state_pub = self.create_publisher(String, "/supervisor/state", 10)
        self.create_service(Trigger, "/supervisor/rearm", self.on_rearm)

        self.create_timer(1.0 / self.cfg.rate_hz, self.tick)
        self.get_logger().info(f"supervisor up: {self.cfg.rate_hz} Hz, config {path}, "
                               f"command out on {self.output_topic}, state {self.sup.state.name}")

    def now(self):
        """The supervisor's clock in seconds (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ subscriptions: store, decide nothing
    def on_estimate(self, msg):
        self.est_msg, self.est_received_s = msg, self.now()

    def on_obstacles(self, msg):
        self.inp.obstacles = F.ObstaclesIn(self.now(), int(msg.status))

    def on_mpc(self, msg):
        self.inp.mpc = F.CommandIn(self.now(), float(msg.drive.steering_angle), float(msg.drive.acceleration))

    def on_backup_cmd(self, msg):
        self.inp.backup_cmd = F.CommandIn(self.now(), float(msg.drive.steering_angle),
                                          float(msg.drive.acceleration))
        self._update_backup_status()

    def on_backup_status(self, msg):
        self.backup_status_text = msg.data
        self._update_backup_status()

    def _update_backup_status(self):
        # the backup's "silence" = its COMMANDS stopping; its status text says why it stopped
        if self.inp.backup_cmd is not None:
            self.inp.backup_status = F.BackupIn(self.inp.backup_cmd.received_s, self.backup_status_text)

    def on_planning(self, msg):
        self.plan = msg
        self.plan_received_s = self.now()

    def on_kill(self, msg):
        self.inp.kill_pressed = bool(msg.data)

    def on_rearm(self, request, response):
        if self.sup.state not in LATCHED:
            response.success, response.message = False, f"refused: state is {self.sup.state.name}, nothing to rearm"
        elif self.inp.kill_pressed:
            response.success, response.message = False, "refused: kill switch still pressed"
        else:
            self.rearm_pending = True
            response.success, response.message = True, "rearm accepted: STANDBY at the next tick"
        self.get_logger().info(f"rearm request: {response.message}")
        return response

    # ------------------------------------------------------------ the 50 Hz tick
    def tick(self):
        now = self.now()
        self._fill_estimate_and_planning()

        r = self.sup.tick(now, self.inp, rearm=self.rearm_pending)
        self.rearm_pending = False

        # outputs
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.drive.steering_angle = r.choice.cmd.steer_rad
        out.drive.acceleration = r.choice.cmd.accel_mps2
        self.drive_pub.publish(out)
        self.state_pub.publish(String(data=r.state.name))

        # log: every state change, and every safety override of the switch
        if r.changed:
            self.get_logger().warn(f"-> {r.state.name}: {r.reason}  (driver {r.choice.driver.value})")
        if r.choice.note and r.choice.note != self.last_note:
            self.get_logger().warn(f"switch: {r.choice.note}")
        self.last_note = r.choice.note

    def _fill_estimate_and_planning(self):
        """Fatma's estimate and our planning status are combined here: the track check needs
        both track hashes, and the return checks need her speed + planning's line errors."""
        m, p = self.est_msg, self.plan
        if p is not None:
            self.inp.planning = F.PlanningIn(self.plan_received_s, p.t6, bool(p.t6_hard_fail), p.t7)
        if m is None:
            return
        our_hash = p.track_hash if p is not None else None
        self.inp.estimate = F.EstimateIn(
            received_s=self.est_received_s,
            stamp_s=m.stamp_us * 1e-6,             # her stamp, assumed on the same clock (check in step 7)
            valid_for_s=m.valid_for_ms * 1e-3,
            mode=int(m.mode), flags=int(m.flags),
            track_ok=our_hash is None or m.track_hash == our_hash)   # no planning yet: planning's silence acts
        # speed is always known; without planning the line errors are NaN -> return checks fail,
        # but the standstill check (SAFE_STOP -> STOPPED) still works
        self.inp.car = CarIn(float(m.vx_mps), float(p.ey_err_m) if p is not None else math.nan,
                             float(p.epsi_err_rad) if p is not None else math.nan)


def main():
    rclpy.init()
    node = SupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
