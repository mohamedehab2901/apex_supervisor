"""Step 7: fake teammates for a live ROS 2 test of the supervisor.

Plays Fatma, Marwan, Planning, Fayrouz and the kill switch, runs one scripted story,
and checks at fixed moments what the supervisor publishes on /supervisor/state and /pre_drive.
Prints a PASS / FAIL table and exits with code 0 only if everything passed.

Run it with tools/run_fake_test.sh (it starts the supervisor with crash_bit = 12).
"""
import sys

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from apex_msgs.msg import ObstacleArray, StateEstimate
from rclpy.node import Node
from apex_planning_msgs.msg import PlanningStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

CRASH_BIT = 12
TRACK = "fake0123456789ab"
MPC_CMD = (0.20, 1.0)        # steer, accel the fake MPC sends
BACKUP_CMD = (-0.10, 0.5)    # steer, accel the fake backup sends
BRAKE_ACCEL = -3.0

# The story: at time t (s since the fakes started) change the world ...
EVENTS = [
    (4.0, "mpc dies", dict(mpc_alive=False)),
    (6.0, "mpc comes back", dict(mpc_alive=True)),
    (9.0, "crash bit set", dict(flags=1 << CRASH_BIT)),
    (9.5, "crash bit clears, car stands", dict(flags=0, speed=0.0)),
    (12.0, "person rearms", dict(rearm=True)),
    (12.1, "car rolls again", dict(speed=1.5)),
    (14.5, "kill switch", dict(kill=True)),
]
# ... and at time t the supervisor must show this state and this command (steer, accel)
CHECKS = [
    (0.5, "STANDBY", (0.0, 0.0)),
    (2.0, "NOMINAL", MPC_CMD),
    (4.3, "RECOVERY", BACKUP_CMD),
    (6.6, "RECOVERY", BACKUP_CMD),       # MPC back, but return checks need 1 s
    (7.6, "NOMINAL", MPC_CMD),
    (9.2, "SAFE_STOP", (MPC_CMD[0], BRAKE_ACCEL)),   # brake keeps the last steering
    (10.5, "STOPPED", (0.0, 0.0)),
    (11.8, "STOPPED", (0.0, 0.0)),       # latched
    (12.4, "STANDBY", (0.0, 0.0)),
    (13.8, "NOMINAL", MPC_CMD),
    (14.8, "ESTOP", (0.0, 0.0)),
]
END_S = 15.5


class Fakes(Node):
    def __init__(self):
        super().__init__("fake_teammates")
        self.w = dict(mpc_alive=True, flags=0, speed=1.5, kill=False)
        self.t0 = self.t()
        self.events, self.checks, self.results = list(EVENTS), list(CHECKS), []
        self.seen_state, self.seen_cmd = None, None

        self.est = self.create_publisher(StateEstimate, "/state_estimate", 10)
        self.obs = self.create_publisher(ObstacleArray, "/obstacles/fused", 10)
        self.mpc = self.create_publisher(AckermannDriveStamped, "/drive_proposed", 10)
        self.bdrive = self.create_publisher(AckermannDriveStamped, "/apex/backup/drive", 10)
        self.bstat = self.create_publisher(String, "/apex/backup/status", 10)
        self.plan = self.create_publisher(PlanningStatus, "/planning/status", 10)
        self.kill = self.create_publisher(Bool, "/apex/kill_switch", 10)
        self.rearm = self.create_client(Trigger, "/supervisor/rearm")
        self.create_subscription(String, "/supervisor/state", self.on_state, 10)
        self.create_subscription(AckermannDriveStamped, "/pre_drive", self.on_cmd, 10)

        self.create_timer(0.01, self.fast)       # 100 Hz: estimate
        self.create_timer(0.02, self.medium)     # 50 Hz: commands, story, checks
        self.create_timer(0.1, self.slow)        # 10 Hz: obstacles, planning, backup status, kill

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        self.seen_state = msg.data

    def on_cmd(self, msg):
        self.seen_cmd = (round(msg.drive.steering_angle, 3), round(msg.drive.acceleration, 3))

    # -------------------------------------------------------------- publishers
    def fast(self):
        m = StateEstimate()
        m.header.stamp = self.get_clock().now().to_msg()
        m.stamp_us = m.publish_us = self.get_clock().now().nanoseconds // 1000
        m.track_hash, m.mode, m.valid_for_ms = TRACK, StateEstimate.MODE_OK, 50
        m.flags, m.vx_mps = self.w["flags"], self.w["speed"]
        self.est.publish(m)

    def medium(self):
        if self.w["mpc_alive"]:
            self.mpc.publish(self.drive(*MPC_CMD))
        self.bdrive.publish(self.drive(*BACKUP_CMD))
        self.story()

    def slow(self):
        o = ObstacleArray()
        o.header.stamp = self.get_clock().now().to_msg()
        o.track_hash, o.status = TRACK, ObstacleArray.STATUS_OK
        self.obs.publish(o)
        s = PlanningStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.t6, s.t6_hard_fail, s.t7, s.track_hash = "OK", False, "OK", TRACK
        s.ey_err_m = s.epsi_err_rad = 0.05
        s.wall_margin_m, s.v_cap_mps = 0.25, 6.0
        self.plan.publish(s)
        self.bstat.publish(String(data="DRIVING"))
        self.kill.publish(Bool(data=self.w["kill"]))

    def drive(self, steer, accel):
        d = AckermannDriveStamped()
        d.header.stamp = self.get_clock().now().to_msg()
        d.drive.steering_angle, d.drive.acceleration = steer, accel
        return d

    # -------------------------------------------------------------- story + checks
    def story(self):
        t = self.t() - self.t0
        while self.events and t >= self.events[0][0]:
            _, what, change = self.events.pop(0)
            self.get_logger().info(f"t={t:5.2f}  EVENT: {what}")
            if change.pop("rearm", False):
                self.rearm.call_async(Trigger.Request()).add_done_callback(
                    lambda f: self.get_logger().info(f"rearm answer: {f.result().message}"))
            self.w.update(change)
        while self.checks and t >= self.checks[0][0]:
            at, state, cmd = self.checks.pop(0)
            ok = self.seen_state == state and self.seen_cmd == tuple(round(c, 3) for c in cmd)
            self.results.append((at, state, cmd, self.seen_state, self.seen_cmd, ok))
        if t >= END_S:
            raise SystemExit

    def report(self):
        print("\n  t [s]  expected            got                              ")
        for at, state, cmd, got_s, got_c, ok in self.results:
            print(f"  {at:5.1f}  {state:9} {str(cmd):14}  {str(got_s):9} {str(got_c):16}  {'PASS' if ok else 'FAIL'}")
        passed = sum(r[-1] for r in self.results)
        print(f"\n  {passed} / {len(CHECKS)} checks passed")
        return passed == len(CHECKS)


def main():
    rclpy.init()
    node = Fakes()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    ok = node.report()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
