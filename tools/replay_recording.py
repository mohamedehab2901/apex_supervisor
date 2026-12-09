"""Step 8: replay one of Fatma's recordings through the real supervisor (no ROS).

    python tools/replay_recording.py <run folder> [--crash-bit 12]

The run folder is one of planning_package's runs (state_estimate.csv + obstacle_messages.csv).
Fatma's two streams come from the recording; the MPC, planning and backup are played as
healthy fakes, so every state change you see is caused by HER data.

Prints:
  1. the gaps between her messages (to tune state_silence_s and the obstacle limits),
  2. every state change with its reason,
  3. how long the supervisor spent in each state, and who drove.

The recordings have no publish time for the state stream, so a state message is taken to
arrive at its stamp (the "older than valid_for" check then never fires here).
"""
import argparse
import csv
import sys
from collections import Counter
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # run from the repo, no install

from apex_supervisor import flags as F                              # noqa: E402
from apex_supervisor.config import load_config                      # noqa: E402
from apex_supervisor.core import Inputs, Supervisor                 # noqa: E402
from apex_supervisor.state_machine import CarIn                     # noqa: E402

DT = 0.02          # 50 Hz, like the node
VALID_FOR_S = 0.05


def read(run):
    """Both streams as (arrival time [s], kind, row), in arrival order."""
    msgs = []
    with open(run / "state_estimate.csv", newline="") as f:
        for r in csv.DictReader(f):
            msgs.append((int(r["stamp_us"]) * 1e-6, "state", r))
    with open(run / "obstacle_messages.csv", newline="") as f:
        for r in csv.DictReader(f):
            msgs.append((int(r["stamp_us"]) * 1e-6 + float(r["latency_ms"]) * 1e-3, "obstacles", r))
    msgs.sort(key=lambda m: m[0])
    return msgs


def gaps(msgs, kind):
    t = [m[0] for m in msgs if m[1] == kind]
    d = sorted(b - a for a, b in zip(t, t[1:]))
    return len(t), d[len(d) // 2], d[int(len(d) * 0.99)], d[-1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--crash-bit", type=int, default=None)
    a = ap.parse_args()

    cfg = replace(load_config(), crash_bit=a.crash_bit)
    msgs = read(a.run)
    t0, t_end = msgs[0][0], msgs[-1][0]

    print(f"\n== {a.run.name}: {t_end - t0:.1f} s")
    print("\n-- gaps between Fatma's messages [s]       median     p99      max   (our limits)")
    n, med, p99, mx = gaps(msgs, "state")
    print(f"   /state_estimate   ({n:5d} msgs)   {med:8.3f} {p99:8.3f} {mx:8.3f}   silence {cfg.state_silence_s}")
    n, med, p99, mx = gaps(msgs, "obstacles")
    print(f"   /obstacles        ({n:5d} msgs)   {med:8.3f} {p99:8.3f} {mx:8.3f}   "
          f"late {cfg.obstacles_limited_s} / silent {cfg.obstacles_silence_s}")

    sup = Supervisor(cfg, t0)
    inp = Inputs()
    i, now = 0, t0
    time_in, drove, modes = Counter(), Counter(), Counter()
    print("\n-- state changes (t since start)")
    while now <= t_end:
        while i < len(msgs) and msgs[i][0] <= now:            # deliver what has arrived
            arrived, kind, r = msgs[i]
            if kind == "state":
                inp.estimate = F.EstimateIn(arrived, int(r["stamp_us"]) * 1e-6, VALID_FOR_S,
                                            int(r["mode"]), int(r["flags"]), True)
                inp.car = CarIn(float(r["vx_mps"]), 0.0, 0.0)  # line errors unknown here: taken as 0
                modes[int(r["mode"])] += 1
            else:
                inp.obstacles = F.ObstaclesIn(arrived, int(r["status"]))
            i += 1
        # healthy fakes: MPC, planning and backup always fresh
        inp.mpc = F.CommandIn(now, 0.0, 0.0)
        inp.backup_cmd = F.CommandIn(now, 0.0, 0.0)
        inp.backup_status = F.BackupIn(now, "DRIVING")
        inp.planning = F.PlanningIn(now, "OK", False, "OK")

        r = sup.tick(now, inp)
        if r.changed:
            print(f"   {now - t0:7.2f}  -> {r.state.name:9}  {r.reason}")
        time_in[r.state.name] += DT
        drove[r.choice.driver.value] += DT
        now += DT

    print("\n-- time in each state [s]")
    for name, t in time_in.most_common():
        print(f"   {name:9} {t:7.1f}")
    print("-- who drove [s]:  " + ",  ".join(f"{k} {v:.1f}" for k, v in drove.most_common()))
    names = {0: "INIT", 1: "OK", 2: "DEGRADED", 3: "LOST"}
    print("-- her modes:      " + ",  ".join(f"{names[k]} {v}" for k, v in sorted(modes.items())))


if __name__ == "__main__":
    main()
