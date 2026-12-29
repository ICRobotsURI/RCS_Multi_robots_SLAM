"""Run the controllers of many robots in ONE process.

One process = one DDS participant, instead of one per robot. That keeps ROS 2 discovery
manageable with 20-50 robots, also when the controllers run on a different computer
than Gazebo.

The controller classes are used unchanged (MotionSegment from motion_segment1.py,
MotionMemory from motion_memory.py). Each robot gets its own node, with the same remaps
that run_world.sh passes on the command line, use_sim_time, and its own log file
OUT/drift_log<ID>.csv.

    python3 -m my_create3_controller.multi_controller --n 20 --sim-seconds 720 --out DIR
        [--first 0] [--controller motion_segment|motion_memory] [--wait 600] [--verbose]

Stops by itself after --sim-seconds of sim time (from when all robots were found),
or with Ctrl+C. Robots are stopped (zero velocity) before exiting.
"""
import argparse
import importlib
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist

POLICIES = {
    "motion_segment": ("my_create3_controller.motion_segment1", "MotionSegment"),
    "motion_memory": ("my_create3_controller.motion_memory", "MotionMemory"),
}


class _RobotNodeArgs(Node):
    """Placed between the controller class and rclpy's Node (see make_robot_class):
    gives every robot node its own name, topic remaps and use_sim_time, without
    changing the controller code (which calls Node.__init__("motion_controller"))."""

    def __init__(self, node_name, **kwargs):
        ns = self._robot_ns
        super().__init__(
            f"{ns}_controller",
            cli_args=[
                "--ros-args",
                "-r", f"/cmd_vel_unstamped:=/{ns}/cmd_vel_unstamped",
                "-r", f"/hazard_detection:=/{ns}/hazard_detection",
                "-r", f"/odom:=/{ns}/odom",
                "-r", f"/sim_ground_truth_pose:=/{ns}/sim_ground_truth_pose",
                "-p", "use_sim_time:=true",
            ],
            use_global_arguments=False,
        )


def make_robot_class(base):
    class Robot(base, _RobotNodeArgs):
        def __init__(self, ns, log_path):
            self._robot_ns = ns
            self._log_path = log_path
            base.__init__(self)

        def init_csv(self):                 # write to OUT/drift_log<ID>.csv instead of ./drift_log.csv
            self.csv_file = self._log_path
            super().init_csv()

    return Robot


class Supervisor(Node):
    """Finds the robots and watches the sim clock."""

    def __init__(self):
        super().__init__("multi_controller_supervisor",
                         cli_args=["--ros-args", "-p", "use_sim_time:=true"],
                         use_global_arguments=False)
        self.sim_t = None
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)

    def on_clock(self, msg):
        self.sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9

    def missing(self, ids):
        topics = {name for name, _ in self.get_topic_names_and_types()}
        return [i for i in ids if f"/robot_{i}/odom" not in topics]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, required=True, help="number of robots in this process")
    ap.add_argument("--first", type=int, default=0, help="ID of the first robot (robot_<first> ...)")
    ap.add_argument("--sim-seconds", type=float, required=True)
    ap.add_argument("--out", required=True, help="folder for drift_log<ID>.csv")
    ap.add_argument("--controller", default="motion_segment", choices=sorted(POLICIES))
    ap.add_argument("--wait", type=float, default=600.0, help="wall seconds to wait for the robots")
    ap.add_argument("--verbose", action="store_true", help="keep the controllers' per-step prints")
    args = ap.parse_args()

    # Ctrl+C and kill (TERM) both end the run cleanly (robots stopped, logs closed).
    # Set explicitly: a process started in the background of a script inherits "ignore Ctrl+C".
    def _stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    ids =list(range(args.first, args.first + args.n))
    os.makedirs(args.out, exist_ok=True)
    logs = {i: os.path.join(args.out, f"drift_log{i}.csv") for i in ids}
    existing = [p for p in logs.values() if os.path.exists(p)]
    if existing:
        sys.exit(f"{existing[0]} already exists: use a new --out folder (logs are never overwritten)")

    mod_name, cls_name = POLICIES[args.controller]
    Robot = make_robot_class(getattr(importlib.import_module(mod_name), cls_name))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # keep our own handlers
    sup = Supervisor()
    ex = SingleThreadedExecutor()
    ex.add_node(sup)
    robots = []
    try:
        # 1. wait until every robot's odometry topic and the sim clock are visible
        deadline = time.time() + args.wait
        last_print = 0.0
        while True:
            ex.spin_once(timeout_sec=0.5)
            miss = sup.missing(ids)
            if not miss and sup.sim_t is not None:
                break
            if time.time() > deadline:
                sys.exit(f"gave up after {args.wait:.0f} s: missing {['robot_%d' % i for i in miss]}"
                         + ("" if sup.sim_t is not None else ", no /clock"))
            if time.time() - last_print > 10:
                print(f"waiting for {len(miss)} of {len(ids)} robots"
                      + ("" if sup.sim_t is not None else " and /clock"), flush=True)
                last_print = time.time()

        # 2. one controller node per robot, all in this process
        quiet = None
        if not args.verbose:                 # the controllers print every 0.1 s; silence that
            quiet = open(os.devnull, "w")
            sys.stdout = quiet
        for i in ids:
            r = Robot(f"robot_{i}", logs[i])
            robots.append(r)
            ex.add_node(r)
        print(f"started {len(robots)} {args.controller} controllers (robot_{ids[0]}..robot_{ids[-1]})",
              file=sys.stderr, flush=True)

        # 3. run for --sim-seconds of sim time
        t0 = sup.sim_t
        last_print = time.time()
        while rclpy.ok():
            ex.spin_once(timeout_sec=0.1)
            el = sup.sim_t - t0
            if time.time() - last_print > 10:
                print(f"sim time {el:6.0f} / {args.sim_seconds:.0f} s", file=sys.stderr, flush=True)
                last_print = time.time()
            if el >= args.sim_seconds:
                break
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
    finally:
        # stop the robots, then shut down
        for r in robots:
            try:
                r.cmd_pub.publish(Twist())
            except Exception:
                pass
        for r in robots:
            r.destroy_node()
        sup.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.stdout = sys.__stdout__
        for i in ids:
            p = logs[i]
            rows = sum(1 for _ in open(p)) - 1 if os.path.exists(p) else 0
            print(f"  robot_{i}: {rows} rows -> {p}")


if __name__ == "__main__":
    main()
