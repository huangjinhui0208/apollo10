#!/usr/bin/env python3
"""Wait until ego pose/speed satisfy LidarDetection delay-injection arm criteria.

Reads /apollo/localization/pose (Cyber). Exits 0 on trigger, 2 on timeout,
1 on error, 130 on interrupt. Prints one TRIGGERED / TIMEOUT / ABORT line to stdout.
"""

from __future__ import print_function

import argparse
import math
import signal
import sys
import time


def parse_args():
    p = argparse.ArgumentParser(
        description="Arm wait: ego_x window + speed band for delay injection"
    )
    p.add_argument("--ego-x", type=float, default=255.0)
    p.add_argument("--ego-x-tol", type=float, default=0.5)
    p.add_argument("--speed-min", type=float, default=9.5)
    p.add_argument("--speed-max", type=float, default=10.5)
    p.add_argument(
        "--timeout",
        type=float,
        default=600.0,
        help="seconds to wait before giving up (0 = forever)",
    )
    p.add_argument(
        "--channel",
        default="/apollo/localization/pose",
        help="localization channel",
    )
    p.add_argument(
        "--crossing",
        choices=("any", "+x", "-x"),
        default="+x",
        help="+x: only fire when entering window from below (default for Phase B)",
    )
    p.add_argument(
        "--poll-hz",
        type=float,
        default=50.0,
        help="main-loop poll rate (callback still updates asynchronously)",
    )
    return p.parse_args()


class PoseWaiter(object):
    def __init__(self, args):
        self.args = args
        self.latest = None  # (wall_t, ego_x, ego_y, speed, msg_t)
        self.prev_x = None
        self.window_latched = False
        self.triggered = False
        self._stop = False

    def on_pose(self, msg):
        """Evaluate every localization sample in-callback to avoid missing the 1 m window."""
        if self.triggered or self._stop:
            return
        try:
            pose = msg.pose
            x = float(pose.position.x)
            y = float(pose.position.y)
            vx = float(pose.linear_velocity.x)
            vy = float(pose.linear_velocity.y)
            vz = float(getattr(pose.linear_velocity, "z", 0.0) or 0.0)
            speed = math.sqrt(vx * vx + vy * vy + vz * vz)
            msg_t = float(msg.header.timestamp_sec)
        except Exception as exc:  # pylint: disable=broad-except
            print("ABORT reason=pose_parse_error detail={}".format(exc), flush=True)
            self._stop = True
            return
        wall = time.time()
        self.latest = (wall, x, y, speed, msg_t)
        self._evaluate_sample(wall, x, y, speed, msg_t)

    def in_x_window(self, x):
        return abs(x - self.args.ego_x) <= self.args.ego_x_tol

    def speed_ok(self, speed):
        return self.args.speed_min <= speed <= self.args.speed_max

    def crossing_ok(self, prev_x, x):
        if self.args.crossing == "any":
            return self.in_x_window(x)
        if prev_x is None:
            return False
        lo = self.args.ego_x - self.args.ego_x_tol
        hi = self.args.ego_x + self.args.ego_x_tol
        if self.args.crossing == "+x":
            # Enter from below: previously strictly below window, now inside.
            return prev_x < lo and lo <= x <= hi
        # -x: enter from above
        return prev_x > hi and lo <= x <= hi

    def _evaluate_sample(self, wall, x, y, speed, msg_t):
        prev = self.prev_x
        just_crossed = self.crossing_ok(prev, x)

        if just_crossed:
            # Latched: once we enter the X window from the configured side,
            # keep trying speed gate until we leave the window.
            self.window_latched = True

        if self.in_x_window(x) and self.window_latched:
            if self.speed_ok(speed):
                print(
                    "TRIGGERED ego_x={:.6f} ego_y={:.6f} ego_speed={:.6f} "
                    "msg_time={:.6f} wall_time={:.6f} "
                    "target_x={:.3f} tol={:.3f} speed_band=[{:.3f},{:.3f}] "
                    "crossing={}".format(
                        x,
                        y,
                        speed,
                        msg_t,
                        wall,
                        self.args.ego_x,
                        self.args.ego_x_tol,
                        self.args.speed_min,
                        self.args.speed_max,
                        self.args.crossing,
                    ),
                    flush=True,
                )
                self.triggered = True
                self._stop = True
            elif just_crossed:
                print(
                    "WARN entered_x_window_but_speed_out_of_band "
                    "ego_x={:.6f} ego_speed={:.6f} "
                    "speed_band=[{:.3f},{:.3f}] (will retry while in window)".format(
                        x, speed, self.args.speed_min, self.args.speed_max
                    ),
                    flush=True,
                )
        elif not self.in_x_window(x):
            self.window_latched = False

        self.prev_x = x

    def check_trigger(self):
        return self.triggered


def main():
    args = parse_args()
    if args.ego_x_tol < 0:
        print("ABORT reason=invalid_tol", flush=True)
        return 1
    if args.speed_min > args.speed_max:
        print("ABORT reason=invalid_speed_band", flush=True)
        return 1

    try:
        from cyber.python.cyber_py3 import cyber
        from modules.common_msgs.localization_msgs.localization_pb2 import (
            LocalizationEstimate,
        )
    except Exception as exc:  # pylint: disable=broad-except
        print("ABORT reason=cyber_import_failed detail={}".format(exc), flush=True)
        return 1

    waiter = PoseWaiter(args)

    def _handle_sig(_signum, _frame):
        waiter._stop = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    cyber.init("lidar_det_delay_pose_wait")
    node = cyber.Node("lidar_det_delay_pose_wait")
    node.create_reader(args.channel, LocalizationEstimate, waiter.on_pose)

    print(
        "ARMED channel={} ego_x={:.3f}±{:.3f} speed=[{:.3f},{:.3f}] "
        "crossing={} timeout={}".format(
            args.channel,
            args.ego_x,
            args.ego_x_tol,
            args.speed_min,
            args.speed_max,
            args.crossing,
            args.timeout if args.timeout > 0 else "forever",
        ),
        flush=True,
    )

    t0 = time.time()
    period = 1.0 / max(args.poll_hz, 1.0)
    rc = 2
    try:
        while not waiter._stop:
            if waiter.check_trigger():
                rc = 0
                break
            if args.timeout > 0 and (time.time() - t0) >= args.timeout:
                latest = waiter.latest
                if latest is None:
                    print(
                        "TIMEOUT reason=no_pose_received after={:.1f}s".format(
                            time.time() - t0
                        ),
                        flush=True,
                    )
                else:
                    _w, x, y, speed, msg_t = latest
                    print(
                        "TIMEOUT ego_x={:.6f} ego_y={:.6f} ego_speed={:.6f} "
                        "msg_time={:.6f} waited={:.1f}s".format(
                            x, y, speed, msg_t, time.time() - t0
                        ),
                        flush=True,
                    )
                rc = 2
                break
            time.sleep(period)
        else:
            print("ABORT reason=signal", flush=True)
            rc = 130
    finally:
        cyber.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
