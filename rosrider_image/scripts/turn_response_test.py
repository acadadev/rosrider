#!/usr/bin/env python3
"""
turn_response_test.py - does the board deliver the turn rate it is asked for?

Puts the loop (or any card program) in IDLE with a 'stop' on /card/command,
waits until /program/state says IDLE, then drives a short step sequence on
/cmd_vel_joy (twist_mux priority 100) and compares each commanded turn rate
with /odom's measured one.

Default sequence (about 12 s, robot travels ~2.5 m forward in a zig-zag):
  forward at v with w = +0.3, -0.3, +0.5, -0.5, +1.0, -1.0 rad/s, 1.5 s each,
  then in place (v = 0) with w = +0.5, -0.5, +1.0, -1.0, 1.0 s each.
Per step it prints the mean measured w after skipping the first settle_sec
(motor lag), and the time until the measured w first reaches half the command.

Run on echo (domain 1), robot on the floor with room to drive ~3 m:
  ROS_DOMAIN_ID=1 python3 turn_response_test.py
  ROS_DOMAIN_ID=1 python3 turn_response_test.py --v 0.25 --step 1.5 --w 0.3 0.5 1.0 --spin 0.5 1.0
Ctrl+C stops the robot. The program stays IDLE afterwards: show the start card to resume.
"""
import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class TurnTest(Node):

    def __init__(self):
        super().__init__('turn_response_test')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        self.card_pub = self.create_publisher(String, '/card/command', 10)
        self.state = None
        self.odom = []          # (monotonic time, v, w)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(
            String, '/program/state', self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_odom(self, m):
        self.odom.append((time.monotonic(), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def on_state(self, m):
        self.state = m.data

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def hold(self, v, w, sec, rate=20.0):
        """Publish (v, w) at rate for sec; return the start time."""
        t0 = time.monotonic()
        nxt = t0
        while time.monotonic() < t0 + sec:
            self.send(v, w)
            nxt += 1.0 / rate
            while time.monotonic() < nxt:
                rclpy.spin_once(self, timeout_sec=max(0.0, nxt - time.monotonic()))
        return t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--v', type=float, default=0.25, help='forward speed for the turn steps (m/s)')
    ap.add_argument('--step', type=float, default=1.5, help='seconds per forward step')
    ap.add_argument('--w', type=float, nargs='*', default=[0.3, 0.5, 1.0],
                    help='turn rates for the forward steps, each tried + and -')
    ap.add_argument('--spin', type=float, nargs='*', default=[0.5, 1.0],
                    help='turn rates in place (v=0), each tried + and -; empty to skip')
    ap.add_argument('--spin_step', type=float, default=1.0)
    ap.add_argument('--settle', type=float, default=0.4, help='skip this long before averaging')
    ap.add_argument('--no_stop_card', action='store_true',
                    help='do not send stop / wait for IDLE (only if no card program runs)')
    a = ap.parse_args()

    rclpy.init()
    n = TurnTest()
    steps = []
    for w in a.w:
        steps += [(a.v, w, a.step), (a.v, -w, a.step)]
    for w in a.spin:
        steps += [(0.0, w, a.spin_step), (0.0, -w, a.spin_step)]

    try:
        # discovery over Wi-Fi takes a few seconds: wait for odom and the program state
        end = time.monotonic() + 15.0
        while time.monotonic() < end and (not n.odom or (n.state is None and not a.no_stop_card)):
            n.spin_for(0.1)
        if not a.no_stop_card:
            print(f'program state: {n.state}')
            if n.state is None or 'IDLE' not in n.state:
                print("sending 'stop' on /card/command, waiting for IDLE ...")
                for _ in range(3):
                    n.card_pub.publish(String(data='stop'))
                    n.spin_for(0.3)
                end = time.monotonic() + 10.0
                while time.monotonic() < end and (n.state is None or 'IDLE' not in n.state):
                    n.spin_for(0.1)
                if n.state is None or 'IDLE' not in n.state:
                    print(f'program did not go IDLE (state {n.state}), aborting')
                    return 1
            print(f'program state: {n.state}')
            n.spin_for(1.0)     # let the program's last zero commands pass

        if not n.odom:
            print('no /odom received, aborting (check ROS_DOMAIN_ID=1)')
            return 1

        total = sum(s[2] for s in steps)
        print(f'driving {len(steps)} steps, {total:.1f} s; Ctrl+C stops the robot')
        results = []
        for v, w, sec in steps:
            t0 = n.hold(v, w, sec)
            results.append((v, w, t0, t0 + sec))
        n.hold(0.0, 0.0, 0.6)       # stop cleanly before twist_mux times out

        print('\n  cmd_v  cmd_w | meas_v  meas_w  ratio | t to half w')
        for v, w, t0, t1 in results:
            win = [(t, ov, ow) for t, ov, ow in n.odom if t0 + a.settle <= t < t1]
            allw = [(t, ow) for t, _, ow in n.odom if t0 <= t < t1]
            if not win:
                print(f'  {v:5.2f}  {w:+5.2f} | no odom')
                continue
            mv = sum(x[1] for x in win) / len(win)
            mw = sum(x[2] for x in win) / len(win)
            reach = next((t - t0 for t, ow in allw if ow * w > 0 and abs(ow) >= abs(w) / 2), None)
            reach_s = f'{reach:.2f} s' if reach is not None else 'never'
            print(f'  {v:5.2f}  {w:+5.2f} | {mv:6.2f}  {mw:+6.2f}  {mw / w:5.2f} | {reach_s}')
        print('\nratio = measured / commanded turn rate (1.00 = delivers what the program asks)')
        print('the program stays IDLE: show the start card to resume')
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            n.send(0.0, 0.0)
            time.sleep(0.05)
        n.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
