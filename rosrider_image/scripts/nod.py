#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

nod.py - the robot nods when it takes a card: it has no lamp, no LED, no speaker.

When card_commander publishes a word on /card/command and the robot is standing (odometry's
speed under still_v / still_w for still_sec), it turns a little on the spot and back:
nod_w for nod_sec, -nod_w for twice that, nod_w for nod_sec, then zeros. It ends where it
started, give or take the motors' slant. While driving it does not nod: the card's answer
is the change in how it drives.

  quiet_words (stop, estop): never answered with a move. A stop that comes in during a
  nod ends the nod at once (zeros), so nothing is ever delayed by it.

It drives cmd_vel_nod, a twist_mux input above the programs (cmd_vel_stack) and below
the joystick (rosrider_node/param/twist_mux.yaml): a program holding the robot still
with zeros (follow) is overridden for the nod, the joystick is not.
'''
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from events_executor import executor_for


class Nod(Node):

    def __init__(self):
        super().__init__('nod')
        p = lambda n, v: self.declare_parameter(n, v).value     # noqa: E731
        command_topic = p('command_topic', '/card/command')
        self.quiet = {w.strip().lower() for w in p('quiet_words', ['stop', 'estop'])}
        self.nod_w = p('nod_w', 2.5)              # rad/s: above the motors' weak band
        self.nod_sec = p('nod_sec', 0.12)         # one leg; the middle one is twice this
        self.still_v = p('still_v', 0.02)         # m/s
        self.still_w = p('still_w', 0.1)          # rad/s
        self.still_sec = p('still_sec', 0.5)      # standing this long before the card
        self.odom_max_age = p('odom_max_age_sec', 0.5)
        rate = p('rate', 20.0)

        self.pub = self.create_publisher(Twist, p('cmd_vel_topic', 'cmd_vel_nod'), 10)
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.on_odom, 10)
        self.create_subscription(String, command_topic, self.on_command, 10)
        self.last_odom = None                     # monotonic time of the last odometry
        self.moving_at = time.monotonic()         # last time it was not standing
        self.plan = []                            # (until, w) legs of the nod in progress
        self.zeros = 0                            # zeros still to send after a nod
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'nod: on {command_topic}, standing {self.still_sec}s; {self.nod_w} rad/s x '
            f'{self.nod_sec}s each way; quiet: {" ".join(sorted(self.quiet))}')

    def on_odom(self, msg):
        now = time.monotonic()
        t = msg.twist.twist
        if abs(t.linear.x) > self.still_v or abs(t.angular.z) > self.still_w:
            self.moving_at = now
        self.last_odom = now

    def standing(self, now):
        return (self.last_odom is not None and now - self.last_odom < self.odom_max_age
                and now - self.moving_at >= self.still_sec)

    def on_command(self, msg):
        word = msg.data.strip().lower()
        now = time.monotonic()
        if word in self.quiet:
            if self.plan:
                self.plan, self.zeros = [], 3
                self.get_logger().info(f'{word}: nod cut short')
            return
        if self.plan or not self.standing(now):
            return
        a, t = self.nod_w, self.nod_sec
        self.plan = [(now + t, a), (now + 3 * t, -a), (now + 4 * t, a)]
        self.get_logger().info(f'{word}: nod ({math.degrees(a * t):.0f} deg each way)')

    def tick(self):
        now = time.monotonic()
        while self.plan and now >= self.plan[0][0]:
            self.plan.pop(0)
            if not self.plan:
                self.zeros = 3
        if self.plan:
            msg = Twist()
            msg.angular.z = float(self.plan[0][1])
            self.pub.publish(msg)
            self.moving_at = now                  # our own move is not standing
        elif self.zeros:
            self.pub.publish(Twist())
            self.zeros -= 1


def main(args=None):
    rclpy.init(args=args)
    node = Nod()
    ex = executor_for(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
