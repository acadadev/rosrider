#!/usr/bin/env python3
"""
program_switcher.py - switch the duckiebot between programs with a card.

Listens on /card/command (words from card_commander.py) for program_<name> and
starts / stops the systemd services of that program:

    program_follow     stop carpet_driver_upstart, carpet_localization_upstart -> start
                       follow_upstart
    program_loop       stop follow_upstart -> start carpet_localization_upstart, wait until
                       it is active, then start carpet_driver_upstart (the mat's loop)

System words, each run as user can through sudo -n (rosrider_sysinit:
duckiebot/etc/sudoers.d/can-power allows exactly these commands):

    reboot             estop on the command topic, then sudo reboot
    poweroff           estop on the command topic, then sudo poweroff
    radio_off          radio silence: rosrider-radio off (rosrider_sysinit:
                       duckiebot/usr/local/sbin). Nothing in or out over Wi-Fi, the
                       link stays up; the running program goes on, the robot's nodes
                       still talk to each other. ssh, echo and the joystick are cut.
    radio_on           rosrider-radio on: back to normal. A reboot also ends it.

Every other word (start, stop, speed_*) is for the running program and ignored here.
A program that is already running is left alone. While a switch is in progress,
further program cards are ignored. The current program is published (latched) on
/program/active, e.g. "loop", "follow", "switching to follow", "failed: ...".

The node runs as user can, which may not start or stop system services by itself:
a polkit rule must allow exactly these units (rosrider_sysinit:
duckiebot/etc/polkit-1/rules.d/50-autobot-programs.rules).

Test without touching services:  --ros-args -p dry_run:=true
"""
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

# system word -> (command run with sudo -n, estop first: the robot stops before it goes)
RADIO = '/usr/local/sbin/rosrider-radio'
SYSTEM = {
    'reboot': (['/usr/sbin/reboot'], True),
    'poweroff': (['/usr/sbin/poweroff'], True),
    'radio_off': ([RADIO, 'off'], False),
    'radio_on': ([RADIO, 'on'], False),
}

# program -> (units to stop, units to start in this order)
PROGRAMS = {
    'follow': (['carpet_driver_upstart.service', 'carpet_localization_upstart.service'],
               ['follow_upstart.service']),
    'loop': (['follow_upstart.service'],
             ['carpet_localization_upstart.service', 'carpet_driver_upstart.service']),
}


class ProgramSwitcher(Node):

    def __init__(self):
        super().__init__('program_switcher')
        command_topic = self.declare_parameter('command_topic', '/card/command').value
        active_topic = self.declare_parameter('active_topic', '/program/active').value
        self.prefix = self.declare_parameter('prefix', 'program_').value
        self.dry_run = self.declare_parameter('dry_run', False).value
        self.active_timeout = self.declare_parameter('active_timeout_sec', 10.0).value

        self.lock = threading.Lock()
        self.busy = False
        self.active_pub = self.create_publisher(
            String, active_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, command_topic, self.on_command, 10)
        self.cmd_pub = self.create_publisher(String, command_topic, 10)
        self.estop_delay = self.declare_parameter('estop_delay_sec', 1.0).value
        self.sys_lock = threading.Lock()

        now = self.current_program()
        self.publish_active(now or 'none')
        self.get_logger().info(
            f'program_switcher: {command_topic} words {", ".join(self.prefix + p for p in PROGRAMS)}, '
            f'{", ".join(SYSTEM)}'
            f' | running now: {now or "none"}{" | DRY RUN" if self.dry_run else ""}')

    # ------------------------------------------------------------------ helpers

    def systemctl(self, *args, check=True):
        cmd = ['systemctl', '--no-ask-password', *args]
        if self.dry_run and args[0] in ('start', 'stop'):
            self.get_logger().info('dry run: ' + ' '.join(cmd))
            return ''
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if check and r.returncode != 0:
            raise RuntimeError(f'{" ".join(cmd)}: {(r.stderr or r.stdout).strip()}')
        return r.stdout.strip()

    def is_active(self, unit):
        return self.systemctl('is-active', unit, check=False) == 'active'

    def current_program(self):
        for name, (_, start) in PROGRAMS.items():
            if self.is_active(start[-1]):
                return name
        return None

    def publish_active(self, text):
        self.active_pub.publish(String(data=text))

    # ------------------------------------------------------------------ commands

    def on_command(self, msg):
        word = msg.data.strip().lower()
        if word in SYSTEM:
            threading.Thread(target=self.system, args=(word,), daemon=True).start()
            return
        if not word.startswith(self.prefix):
            return
        name = word[len(self.prefix):]
        if name not in PROGRAMS:
            self.get_logger().warn(f'unknown program "{name}" (known: {", ".join(PROGRAMS)})')
            return
        with self.lock:
            if self.busy:
                self.get_logger().info(f'{word}: a switch is in progress, ignored')
                return
            self.busy = True
        threading.Thread(target=self.switch, args=(name,), daemon=True).start()

    def switch(self, name):
        stop, start = PROGRAMS[name]
        try:
            if not self.dry_run and all(self.is_active(u) for u in start) \
                    and not any(self.is_active(u) for u in stop):
                self.get_logger().info(f'{name} is already running')
                self.publish_active(name)
                return
            self.get_logger().info(f'switching to {name}: stop {" ".join(stop)}, start {" ".join(start)}')
            self.publish_active(f'switching to {name}')
            t0 = time.monotonic()
            self.systemctl('stop', *stop)
            for unit in start:
                self.systemctl('start', unit)
                end = time.monotonic() + self.active_timeout
                while not self.dry_run and not self.is_active(unit):
                    if time.monotonic() > end:
                        raise RuntimeError(f'{unit} not active after {self.active_timeout:.0f} s')
                    time.sleep(0.2)
            self.get_logger().info(f'{name} running ({time.monotonic() - t0:.1f} s)')
            self.publish_active(name)
        except Exception as e:      # noqa: BLE001 - report any failure, keep listening
            self.get_logger().error(f'switch to {name} failed: {e}')
            self.publish_active(f'failed: {name}')
        finally:
            with self.lock:
                self.busy = False

    def system(self, word):
        '''One system word at a time; a reboot or poweroff stops the robot first.'''
        cmd, estop = SYSTEM[word]
        if not self.sys_lock.acquire(blocking=False):
            self.get_logger().info(f'{word}: another system command is running, ignored')
            return
        try:
            if estop:
                self.get_logger().warn(f'{word}: estop, then {" ".join(cmd)}')
                self.cmd_pub.publish(String(data='estop'))
                time.sleep(self.estop_delay)             # the program stops the wheels first
            else:
                self.get_logger().info(f'{word}: {" ".join(cmd)}')
            if self.dry_run:
                self.get_logger().info('dry run: sudo -n ' + ' '.join(cmd))
                return
            r = subprocess.run(['sudo', '-n', *cmd], capture_output=True, text=True, timeout=30)
            if r.returncode != 0:
                raise RuntimeError((r.stderr or r.stdout).strip())
            self.get_logger().info(f'{word}: done {r.stdout.strip()}')
        except Exception as e:      # noqa: BLE001 - report, keep listening
            self.get_logger().error(f'{word} failed: {e}')
        finally:
            self.sys_lock.release()


def main(args=None):
    rclpy.init(args=args)
    node = ProgramSwitcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
