#!/usr/bin/env python3
"""
card_commander.py - turn AprilTag "command cards" into words on /card/command.

Reads /detections (apriltag_msgs/AprilTagDetectionArray) from apriltag_ros,
maps card IDs to command words and publishes them as std_msgs/String:

    card 500 -> 'start'      card 501 -> 'stop'      (set in the launch file; cards are 500+)

Rules:
  - only exact codes (hamming == 0) with decision_margin >= min_margin count
  - a card must be seen confirm_frames times in a row (gap < max_gap_sec)
    'stop' / 'estop' need only stop_confirm_frames (a false stop is harmless)
    hold_words (default 'reboot', 'poweroff', 'radio_off') must also be held in view hold_sec
  - one command per showing: the card must leave the view for rearm_sec
    before it can fire again (holding it up does not repeat)
  - min_interval_sec between any two commands (stop/estop ignore this)
  - if a stop and another card confirm together, stop wins

/card/command is reliable + volatile (NOT latched): an old 'start' must never
be replayed to a program that starts later.

Test without the robot moving:
  ros2 topic echo /card/command
"""
import time

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from rclpy.node import Node
from std_msgs.msg import String

STOP_WORDS = ('estop', 'stop')   # highest priority first


class CardState:

    def __init__(self):
        self.count = 0          # consecutive sightings
        self.first_seen = -1e9  # monotonic time of the first of them
        self.last_seen = -1e9   # monotonic time of last sighting
        self.armed = True       # may fire on this showing


class CardCommander(Node):

    def __init__(self):
        super().__init__('card_commander')

        def p(name, default):
            return self.declare_parameter(name, default).value

        detections_topic = p('detections_topic', '/detections')
        command_topic = p('command_topic', '/card/command')
        self.family = str(p('family', '36h11'))             # '' = any family
        card_ids = list(p('card_ids', [500, 501]))
        card_commands = list(p('card_commands', ['start', 'stop']))
        self.min_margin = float(p('min_margin', 50.0))
        self.confirm_frames = int(p('confirm_frames', 3))
        self.stop_confirm_frames = int(p('stop_confirm_frames', 1))
        self.max_gap = float(p('max_gap_sec', 0.6))
        self.rearm_sec = float(p('rearm_sec', 1.0))
        self.min_interval = float(p('min_interval_sec', 2.0))
        self.hold_words = [str(w).strip().lower() for w in p('hold_words', ['reboot', 'poweroff', 'radio_off'])]
        self.hold_sec = float(p('hold_sec', 1.5))
        self.floor_tags = floor_tags = int(p('floor_tag_count', 64))   # 16 rows x 4 cols

        if len(card_ids) != len(card_commands):
            raise ValueError(f'card_ids ({len(card_ids)}) and card_commands '
                             f'({len(card_commands)}) must have the same length')

        self.table = {}
        for cid, word in zip(card_ids, card_commands):
            cid, word = int(cid), str(word).strip().lower()
            if not word:
                raise ValueError(f'card {cid} has an empty command word')
            if cid in self.table:
                raise ValueError(f'card id {cid} is listed twice')
            if 0 <= cid < floor_tags:
                self.get_logger().warn(
                    f'card {cid} is inside the floor tag range 0..{floor_tags - 1}: '
                    f'it will fire whenever the robot drives over that floor tag')
            self.table[cid] = word

        self.state = {cid: CardState() for cid in self.table}
        self.last_fire = -1e9
        self.unknown_seen = set()

        self.cmd_pub = self.create_publisher(String, command_topic, 10)
        self.create_subscription(AprilTagDetectionArray, detections_topic, self.on_detections, 10)
        self.create_timer(0.1, self.rearm)

        cards = ', '.join(f'{cid} -> {w}' for cid, w in sorted(self.table.items()))
        self.get_logger().info(
            f'card_commander started\n'
            f'  {detections_topic} -> {command_topic}\n'
            f'  family={self.family or "any"} cards: {cards}\n'
            f'  min_margin={self.min_margin} confirm_frames={self.confirm_frames} '
            f'(stop {self.stop_confirm_frames}) max_gap={self.max_gap}s '
            f'rearm={self.rearm_sec}s min_interval={self.min_interval}s, '
            f'{" ".join(self.hold_words)} held {self.hold_sec}s')

    # ------------------------------------------------------------------ input

    def on_detections(self, msg):
        now = time.monotonic()

        seen = set()
        for d in msg.detections:
            if self.family and self.family not in d.family:
                continue
            if d.hamming != 0 or d.decision_margin < self.min_margin:
                continue
            if d.id not in self.table:
                if d.id >= self.floor_tags and d.id not in self.unknown_seen:   # not floor, not mapped
                    self.unknown_seen.add(d.id)
                    self.get_logger().info(f'tag {d.id} seen but not mapped to a command')
                continue
            seen.add(d.id)

        ready = []
        for cid in seen:
            st = self.state[cid]
            if now - st.last_seen > self.max_gap:
                st.count = 0
            if st.count == 0:
                st.first_seen = now
            st.count += 1
            st.last_seen = now
            word = self.table[cid]
            need = self.stop_confirm_frames if word in STOP_WORDS else self.confirm_frames
            if word in self.hold_words and now - st.first_seen < self.hold_sec:
                continue                         # held up long enough? not yet
            if st.armed and st.count >= need:
                ready.append(cid)

        if ready:
            self.fire(ready, now)

    def fire(self, ready, now):
        # stop words first (estop before stop), then lowest id for a stable choice
        def rank(cid):
            word = self.table[cid]
            return (STOP_WORDS.index(word) if word in STOP_WORDS else len(STOP_WORDS), cid)

        cid = min(ready, key=rank)
        word = self.table[cid]
        if word not in STOP_WORDS and now - self.last_fire < self.min_interval:
            return   # too soon; stays armed, fires once the interval has passed

        self.cmd_pub.publish(String(data=word))
        self.state[cid].armed = False
        self.last_fire = now
        self.get_logger().info(f'card {cid} -> "{word}"')

    # ------------------------------------------------------------------ timer

    def rearm(self):
        now = time.monotonic()
        for st in self.state.values():
            if now - st.last_seen > self.rearm_sec:
                st.count = 0
                st.armed = True


def main(args=None):
    rclpy.init(args=args)
    node = CardCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
