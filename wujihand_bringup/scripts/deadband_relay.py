#!/usr/bin/env python3
"""
deadband_relay.py — Freeze rviz jitter for a static WujiHand.

The wujihand_driver publishes the *measured* joint positions. When the hand is
still, each joint sensor still shows ~0.1 deg (up to ~0.2-0.3 deg on the distal
finger joints) of slow low-frequency drift. This is normal sensor noise, but in
rviz it looks like a constant shimmer.

Because the drift is low-frequency, a low-pass filter cannot remove it without
adding lag. A *deadband* (hysteresis) does: the displayed angle for a joint is
held constant and only snaps to a new value once the measured angle moves more
than `deadband_deg`. Small sensor noise is frozen; real motion passes through.

Wiring: subscribe to the driver's raw joint_states, republish the deadbanded
values, and point robot_state_publisher at the republished topic.

    driver --(joint_states_raw)--> deadband_relay --(joint_states)--> RSP --> rviz

Run standalone (no rebuild needed):
    python3 deadband_relay.py --ros-args -r __ns:=/hand_0 \
        -r input:=joint_states_raw -r output:=joint_states \
        -p deadband_deg:=0.3
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class DeadbandRelay(Node):
    def __init__(self):
        super().__init__("deadband_relay")
        # Deadband half-width in degrees. A joint's displayed angle is held until
        # the measured angle moves more than this. 0.3 deg freezes the observed
        # static noise while staying well below any real finger motion.
        # 1.0 deg fully freezes the observed static drift (measured envelope is
        # ~0.3-0.5 deg on most joints, up to ~2 deg peak-to-peak on the distal
        # thumb/pinky joints) and is negligible against real finger motion, which
        # spans 10-90 deg. Do NOT set this below ~0.6 deg: if the deadband is not
        # comfortably larger than the per-sample sensor step (~0.24 deg here) the
        # hysteresis chatters and makes the jitter worse instead of better.
        self.declare_parameter("deadband_deg", 1.0)
        self.deadband = math.radians(
            self.get_parameter("deadband_deg").get_parameter_value().double_value
        )

        # Held (displayed) position per joint name.
        self._held = {}

        # Match the driver / robot_state_publisher, which both use SensorDataQoS
        # (BEST_EFFORT). Using the wrong reliability here silently drops messages.
        self.pub = self.create_publisher(JointState, "output", qos_profile_sensor_data)
        self.sub = self.create_subscription(
            JointState, "input", self._on_msg, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"deadband_relay up: deadband={math.degrees(self.deadband):.3f} deg, "
            f"'{self.resolve_topic_name('input')}' -> '{self.resolve_topic_name('output')}'"
        )

    def _on_msg(self, msg: JointState):
        out = JointState()
        out.header = msg.header  # keep the driver's timestamp / frame
        out.name = list(msg.name)
        held_positions = []
        for name, pos in zip(msg.name, msg.position):
            held = self._held.get(name)
            if held is None:
                held = pos
            else:
                # Snap-to-EDGE hysteresis: hold constant while the measurement
                # stays within +/- deadband; once it leaves the band, move the
                # held value only up to the near edge (pos -/+ deadband). Snapping
                # to the edge (not to pos) avoids the catch-up chatter that a
                # snap-to-pos deadband produces on a continuously drifting signal.
                d = pos - held
                if d > self.deadband:
                    held = pos - self.deadband
                elif d < -self.deadband:
                    held = pos + self.deadband
            self._held[name] = held
            held_positions.append(held)
        out.position = held_positions
        # Pass effort/velocity through untouched (rviz ignores them; other
        # consumers may want the raw values).
        out.velocity = list(msg.velocity)
        out.effort = list(msg.effort)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DeadbandRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
