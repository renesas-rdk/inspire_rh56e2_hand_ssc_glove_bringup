#!/usr/bin/env python3
# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Fake replacement for ``tactile_glove_state_broadcaster`` for use in mock /
simulation mode.

The real broadcaster (``state_interfaces_broadcaster/StateInterfacesBroadcaster``)
publishes two topics under ``/tactile_glove_state_broadcaster/``:

* ``names``  — ``control_msgs/Keys``           (transient-local) — interface names
* ``values`` — ``control_msgs/Float64Values``  (~50 Hz)           — interface values

The real broadcaster publishes ``names`` exactly once at activation and relies
on TRANSIENT_LOCAL durability so late subscribers still receive it. In
practice some Foxglove panels (e.g. Raw Messages) recreate their subscription
when panels are toggled or when the publish panel sends a message and lose the
cached value. To make the dev/visualisation experience robust this fake node
additionally re-publishes ``names`` at a low rate (~1 Hz). Real consumers are
unaffected — they simply receive the same message repeatedly.

In mock mode the underlying ros2_control mock components produce only zeros, so
the contact bits are never asserted and downstream Foxglove visualisations
(force-sensor cubes) never light up. This node mirrors the broadcaster topics
1:1 but lets contact bits be driven from a single command topic so a developer
can trigger the visualisation from the Foxglove publish panel.

Command topic
-------------
``/fake_tactile_glove_contact`` (``std_msgs/Float64MultiArray``)

The ``data`` array is interpreted in the order::

    [thumb, index, middle, ring, pinky, palm]

Each element is a contact value (0.0 = released, 1.0 = touched). Any value
> 0.5 is treated as touched. Missing trailing entries default to 0.0; extra
entries are ignored.

All other published interfaces (``amplitude``, ``i``, ``q``) remain zero.
"""

from typing import Dict, List

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from control_msgs.msg import Float64Values, Keys
from std_msgs.msg import Float64MultiArray
from rclpy.executors import ExternalShutdownException


# Order is meaningful: it matches the publish-panel data-array order documented
# above. ``aux`` is intentionally omitted because the mounted hand only has 6
# downstream sensor cubes; its interfaces still get published as zero so the
# topic shape matches the real broadcaster.
COMMAND_PADS: List[str] = ['thumb', 'index', 'middle', 'ring', 'pinky', 'palm']
ALL_PADS: List[str] = COMMAND_PADS + ['aux']
INTERFACES: List[str] = ['contact', 'amplitude', 'i', 'q']

PUBLISH_RATE_HZ: float = 10.0
NAMES_REPUBLISH_RATE_HZ: float = 1.0


class FakeTactileGloveBroadcaster(Node):
    """Republishes the ``tactile_glove_state_broadcaster`` topic shape with
    contact bits driven from ``/fake_tactile_glove_contact``."""

    def __init__(self) -> None:
        super().__init__('fake_tactile_glove_broadcaster')

        self.declare_parameter('topic_prefix', '/tactile_glove_state_broadcaster')
        self.declare_parameter('command_topic', '/fake_tactile_glove_contact')
        self.declare_parameter('publish_rate_hz', PUBLISH_RATE_HZ)
        self.declare_parameter('names_republish_rate_hz', NAMES_REPUBLISH_RATE_HZ)

        topic_prefix = self.get_parameter('topic_prefix').value.rstrip('/')
        command_topic = self.get_parameter('command_topic').value
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        names_republish_rate_hz = float(
            self.get_parameter('names_republish_rate_hz').value
        )

        self._names: List[str] = [
            f'glove_pad_{pad}/{iface}' for pad in ALL_PADS for iface in INTERFACES
        ]
        self._index: Dict[str, int] = {n: i for i, n in enumerate(self._names)}
        self._values: List[float] = [0.0] * len(self._names)

        # Publishers
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._names_pub = self.create_publisher(
            Keys, f'{topic_prefix}/names', latched,
        )
        self._values_pub = self.create_publisher(
            Float64Values, f'{topic_prefix}/values', 50,
        )

        # Subscriber
        self.create_subscription(
            Float64MultiArray, command_topic, self._on_contact_command, 10,
        )

        # Latch the names message once, and also re-publish it periodically so
        # Foxglove panels that drop their subscription (Raw Messages after a
        # layout switch, publish-panel triggers, etc.) reliably re-acquire it.
        self._names_msg = Keys()
        self._names_msg.keys = list(self._names)
        self._publish_names()

        # Periodic values publish.
        period = 1.0 / max(publish_rate_hz, 1.0)
        self.create_timer(period, self._publish_values)

        if names_republish_rate_hz > 0.0:
            names_period = 1.0 / names_republish_rate_hz
            self.create_timer(names_period, self._publish_names)

        self.get_logger().info(
            f"Publishing fake tactile glove state on '{topic_prefix}/{{names,values}}'. "
            f"Listening for contact commands on '{command_topic}' "
            f"(order: {COMMAND_PADS})."
        )

    def _on_contact_command(self, msg: Float64MultiArray) -> None:
        # Reset all contact bits, then apply incoming values in order.
        for pad in ALL_PADS:
            self._values[self._index[f'glove_pad_{pad}/contact']] = 0.0
        for pad, raw in zip(COMMAND_PADS, list(msg.data)[: len(COMMAND_PADS)]):
            value = 1.0 if float(raw) > 0.5 else 0.0
            self._values[self._index[f'glove_pad_{pad}/contact']] = value

    def _publish_values(self) -> None:
        msg = Float64Values()
        msg.values = list(self._values)
        self._values_pub.publish(msg)

    def _publish_names(self) -> None:
        self._names_pub.publish(self._names_msg)


def main() -> None:
    rclpy.init()
    node = FakeTactileGloveBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
