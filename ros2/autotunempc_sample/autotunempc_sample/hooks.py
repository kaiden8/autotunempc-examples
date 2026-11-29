"""Editable hooks. Leave the generated solver in mpc_node.py alone.

map_control_to_msg can return an AckermannDriveStamped or a PX4 TrajectorySetpoint.
The default returns the Twist or TwistStamped the node already filled.
ingest_custom_obstacles replaces or extends the discs from /obstacles and the costmap.
pre_command_safety_check runs last. Return a zero command to hold an e-stop.
"""

from __future__ import annotations


def map_control_to_msg(command, message, stamped):
    """Return the message to publish. `stamped` is true for TwistStamped."""

    return message


def ingest_custom_obstacles(obstacles, source=None):
    """Return the obstacle list. `source` is the ROS message, or None offline."""

    return obstacles


def pre_command_safety_check(command, state):
    """Return the command that will be published."""

    return command
