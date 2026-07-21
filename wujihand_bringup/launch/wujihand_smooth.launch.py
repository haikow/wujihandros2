"""
wujihand_smooth.launch.py — same as wujihand.launch.py, but inserts a deadband
relay between the driver and robot_state_publisher so the rviz model stays still
when the hand is static.

The driver publishes its measured joint positions on `joint_states_raw`; the
deadband relay holds each angle constant while it stays within +/- deadband and
republishes on `joint_states`, which robot_state_publisher (and rviz) consume.

    driver --(joint_states_raw)--> deadband_relay --(joint_states)--> RSP --> rviz

Usage:
    ros2 launch wujihand_bringup wujihand_smooth.launch.py rviz:=true
    ros2 launch wujihand_bringup wujihand_smooth.launch.py rviz:=true deadband_deg:=1.0
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Add launch directory to path for local imports (same pattern as wujihand.launch.py)
sys.path.insert(0, os.path.dirname(__file__))
from common import spawn_robot_state_publisher, detect_handedness


def spawn_rviz(context):
    hand_name = LaunchConfiguration("hand_name").perform(context)
    wuji_description_dir = get_package_share_directory("wuji_description")
    hand_type = detect_handedness(hand_name) or "left"
    rviz_config = os.path.join(wuji_description_dir, "rviz", f"{hand_type}.rviz")
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            namespace=hand_name,
            arguments=["-d", rviz_config],
            output="screen",
        )
    ]


def generate_launch_description():
    hand_name_arg = DeclareLaunchArgument("hand_name", default_value="hand_0")
    serial_number_arg = DeclareLaunchArgument("serial_number", default_value="")
    hand_side_arg = DeclareLaunchArgument("hand_side", default_value="")
    publish_rate_arg = DeclareLaunchArgument("publish_rate", default_value="1000.0")
    filter_cutoff_freq_arg = DeclareLaunchArgument("filter_cutoff_freq", default_value="10.0")
    diagnostics_rate_arg = DeclareLaunchArgument("diagnostics_rate", default_value="10.0")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")
    deadband_arg = DeclareLaunchArgument(
        "deadband_deg",
        default_value="1.0",
        description="Deadband half-width in degrees. Keep >= ~0.6; lower values chatter.",
    )

    serial_number_str = ParameterValue(LaunchConfiguration("serial_number"), value_type=str)
    hand_side_str = ParameterValue(LaunchConfiguration("hand_side"), value_type=str)

    # Driver: publish measured positions on joint_states_raw instead of joint_states.
    driver_node = Node(
        package="wujihand_driver",
        executable="wujihand_driver_node",
        name="wujihand_driver",
        namespace=LaunchConfiguration("hand_name"),
        remappings=[("joint_states", "joint_states_raw")],
        parameters=[
            {
                "serial_number": serial_number_str,
                "hand_side": hand_side_str,
                "publish_rate": LaunchConfiguration("publish_rate"),
                "filter_cutoff_freq": LaunchConfiguration("filter_cutoff_freq"),
                "diagnostics_rate": LaunchConfiguration("diagnostics_rate"),
            }
        ],
        output="screen",
        emulate_tty=True,
    )

    # Deadband relay: joint_states_raw -> joint_states.
    deadband_relay_node = Node(
        package="wujihand_bringup",
        executable="deadband_relay.py",
        name="deadband_relay",
        namespace=LaunchConfiguration("hand_name"),
        remappings=[
            ("input", "joint_states_raw"),
            ("output", "joint_states"),
        ],
        parameters=[
            {"deadband_deg": ParameterValue(
                LaunchConfiguration("deadband_deg"), value_type=float)}
        ],
        output="screen",
    )

    # robot_state_publisher reads the smoothed joint_states, after driver is up.
    rsp_action = TimerAction(
        period=2.0, actions=[OpaqueFunction(function=spawn_robot_state_publisher)]
    )
    rviz_action = TimerAction(
        period=2.5,
        actions=[OpaqueFunction(function=spawn_rviz)],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            hand_name_arg,
            serial_number_arg,
            hand_side_arg,
            publish_rate_arg,
            filter_cutoff_freq_arg,
            diagnostics_rate_arg,
            rviz_arg,
            deadband_arg,
            driver_node,
            deadband_relay_node,
            rsp_action,
            rviz_action,
        ]
    )
