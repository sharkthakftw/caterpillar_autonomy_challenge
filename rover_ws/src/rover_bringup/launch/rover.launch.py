"""Start the whole rover control stack (+ the camera stream as a separate process).

    ros2 launch rover_bringup rover.launch.py
    ros2 launch rover_bringup rover.launch.py dry_run:=true          # no I2C, logs pulses
    ros2 launch rover_bringup rover.launch.py video_host:=192.168.0.100   # laptop IP changed
    ros2 launch rover_bringup rover.launch.py video:=false           # control only
    ros2 launch rover_bringup rover.launch.py config_dir:=/home/dev/rover_config
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def video_process(context):
    """Camera H264 passthrough -> MPEG-TS -> raw UDP to MediaMTX on the laptop."""
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    if arg("video").strip().lower() != "true":
        return []
    caps = f"video/x-h264,width={arg('video_width')},height={arg('video_height')},framerate=30/1"
    cmd = ["gst-launch-1.0", "-q",
           "v4l2src", f"device={arg('video_device')}", "do-timestamp=true", "!",
           caps, "!",
           "h264parse", "config-interval=-1", "!",
           "mpegtsmux", "alignment=7", "!",
           "udpsink", f"host={arg('video_host')}", f"port={arg('video_port')}",
           "sync=false", "async=false"]
    return [ExecuteProcess(cmd=cmd, name="video_stream", output="screen",
                           respawn=True, respawn_delay=2.0)]   # camera hiccup -> restart


def make_nodes(context):
    cfg = LaunchConfiguration("config_dir").perform(context)
    dry = LaunchConfiguration("dry_run").perform(context).strip().lower()

    def node(package, executable, name, yaml, extra=None):
        params = [os.path.join(cfg, yaml)]
        if extra:
            params.append(extra)
        return Node(package=package, executable=executable, name=name,
                    parameters=params, output="screen", emulate_tty=True)

    hw_extra = {"dry_run": dry == "true"} if dry in ("true", "false") else None
    return [
        node("rover_hardware", "hardware_interface", "hardware_interface",
             "hardware_interface.yaml", hw_extra),
        node("drive_controller", "drive_controller", "drive_controller", "drive_controller.yaml"),
        node("arm_controller", "arm_controller", "arm_controller", "arm_controller.yaml"),
        node("rover_teleop", "teleop_bridge", "teleop_bridge", "teleop.yaml"),
    ]


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("rover_bringup"), "config")
    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value=default_cfg,
                              description="folder holding the four *.yaml files"),
        DeclareLaunchArgument("dry_run", default_value="",
                              description="true/false overrides hardware_interface.yaml; "
                                          "empty = use the yaml value"),

        # ---- camera stream (separate process, not a ROS node)
        DeclareLaunchArgument("video", default_value="true",
                              description="start the camera UDP stream"),
        DeclareLaunchArgument("video_host", default_value="192.168.0.100",
                              description="laptop IP running MediaMTX"),
        DeclareLaunchArgument("video_port", default_value="9000"),
        DeclareLaunchArgument("video_device", default_value="/dev/v4l/by-id/usb-NOVATEK_DEMO1_966800000000100-video-index0",
                              description="tip: use the stable /dev/v4l/by-id/...-video-index0 path"),
        DeclareLaunchArgument("video_width", default_value="1280"),
        DeclareLaunchArgument("video_height", default_value="720"),

        OpaqueFunction(function=video_process),
        OpaqueFunction(function=make_nodes),
    ])
