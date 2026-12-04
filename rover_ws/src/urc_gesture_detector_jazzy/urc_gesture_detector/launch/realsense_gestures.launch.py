from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = {
        "device": ("cpu", str),
        "long_range": ("false", bool),
        "manual_target": ("false", bool),
        "shoulder_frame": ("false", bool),
        "require_hips": ("false", bool),
        "max_gap_sec": ("0.25", float),
        "sync_slop_sec": ("0.015", float),
        "color_topic": ("/camera/camera/color/image_raw", str),
        "depth_topic": ("/camera/camera/aligned_depth_to_color/image_raw", str),
        "model_path": (PathJoinSubstitution([FindPackageShare("urc_gesture_detector"),
                                              "models", "yolo11n-pose.pt"]), str),
    }
    arguments = [DeclareLaunchArgument("start_camera", default_value="true",
                                       description="Start the RealSense ROS driver")]
    parameters = {}
    for name, (default, value_type) in settings.items():
        arguments.append(DeclareLaunchArgument(name, default_value=default))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=value_type)
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"])),
        launch_arguments={"camera_namespace": "camera", "camera_name": "camera",
                          "enable_color": "true", "enable_depth": "true",
                          "align_depth.enable": "true", "enable_sync": "true"}.items(),
    )
    detector = Node(package="urc_gesture_detector", executable="gesture_node",
                    parameters=[parameters], output="screen")
    camera_group = GroupAction(actions=[camera], forwarding=False,
                               condition=IfCondition(LaunchConfiguration("start_camera")))
    return LaunchDescription([*arguments, camera_group, detector])
