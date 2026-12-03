"""
Mission logic in simulation, one scenario at a time.

  ros2 launch rover_autonomy mission_sim.launch.py scenario:=success
  ros2 run rover_autonomy send_mission --aruco 5 --x 4 --y 1      # in a second terminal

or let the launch send the mission itself (and exit when it's done):

  ros2 launch rover_autonomy mission_sim.launch.py scenario:=target_lost send:=true

Scenarios (each requests ArUco `target_id` (default 5) at (`x`, `y`) (default (4, 1));
a decoy ArUco 0 is always in view):
  success       drive, search, spot 5, approach, verify            -> COMPLETE
  nav_retry     first drive fails, retry works                     -> COMPLETE
  nav_fail      every drive fails                                  -> FAILED  NAV_FAILED
  timeout       drive never finishes                               -> FAILED  TIMEOUT
  target_lost   5 vanishes mid-approach and never comes back       -> FAILED  TARGET_LOST
  wrong_target  only decoys (0 and 3) are around                   -> FAILED  TARGET_NOT_FOUND
  stale         5 is visible but every sighting is 3 s old         -> FAILED  TARGET_NOT_FOUND
  approach_fail the approach server keeps failing                  -> FAILED  APPROACH_FAILED
  cancel        slow approach; cancel it yourself:                 -> CANCELLED
                ros2 service call /mission/cancel std_srvs/srv/Trigger

Real Nav2 instead of the mock (Gazebo + Nav2 already running, sim time):
  ros2 launch rover_autonomy mission_sim.launch.py use_mock_nav:=false use_sim_time:=true

Real approach too (A3's nav2tag serving approach_target, started separately, see README):
  ros2 launch rover_autonomy mission_sim.launch.py use_mock_nav:=false use_mock_approach:=false \\
      use_sim_time:=true send:=true
Detections stay simulated until a camera detector runs in the sim.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# launch_ros parses plain string values as YAML ("5" -> 5, "" -> None), so the
# comma-separated list parameters are pinned to str.
STRING_PARAMS = ("aruco_ids", "decoy_aruco_ids", "object_labels", "decoy_object_labels")

# Shorter limits so the mock demos finish in well under a minute.
DEMO_MISSION = {
    "navigate_timeout": 30.0,
    "search_timeout": 25.0,
    "search_dwell": 2.0,
}

SCENARIOS = {
    "success": {},
    "nav_retry": {"nav": {"fail_first": 1}},
    "nav_fail": {"nav": {"mode": "fail"}},
    "timeout": {"nav": {"mode": "hang"}, "mission": {"navigate_timeout": 10.0}},
    "target_lost": {
        "approach": {"duration": 8.0},
        "detections": {"lose_after_sec": 2.0},
        "mission": {"search_timeout": 12.0},
    },
    "wrong_target": {"detections": {"aruco_ids": "", "decoy_aruco_ids": "0,3"}},
    "stale": {"detections": {"stamp_age_sec": 3.0}},
    "approach_fail": {"approach": {"mode": "fail"}},
    "cancel": {"approach": {"duration": 60.0}},
}


def _setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    if scenario not in SCENARIOS:
        raise RuntimeError(f"unknown scenario '{scenario}', choose from {sorted(SCENARIOS)}")
    preset = SCENARIOS[scenario]
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    use_mock_nav = LaunchConfiguration("use_mock_nav").perform(context).lower() == "true"
    use_mock_approach = LaunchConfiguration("use_mock_approach").perform(context).lower() == "true"
    params_file = LaunchConfiguration("params_file").perform(context)
    common = {"use_sim_time": use_sim_time}

    mission_params = dict(DEMO_MISSION) if use_mock_nav else {}
    mission_params.update(preset.get("mission", {}))

    nav = {"mode": "succeed", "duration": 3.0, "fail_first": 0}
    nav.update(preset.get("nav", {}))
    approach = {"mode": "succeed", "duration": 3.0}
    approach.update(preset.get("approach", {}))
    detections = {
        # the simulated marker near the destination is whatever the mission asks for
        "aruco_ids": LaunchConfiguration("target_id").perform(context),
        "decoy_aruco_ids": "0", "visible_after_sec": 4.0,
        "lose_after_sec": 0.0, "stamp_age_sec": 0.0,
    }
    detections.update(preset.get("detections", {}))
    for name in STRING_PARAMS:
        if name in detections:
            detections[name] = ParameterValue(detections[name], value_type=str)

    actions = [
        LogInfo(msg=f"[mission_sim] scenario '{scenario}', "
                    f"{'mock' if use_mock_nav else 'REAL'} Nav2, "
                    f"{'mock' if use_mock_approach else 'REAL (nav2tag)'} approach"),
        Node(
            package="rover_autonomy", executable="mission_node", name="mission_logic",
            output="screen", parameters=[params_file, mission_params, common],
        ),
        Node(
            package="rover_autonomy", executable="sim_detections", name="sim_detections",
            output="screen", parameters=[detections, common],
        ),
    ]
    if use_mock_approach:
        actions.append(Node(
            package="rover_autonomy", executable="mock_approach", name="mock_approach",
            output="screen", parameters=[approach, common],
        ))
    elif "approach" in preset:
        actions.append(LogInfo(
            msg=f"[mission_sim] note: scenario '{scenario}' scripts the mock approach, "
                f"which isn't running (use_mock_approach:=false)"
        ))
    if use_mock_nav:
        actions.append(Node(
            package="rover_autonomy", executable="mock_nav2", name="mock_nav2",
            output="screen", parameters=[nav, common],
        ))
    return actions


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("rover_autonomy"), "config", "mission_params.yaml"
    )
    send_args = [
        "--aruco", LaunchConfiguration("target_id"),
        "--x", LaunchConfiguration("x"), "--y", LaunchConfiguration("y"),
    ]
    sender = Node(
        package="rover_autonomy", executable="send_mission", name="send_mission",
        output="screen", arguments=send_args, condition=IfCondition(LaunchConfiguration("send")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="success",
                              description=f"one of {sorted(SCENARIOS)}"),
        DeclareLaunchArgument("use_mock_nav", default_value="true",
                              description="false = use the real Nav2 navigate_to_pose server"),
        DeclareLaunchArgument("use_mock_approach", default_value="true",
                              description="false = use the real approach_target server "
                                          "(nav2tag, started separately)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("send", default_value="false",
                              description="true = send the mission automatically after 3 s"),
        DeclareLaunchArgument("target_id", default_value="5"),
        DeclareLaunchArgument("x", default_value="4.0"),
        DeclareLaunchArgument("y", default_value="1.0"),
        OpaqueFunction(function=_setup),
        TimerAction(period=3.0, actions=[sender]),
        # With send:=true the whole demo exits once the mission has a result.
        RegisterEventHandler(OnProcessExit(
            target_action=sender,
            on_exit=[Shutdown(reason="mission finished")],
        )),
    ])
