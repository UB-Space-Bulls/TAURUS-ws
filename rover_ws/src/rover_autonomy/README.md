# rover_autonomy: mission logic (Sprint 2, A2)

Mission logic is the "boss" node for an autonomous task. It takes one
request, like *"find ArUco marker 5 near (4, 1)"*, and coordinates the other
pieces:

1. Drive there with **Nav2** (the navigation stack that plans a path and drives).
2. Search for the requested target, ignoring wrong IDs and labels.
3. Ask the **target-approach** node (A3 / nav2tag) to approach it.
4. Confirm it really arrived, using a fresh sighting of the target.

It also handles timeouts, navigation failures, target loss and operator
cancellation, with a bounded number of retries.

**TL;DR:** `ros2 launch rover_autonomy mission_sim.launch.py scenario:=success send:=true`
runs a full simulated mission and prints each state as it happens. Swap
`success` for `timeout`, `nav_fail`, `target_lost` or `cancel` to see the failure cases.

---

## The pieces

| File | What it is |
|---|---|
| `rover_autonomy/mission_core.py` | The **state machine**: all the decisions, no ROS code, unit-tested with plain pytest |
| `rover_autonomy/mission_node.py` | The ROS 2 node around it (`mission_logic`): actions, topics, services |
| `rover_autonomy/send_mission.py` | CLI to send a mission and watch it (Ctrl+C cancels) |
| `rover_autonomy/mock_servers.py` | **SIMULATED** Nav2 and approach servers, scriptable to succeed/fail/hang |
| `rover_autonomy/sim_detections.py` | **SIMULATED** ArUco/YOLO detections on the real detectors' topics |
| `launch/mission_sim.launch.py` | Starts it all, with one preset per demo scenario |
| `config/mission_params.yaml` | Every timeout, retry limit and search setting |
| `../rover_interfaces/` | The custom `RunMission` / `ApproachTarget` actions and `MissionState` message |

A **state machine** means the node is always in exactly one named state, and
explicit conditions move it to the next one. That makes "what is it doing and
why" easy to show and easy to test.

A ROS 2 **action** is a request that runs for a while: the client sends a goal,
gets progress (*feedback*) while it runs, can cancel it mid-way, and gets a
final *result*. Nav2's `navigate_to_pose` is an action, and so is `run_mission`.

---

## States

```
IDLE -> NAVIGATE -> SEARCH -> APPROACH -> VERIFY -> COMPLETE
                      ^           |          |
                      +-----------+----------+   target lost / approach failed /
                                                 not verified: search again
                                                 (max_reacquire_attempts times)

Any active state -> FAILED (with a reason) or CANCELLED (operator)
```

| From | Condition | To |
|---|---|---|
| IDLE / any finished state | `run_mission` goal accepted | NAVIGATE (Nav2 goal to the destination) |
| NAVIGATE | Nav2 succeeded | SEARCH |
| NAVIGATE | Nav2 failed, retries left (`nav_max_retries`) | NAVIGATE (same goal again) |
| NAVIGATE | Nav2 failed, no retries left | FAILED `NAV_FAILED` |
| NAVIGATE | longer than `navigate_timeout` | FAILED `TIMEOUT` |
| SEARCH | fresh sighting of the **requested** target (wrong IDs/labels and stale sightings are ignored) | APPROACH |
| SEARCH | nothing yet | turn in place, then visit a ring of points around the destination, looking around `search_dwell` s at each |
| SEARCH | pattern finished or `search_timeout`, never saw it | FAILED `TARGET_NOT_FOUND` |
| SEARCH | same, but it was seen earlier (re-search after a loss) | FAILED `TARGET_LOST` |
| APPROACH | approach server succeeded, stopped within `stop_distance + arrival_tolerance` | VERIFY |
| APPROACH | no fresh sighting for `target_lost_timeout` s | SEARCH again, or FAILED `TARGET_LOST` when out of retries |
| APPROACH | approach failed / stopped too far away | SEARCH again, or FAILED `APPROACH_FAILED` |
| APPROACH | longer than `approach_timeout` | FAILED `TIMEOUT` |
| VERIFY | `verify_min_detections` fresh sightings taken **after** stopping | COMPLETE |
| VERIFY | not enough within `verify_timeout` | SEARCH again, or FAILED `VERIFY_FAILED` |
| any active | whole mission longer than `mission_timeout` (or the request's `timeout_sec`) | FAILED `TIMEOUT` |
| any active | operator cancel (action cancel or `/mission/cancel`) | CANCELLED |

Rules the doc asked for, and how they're enforced:
- **Navigation success is not mission success.** COMPLETE needs fresh sightings
  of the right target taken after the rover stopped, and the approach has to
  report stopping close enough.
- **Stale detections are rejected.** A sighting older than `detection_max_age`
  (or stamped in the future) never counts.
- **Cancellation stops everything.** Active Nav2/approach goals are cancelled,
  and nothing is sent after that, even if a late result or detection arrives.
- **Retries are bounded.** Every retry is counted and capped by a parameter.
- **One drive at a time.** Nav2 throws away a new goal that arrives while it's
  still stopping a cancelled one. So when mission logic switches drives (search
  drive → approach, or approach → search again), the new goal waits until the
  cancelled one has actually stopped (at most `handover_timeout`, 6 s). You'll
  see `goal #3 waits for cancelled goal(s) [2] to stop first` in the log.

---

## Interfaces

| Name | Type | Direction |
|---|---|---|
| `run_mission` | `rover_interfaces/action/RunMission` | served: one mission at a time, a second goal is rejected |
| `mission/cancel` | `std_srvs/srv/Trigger` | served: operator cancel, works from Foxglove too |
| `mission/state` | `rover_interfaces/msg/MissionState` | published on every change + 2 Hz, latched |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | client: NAVIGATE and SEARCH drives |
| `approach_target` | `rover_interfaces/action/ApproachTarget` | client: APPROACH (served by `rover_nav2tag`, or `mock_approach`) |
| `/detections` | `apriltag_msgs/AprilTagDetectionArray` | subscribed: ArUco IDs, exactly what `zed_aruco_detector` publishes |
| `/yolo/detections` | `vision_msgs/Detection2DArray` | subscribed: YOLO labels + scores, exactly what `zed_yolo_node` publishes |

The detectors don't need any changes: mission logic reads their existing
output. It only needs the ID/label and the image timestamp.

### Agreements still needed with other owners

- **A3 (target approach):** done on the `nav2tag` branch: `rover_nav2tag` now
  serves `ApproachTarget` (see its README). It approaches ArUco/AprilTag markers
  only; an `object` (YOLO) target fails with a clear reason, so object missions
  need their own approach server later. That branch needs `rover_interfaces`
  from this one, so merge this branch first.
- **A1 (Nav2):** destinations default to the `odom` frame (`goal_frame`), because
  that's what the Sprint 1 Nav2 setup plans in. Switch it to `map` once SLAM
  provides one.
- **P1/P2 (detectors):** the topic names and message types above, plus the
  ArUco `family` string (`4x4_50`) if we want to filter on it (`aruco_family`).

---

## Running it

Everything runs in the dev container (`docker/run-dev.sh`). **Rebuild the image
first**: `dockerfile.dev` now installs `ros-jazzy-apriltag-msgs`.

```bash
docker build -f docker/dockerfile.dev -t rover-dev .   # from the repo root
./docker/run-dev.sh
# inside the container:
colcon build --packages-select rover_interfaces rover_autonomy
source install/setup.bash
```

### One-command demos (mock Nav2, simulated detections)

```bash
ros2 launch rover_autonomy mission_sim.launch.py scenario:=success send:=true
```

`send:=true` sends the mission 3 s after startup and shuts everything down when
it ends. Each scenario asks for ArUco 5 at (4, 1), with a decoy ArUco 0 always
in view:

| `scenario:=` | What's scripted | Ends in |
|---|---|---|
| `success` | normal run | COMPLETE |
| `nav_retry` | first drive fails | COMPLETE (after 1 retry) |
| `nav_fail` | every drive fails | FAILED `NAV_FAILED` |
| `timeout` | the drive never finishes | FAILED `TIMEOUT` |
| `target_lost` | marker 5 vanishes during the approach | FAILED `TARGET_LOST` |
| `wrong_target` | only markers 0 and 3 are around | FAILED `TARGET_NOT_FOUND` |
| `stale` | every sighting of 5 is 3 s old | FAILED `TARGET_NOT_FOUND` |
| `approach_fail` | the approach server keeps failing | FAILED `APPROACH_FAILED` |
| `cancel` | very slow approach, so you can cancel it | CANCELLED |

### Sending missions yourself / operator cancel

```bash
ros2 launch rover_autonomy mission_sim.launch.py scenario:=cancel
# second terminal (docker exec -it rover-dev-container bash):
ros2 run rover_autonomy send_mission --aruco 5 --x 4 --y 1
ros2 run rover_autonomy send_mission --object bottle --x 4 --y 1   # YOLO target
# cancel: Ctrl+C in send_mission, or from anywhere:
ros2 service call /mission/cancel std_srvs/srv/Trigger
# watch the state (this is what to show in the recording):
ros2 topic echo /mission/state
```

### With the real Nav2 (and the real approach) in Gazebo

Start Gazebo + Nav2 from the A1 work (`nav2` branch for now: `gazebo.launch.py`,
then `nav2_sim.launch.py`), then:

```bash
ros2 launch rover_autonomy mission_sim.launch.py use_mock_nav:=false use_sim_time:=true send:=true
```

The real Nav2 now drives the rover in Gazebo for NAVIGATE and SEARCH. To use the
real approach too, start nav2tag (from the `nav2tag` branch) with fake marker
positions, and turn the mock off:

```bash
ros2 launch rover_nav2tag nav2tag.launch.py use_sim_time:=true map_frame:=odom \
  check_map_odom:=false launch_fake_tags:=true fake_robot_tf:=false
ros2 launch rover_autonomy mission_sim.launch.py use_mock_nav:=false use_mock_approach:=false \
  use_sim_time:=true send:=true
```

Detections are still simulated until a camera detector runs in the sim. (The fake
marker 5 sits at (5, 2), near the mission's destination (4, 1).)

Tested this way (headless Gazebo, real Nav2 from the `nav2` branch, real nav2tag):
the rover drove to (4, 1), spotted marker 5 during the search, waited for the
search drive to stop, then nav2tag parked it 0.62 m from the marker (stop distance
0.5 m plus Nav2's 0.25 m goal tolerance). Mission logic verified the marker and
finished COMPLETE after about 34 s. In a second run, `/mission/cancel` during the
approach made nav2tag cancel its Nav2 goal: Nav2 logged `Goal canceled` and the
rover went from 0.21 m/s to standing still. Running Gazebo headless needs
`<render_engine>ogre2</render_engine>` in the world (the `nav2` branch's `ogre`
needs a real display).

---

## Tests

```bash
# State machine only (no ROS needed, any machine with pytest):
python3 -m pytest rover_ws/src/rover_autonomy/test/test_mission_core.py
# Everything, including end-to-end scenarios with the real node (inside the container):
colcon test --packages-select rover_autonomy && colcon test-result --verbose
```

---

## Not done yet / out of scope

- **Real approach by default:** nav2tag serves `ApproachTarget` on its own branch,
  so `mock_approach` stays the default here until both branches are merged.
- **Real detections in the loop:** detections are simulated. The real
  detectors' topics are already wired in, so nothing changes here when they run.
- **GNSS:** destinations are local coordinates. GNSS-to-local conversion is
  later work, as the sprint doc says.
- **Search pattern:** turn in place, then a ring of points. Simple on purpose;
  swap in something smarter later (`build_search_pattern` in `mission_core.py`).
