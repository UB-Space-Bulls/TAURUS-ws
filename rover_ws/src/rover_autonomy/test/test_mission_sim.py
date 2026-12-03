"""
End-to-end mission tests: the real mission node + SIMULATED Nav2, approach
server and detections, all in one process. Needs ROS 2 (run inside the dev
container after `colcon build`):

    colcon test --packages-select rover_autonomy --event-handlers console_direct+

Skipped automatically where rclpy isn't installed.
"""

import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from rover_interfaces.action import RunMission  # noqa: E402
from rover_autonomy.mission_node import MissionNode  # noqa: E402
from rover_autonomy.mock_servers import MockApproach, MockNav2  # noqa: E402
from rover_autonomy.sim_detections import SimDetections  # noqa: E402

# Everything scaled down so the whole file runs in well under a minute.
FAST_MISSION = {
    "navigate_timeout": 5.0, "search_timeout": 6.0, "approach_timeout": 5.0,
    "verify_timeout": 1.5, "detection_max_age": 0.5, "target_lost_timeout": 0.6,
    "search_dwell": 0.2, "search_spin_steps": 2, "search_ring_points": 2,
    "nav_max_retries": 1, "max_reacquire_attempts": 1, "verify_min_detections": 3,
    "tick_rate": 20.0, "server_wait_timeout": 3.0,
}
FAST_NAV = {"mode": "succeed", "duration": 0.3, "fail_first": 0}
FAST_APPROACH = {"mode": "succeed", "duration": 0.5}
FAST_DETECTIONS = {
    "aruco_ids": "5", "decoy_aruco_ids": "0", "visible_after_sec": 0.4,
    "lose_after_sec": 0.0, "stamp_age_sec": 0.0, "rate": 20.0,
}


def params(base, overrides):
    merged = dict(base)
    merged.update(overrides or {})
    return [Parameter(name, value=value) for name, value in merged.items()]


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Harness:
    def __init__(self, mission=None, nav=None, approach=None, detections=None):
        self.mission = MissionNode(parameter_overrides=params(FAST_MISSION, mission))
        self.nodes = [
            self.mission,
            MockNav2(parameter_overrides=params(FAST_NAV, nav)),
            MockApproach(parameter_overrides=params(FAST_APPROACH, approach)),
            SimDetections(parameter_overrides=params(FAST_DETECTIONS, detections)),
        ]
        self.client_node = rclpy.create_node("test_mission_client")
        self.client = ActionClient(self.client_node, RunMission, "run_mission")
        self.cancel_srv = self.client_node.create_client(Trigger, "mission/cancel")
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in self.nodes + [self.client_node]:
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.states = []

    def _on_feedback(self, msg):
        state = msg.feedback.state.state
        if not self.states or self.states[-1] != state:
            self.states.append(state)

    @staticmethod
    def wait(predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.02)
        return False

    def send(self, tag=5):
        assert self.client.wait_for_server(timeout_sec=5.0)
        goal = RunMission.Goal(target_type="aruco", target_id=tag)
        goal.destination.pose.position.x = 4.0
        goal.destination.pose.position.y = 1.0
        goal.destination.pose.orientation.w = 1.0
        future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        assert self.wait(future.done, 5.0)
        return future.result()

    def run(self, cancel_in=None, cancel_with="service", timeout=30.0):
        handle = self.send()
        assert handle.accepted
        result_future = handle.get_result_async()
        if cancel_in:
            assert self.wait(lambda: cancel_in in self.states, timeout), self.states
            if cancel_with == "service":
                assert self.cancel_srv.wait_for_service(timeout_sec=2.0)
                done = self.cancel_srv.call_async(Trigger.Request())
                assert self.wait(done.done, 5.0) and done.result().success
            else:
                handle.cancel_goal_async()
        assert self.wait(result_future.done, timeout), f"no result; states so far {self.states}"
        response = result_future.result()
        return response.status, response.result

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5.0)
        for node in self.nodes + [self.client_node]:
            node.destroy_node()


@pytest.fixture
def harness_factory():
    made = []

    def make(**kwargs):
        h = Harness(**kwargs)
        made.append(h)
        return h

    yield make
    for h in made:
        h.close()


def test_success(harness_factory):
    h = harness_factory()
    _, result = h.run()
    assert result.success and result.final_state == "COMPLETE", result.message
    for state in ("NAVIGATE", "SEARCH", "APPROACH", "VERIFY", "COMPLETE"):
        assert state in h.states
    assert h.mission._sm.ignored_detections > 0  # decoy aruco 0 was seen and ignored


def test_nav_retry_recovers(harness_factory):
    h = harness_factory(nav={"fail_first": 1})
    _, result = h.run()
    assert result.final_state == "COMPLETE", result.message
    assert h.mission._sm.nav_failures == 1


@pytest.mark.parametrize("name, kwargs, reason", [
    ("nav_fail", {"nav": {"mode": "fail"}}, "NAV_FAILED"),
    ("timeout", {"nav": {"mode": "hang"}, "mission": {"navigate_timeout": 1.0}}, "TIMEOUT"),
    ("target_lost", {"approach": {"duration": 3.0}, "detections": {"lose_after_sec": 0.3}},
     "TARGET_LOST"),
    ("wrong_target", {"detections": {"aruco_ids": "", "decoy_aruco_ids": "0,3"}},
     "TARGET_NOT_FOUND"),
    ("stale", {"detections": {"stamp_age_sec": 2.0}}, "TARGET_NOT_FOUND"),
    ("approach_fail", {"approach": {"mode": "fail"}}, "APPROACH_FAILED"),
])
def test_failure_scenarios(harness_factory, name, kwargs, reason):
    h = harness_factory(**kwargs)
    _, result = h.run()
    assert not result.success
    assert (result.final_state, result.failure_reason) == ("FAILED", reason), result.message


@pytest.mark.parametrize("how", ["service", "action"])
def test_operator_cancel_stops_the_approach(harness_factory, how):
    h = harness_factory(approach={"duration": 30.0})
    status, result = h.run(cancel_in="APPROACH", cancel_with=how)
    assert (result.final_state, result.failure_reason) == ("CANCELLED", "CANCELLED")
    if how == "action":
        from action_msgs.msg import GoalStatus
        assert status == GoalStatus.STATUS_CANCELED


def test_second_mission_is_rejected_while_one_runs(harness_factory):
    h = harness_factory(approach={"duration": 30.0})
    first = h.send()
    assert first.accepted
    assert not h.send().accepted
    first.cancel_goal_async()
    assert h.wait(lambda: not h.mission._sm.is_active, 5.0)


def _first(events, kind):
    return next(t for t, k in events if k == kind)


def test_approach_waits_for_the_search_drive_to_stop(harness_factory):
    """Spotting the target mid-search: the approach starts only after Nav2 stopped.

    The real Nav2 aborts a new goal that arrives while it's still cancelling the
    old one, so sending both at once costs an approach attempt every mission.
    """
    h = harness_factory(nav={"duration": 2.0}, detections={"visible_after_sec": 0.4})
    _, result = h.run()
    assert result.final_state == "COMPLETE", result.message
    assert h.mission._sm.reacquire_attempts == 0
    nav, approach = h.nodes[1], h.nodes[2]
    assert any(kind == "cancelled" for _, kind in nav.events), "the search drive should be cut short"
    assert _first(approach.events, "goal") >= _first(nav.events, "cancelled")


def test_search_waits_for_the_cancelled_approach_to_stop(harness_factory):
    """Target lost mid-approach: the next search drive starts only after the approach stopped."""
    h = harness_factory(approach={"duration": 3.0}, detections={"lose_after_sec": 0.3})
    _, result = h.run()
    assert (result.final_state, result.failure_reason) == ("FAILED", "TARGET_LOST")
    nav, approach = h.nodes[1], h.nodes[2]
    cancelled = _first(approach.events, "cancelled")
    later_drives = [t for t, kind in nav.events if kind == "goal" and t > _first(approach.events, "goal")]
    assert later_drives, "mission logic should search again after losing the target"
    assert min(later_drives) >= cancelled
