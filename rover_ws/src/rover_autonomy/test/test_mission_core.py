"""
Unit tests for the mission state machine. Plain pytest, no ROS needed:

    python3 -m pytest rover_ws/src/rover_autonomy/test/test_mission_core.py
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rover_autonomy.mission_core import (  # noqa: E402
    APPROACH, CANCELLED, COMPLETE, FAILED, NAVIGATE, SEARCH, VERIFY,
    REASON_APPROACH_FAILED, REASON_CANCELLED, REASON_NAV_FAILED, REASON_TARGET_LOST,
    REASON_TARGET_NOT_FOUND, REASON_TIMEOUT, REASON_VERIFY_FAILED,
    TARGET_ARUCO, TARGET_OBJECT,
    CancelApproach, CancelNav, Detection, MissionConfig, MissionRequest,
    MissionStateMachine, Pose2D, SendApproach, SendNavGoal, build_search_pattern,
)


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def make(config=None, **overrides):
    cfg = config or MissionConfig(
        mission_timeout=600.0, navigate_timeout=60.0, search_timeout=60.0,
        approach_timeout=60.0, verify_timeout=3.0, nav_max_retries=2,
        max_reacquire_attempts=1, detection_max_age=1.0, target_lost_timeout=2.0,
        verify_min_detections=3, search_dwell=2.0, search_spin_steps=4,
        search_radius=2.0, search_ring_points=4, stop_distance=0.5, arrival_tolerance=0.3,
    )
    for k, v in overrides.items():
        setattr(cfg, k, v)
    clock = FakeClock()
    return MissionStateMachine(cfg, clock), clock


def aruco_request(tag=5, x=4.0, y=1.0, **kw):
    return MissionRequest(TARGET_ARUCO, Pose2D(x, y, 0.0, "odom"), target_id=tag, **kw)


def seen(clock, tag=5, age=0.0):
    return Detection(TARGET_ARUCO, clock() - age, target_id=tag)


def only(cmds, kind):
    matching = [c for c in cmds if isinstance(c, kind)]
    assert len(matching) == 1, f"expected one {kind.__name__}, got {cmds}"
    return matching[0]


def arrive(sm, clock):
    """Start an aruco-5 mission and finish the drive to the destination."""
    nav = only(sm.start(aruco_request()), SendNavGoal)
    clock.advance(5.0)
    return sm.on_nav_result(nav.seq, True)


def reach_approach(sm, clock):
    arrive(sm, clock)
    clock.advance(0.5)
    return only(sm.on_detection(seen(clock)), SendApproach)


def reach_verify(sm, clock):
    appr = reach_approach(sm, clock)
    clock.advance(1.0)
    sm.on_detection(seen(clock))  # keep the target "in view" during the approach
    sm.on_approach_result(appr.seq, True, final_distance=0.5)
    assert sm.state == VERIFY
    return appr


# --------------------------------------------------------------------- happy path
def test_full_mission_succeeds_and_ignores_wrong_ids():
    sm, clock = make()
    cmds = sm.start(aruco_request())
    nav = only(cmds, SendNavGoal)
    assert sm.state == NAVIGATE
    assert (nav.pose.x, nav.pose.y, nav.pose.frame_id) == (4.0, 1.0, "odom")

    clock.advance(5.0)
    assert sm.on_nav_result(nav.seq, True) == []  # dwells first, no goal yet
    assert sm.state == SEARCH

    # Wrong marker: ignored, still searching
    clock.advance(0.5)
    assert sm.on_detection(seen(clock, tag=3)) == []
    assert sm.state == SEARCH
    assert sm.ignored_detections == 1

    # Right marker: approach
    appr = only(sm.on_detection(seen(clock, tag=5)), SendApproach)
    assert sm.state == APPROACH
    assert (appr.target_type, appr.target_id, appr.stop_distance) == (TARGET_ARUCO, 5, 0.5)

    clock.advance(1.0)
    sm.on_detection(seen(clock))
    sm.on_approach_result(appr.seq, True, final_distance=0.55)
    assert sm.state == VERIFY

    # Approach success alone is not mission success: needs fresh sightings
    for _ in range(2):
        clock.advance(0.2)
        sm.on_detection(seen(clock))
    assert sm.state == VERIFY
    clock.advance(0.2)
    sm.on_detection(seen(clock))
    assert sm.state == COMPLETE
    assert sm.succeeded and sm.failure_reason == ""
    assert [t.to_state for t in sm.transitions] == [NAVIGATE, SEARCH, APPROACH, VERIFY, COMPLETE]


def test_target_already_in_view_on_arrival_goes_straight_to_approach():
    sm, clock = make()
    nav = only(sm.start(aruco_request()), SendNavGoal)
    clock.advance(4.0)
    sm.on_detection(seen(clock))  # spotted while still driving
    assert sm.state == NAVIGATE
    clock.advance(0.3)
    cmds = sm.on_nav_result(nav.seq, True)
    only(cmds, SendApproach)
    assert sm.state == APPROACH


def test_verify_ignores_sightings_from_before_the_stop_and_duplicate_frames():
    sm, clock = make()
    reach_verify(sm, clock)
    old = Detection(TARGET_ARUCO, clock() - 0.1, target_id=5)  # taken before VERIFY began
    clock.advance(0.05)
    for _ in range(5):
        sm.on_detection(old)
    clock.advance(0.1)
    same_frame = seen(clock)
    for _ in range(5):
        sm.on_detection(same_frame)  # one image counts once
    assert sm.state == VERIFY


# --------------------------------------------------------------------- navigation
def test_navigation_failure_retries_then_fails():
    sm, clock = make(nav_max_retries=2)
    nav = only(sm.start(aruco_request()), SendNavGoal)
    sent = [nav]
    for _ in range(2):
        clock.advance(1.0)
        nav = only(sm.on_nav_result(nav.seq, False, "aborted"), SendNavGoal)
        sent.append(nav)
        assert sm.state == NAVIGATE
    clock.advance(1.0)
    assert sm.on_nav_result(nav.seq, False, "aborted") == []
    assert sm.state == FAILED
    assert sm.failure_reason == REASON_NAV_FAILED
    assert len(sent) == 3 and sm.nav_failures == 3


def test_navigation_retry_can_recover():
    sm, clock = make()
    nav = only(sm.start(aruco_request()), SendNavGoal)
    nav = only(sm.on_nav_result(nav.seq, False), SendNavGoal)
    sm.on_nav_result(nav.seq, True)
    assert sm.state == SEARCH


def test_navigation_timeout_cancels_the_goal():
    sm, clock = make(navigate_timeout=10.0)
    nav = only(sm.start(aruco_request()), SendNavGoal)
    clock.advance(9.0)
    assert sm.tick() == []
    clock.advance(2.0)
    cancel = only(sm.tick(), CancelNav)
    assert cancel.seq == nav.seq
    assert sm.state == FAILED and sm.failure_reason == REASON_TIMEOUT


def test_mission_time_limit_from_request():
    sm, clock = make()
    sm.start(aruco_request(timeout_sec=30.0))
    clock.advance(31.0)
    sm.tick()
    assert sm.state == FAILED and sm.failure_reason == REASON_TIMEOUT
    assert "30" in sm.detail


def test_results_for_old_goals_are_ignored():
    sm, clock = make()
    first = only(sm.start(aruco_request()), SendNavGoal)
    second = only(sm.on_nav_result(first.seq, False), SendNavGoal)
    assert sm.on_nav_result(first.seq, True) == []  # late duplicate of the failed goal
    assert sm.state == NAVIGATE
    sm.on_nav_result(second.seq, True)
    assert sm.state == SEARCH


# --------------------------------------------------------------------- detections / search
def test_stale_and_future_detections_are_rejected():
    sm, clock = make()
    arrive(sm, clock)
    assert sm.on_detection(seen(clock, age=1.5)) == []
    assert sm.on_detection(seen(clock, age=-2.0)) == []
    assert sm.state == SEARCH and sm.stale_detections == 2


def test_low_confidence_and_wrong_label_objects_are_ignored():
    sm, clock = make(min_confidence=0.6)
    req = MissionRequest(TARGET_OBJECT, Pose2D(1.0, 0.0), target_label="Bottle")
    nav = only(sm.start(req), SendNavGoal)
    sm.on_nav_result(nav.seq, True)
    sm.on_detection(Detection(TARGET_OBJECT, clock(), label="bottle", confidence=0.4))
    sm.on_detection(Detection(TARGET_OBJECT, clock(), label="chair", confidence=0.9))
    sm.on_detection(Detection(TARGET_ARUCO, clock(), target_id=5))
    assert sm.state == SEARCH and sm.ignored_detections == 3
    appr = only(
        sm.on_detection(Detection(TARGET_OBJECT, clock(), label=" bottle ", confidence=0.8)),
        SendApproach,
    )
    assert appr.target_label == "Bottle"


def test_search_pattern_is_driven_then_target_not_found():
    sm, clock = make(search_timeout=1000.0, search_spin_steps=4, search_ring_points=4)
    arrive(sm, clock)
    sm.on_detection(seen(clock, tag=0))  # a decoy, to show up in the failure message
    goals = []
    for _ in range(3 + 4):
        clock.advance(2.1)  # dwell over
        nav = only(sm.tick(), SendNavGoal)
        goals.append(nav)
        clock.advance(3.0)
        sm.on_nav_result(nav.seq, len(goals) != 2)  # one unreachable pose is skipped, not fatal
        assert sm.state == SEARCH
    assert [g.purpose for g in goals[:3]] == [f"turn in place {i}/3" for i in (1, 2, 3)]
    assert all(g.pose.x == 4.0 and g.pose.y == 1.0 for g in goals[:3])
    clock.advance(2.1)
    sm.tick()
    assert sm.state == FAILED and sm.failure_reason == REASON_TARGET_NOT_FOUND
    assert "aruco 0" in sm.detail


def test_search_timeout_cancels_the_search_goal():
    sm, clock = make(search_timeout=5.0)
    arrive(sm, clock)
    clock.advance(2.1)
    nav = only(sm.tick(), SendNavGoal)
    clock.advance(3.0)
    assert only(sm.tick(), CancelNav).seq == nav.seq
    assert sm.state == FAILED and sm.failure_reason == REASON_TARGET_NOT_FOUND


def test_spotting_target_mid_search_cancels_the_search_goal():
    sm, clock = make()
    arrive(sm, clock)
    clock.advance(2.1)
    nav = only(sm.tick(), SendNavGoal)
    cmds = sm.on_detection(seen(clock))
    assert only(cmds, CancelNav).seq == nav.seq
    only(cmds, SendApproach)


def test_build_search_pattern_geometry():
    poses = build_search_pattern(Pose2D(1.0, 2.0, 0.0, "odom"), 4, 3.0, 4)
    assert len(poses) == 3 + 4
    yaws = [round(math.degrees(p.yaw)) for p, _ in poses[:3]]
    assert yaws == [90, 180, -90] or yaws == [90, -180, -90]
    ring = [p for p, _ in poses[3:]]
    assert all(math.isclose(math.hypot(p.x - 1.0, p.y - 2.0), 3.0) for p in ring)
    assert all(p.frame_id == "odom" for p in ring)
    assert build_search_pattern(Pose2D(0, 0), 1, 0.0, 4) == []


# --------------------------------------------------------------------- approach / target loss
def test_target_lost_during_approach_searches_again_then_fails():
    sm, clock = make(max_reacquire_attempts=1, target_lost_timeout=2.0)
    appr = reach_approach(sm, clock)
    clock.advance(2.5)
    cmds = sm.tick()
    assert only(cmds, CancelApproach).seq == appr.seq
    assert sm.state == SEARCH and sm.reacquire_attempts == 1

    # Seen again -> second approach, lost again -> out of retries
    clock.advance(0.5)
    appr2 = only(sm.on_detection(seen(clock)), SendApproach)
    clock.advance(2.5)
    only(sm.tick(), CancelApproach)
    assert sm.state == FAILED and sm.failure_reason == REASON_TARGET_LOST
    assert sm.on_approach_result(appr2.seq, True) == []  # late result can't revive it


def test_search_after_loss_that_never_sees_target_reports_lost():
    sm, clock = make(max_reacquire_attempts=1, search_timeout=4.0)
    reach_approach(sm, clock)
    clock.advance(2.5)
    sm.tick()
    assert sm.state == SEARCH
    clock.advance(4.5)
    sm.tick()
    assert sm.state == FAILED and sm.failure_reason == REASON_TARGET_LOST


def test_approach_failure_is_retried_then_fails():
    sm, clock = make(max_reacquire_attempts=1)
    appr = reach_approach(sm, clock)
    # target still in view -> the retry goes straight back to APPROACH
    appr2 = only(sm.on_approach_result(appr.seq, False, detail="goal aborted"), SendApproach)
    assert sm.state == APPROACH and sm.reacquire_attempts == 1
    sm.on_approach_result(appr2.seq, False, detail="goal aborted")
    assert sm.state == FAILED and sm.failure_reason == REASON_APPROACH_FAILED


def test_approach_success_too_far_away_is_not_arrival():
    sm, clock = make(max_reacquire_attempts=0, stop_distance=0.5, arrival_tolerance=0.3)
    appr = reach_approach(sm, clock)
    sm.on_approach_result(appr.seq, True, final_distance=1.2)
    assert sm.state == FAILED and sm.failure_reason == REASON_APPROACH_FAILED


def test_approach_timeout():
    sm, clock = make(approach_timeout=5.0, target_lost_timeout=100.0)
    appr = reach_approach(sm, clock)
    clock.advance(6.0)
    assert only(sm.tick(), CancelApproach).seq == appr.seq
    assert sm.state == FAILED and sm.failure_reason == REASON_TIMEOUT


def test_verify_without_fresh_sighting_fails():
    sm, clock = make(max_reacquire_attempts=0, verify_timeout=3.0)
    reach_verify(sm, clock)
    clock.advance(3.5)
    sm.tick()
    assert sm.state == FAILED and sm.failure_reason == REASON_VERIFY_FAILED


# --------------------------------------------------------------------- cancellation
@pytest.mark.parametrize("stage", ["navigate", "search", "approach", "verify"])
def test_cancel_stops_everything_and_blocks_further_commands(stage):
    sm, clock = make()
    if stage == "navigate":
        nav = only(sm.start(aruco_request()), SendNavGoal)
        expect = CancelNav(nav.seq)
    elif stage == "search":
        arrive(sm, clock)
        clock.advance(2.1)
        nav = only(sm.tick(), SendNavGoal)
        expect = CancelNav(nav.seq)
    elif stage == "approach":
        appr = reach_approach(sm, clock)
        expect = CancelApproach(appr.seq)
    else:
        reach_verify(sm, clock)
        expect = None

    cmds = sm.cancel()
    assert cmds == ([expect] if expect else [])
    assert sm.state == CANCELLED and sm.failure_reason == REASON_CANCELLED

    # Nothing moves the mission any more
    clock.advance(1000.0)
    assert sm.tick() == []
    assert sm.on_detection(seen(clock)) == []
    assert sm.cancel() == []
    assert sm.state == CANCELLED


# --------------------------------------------------------------------- requests
@pytest.mark.parametrize("req", [
    MissionRequest("rock", Pose2D(0, 0)),
    MissionRequest(TARGET_ARUCO, Pose2D(0, 0), target_id=-1),
    MissionRequest(TARGET_OBJECT, Pose2D(0, 0), target_label="  "),
    MissionRequest(TARGET_ARUCO, Pose2D(float("nan"), 0), target_id=1),
    MissionRequest(TARGET_ARUCO, Pose2D(0, 0), target_id=1, timeout_sec=-1.0),
])
def test_invalid_requests_are_rejected(req):
    sm, _ = make()
    with pytest.raises(ValueError):
        sm.start(req)
    assert sm.state == "IDLE"


def test_cannot_start_while_running_but_can_start_again_after():
    sm, clock = make()
    sm.start(aruco_request())
    with pytest.raises(RuntimeError):
        sm.start(aruco_request())
    sm.cancel()
    only(sm.start(aruco_request(tag=7)), SendNavGoal)
    assert sm.state == NAVIGATE and sm.failure_reason == "" and sm.target_description() == "aruco 7"


def test_bad_config_is_rejected():
    with pytest.raises(ValueError):
        MissionStateMachine(MissionConfig(verify_timeout=0.0))
    with pytest.raises(ValueError):
        MissionStateMachine(MissionConfig(verify_min_detections=0))
