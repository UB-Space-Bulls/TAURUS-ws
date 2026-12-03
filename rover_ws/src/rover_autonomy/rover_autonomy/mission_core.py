"""
Mission logic core: the state machine that runs one mission, with no ROS code.

Keeping ROS out of this file means every transition can be unit-tested on any
laptop with plain `pytest` -- no Docker, no Gazebo. `mission_node.py` is the
thin ROS 2 shell around it: it feeds events in (Nav2 results, approach
results, detections, clock ticks, cancel requests) and carries out the
commands this class hands back (send/cancel a navigation goal, send/cancel an
approach).

    IDLE -> NAVIGATE -> SEARCH -> APPROACH -> VERIFY -> COMPLETE
                          ^           |          |
                          +-----------+----------+   target lost, approach failed or
                                                     not verified: search again
                                                     (a bounded number of times)

    Any active state -> FAILED (timeout, out of retries, ...) or CANCELLED (operator)

The full transition table lives in the package README.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple, Union

# --------------------------------------------------------------------------
# States and failure reasons (string values match rover_interfaces/MissionState)
# --------------------------------------------------------------------------
IDLE = "IDLE"
NAVIGATE = "NAVIGATE"
SEARCH = "SEARCH"
APPROACH = "APPROACH"
VERIFY = "VERIFY"
COMPLETE = "COMPLETE"
FAILED = "FAILED"
CANCELLED = "CANCELLED"

ACTIVE_STATES = (NAVIGATE, SEARCH, APPROACH, VERIFY)
TERMINAL_STATES = (COMPLETE, FAILED, CANCELLED)

REASON_TIMEOUT = "TIMEOUT"
REASON_NAV_FAILED = "NAV_FAILED"
REASON_TARGET_NOT_FOUND = "TARGET_NOT_FOUND"
REASON_TARGET_LOST = "TARGET_LOST"
REASON_APPROACH_FAILED = "APPROACH_FAILED"
REASON_VERIFY_FAILED = "VERIFY_FAILED"
REASON_CANCELLED = "CANCELLED"
REASON_INVALID_REQUEST = "INVALID_REQUEST"
REASON_UNAVAILABLE = "UNAVAILABLE"

TARGET_ARUCO = "aruco"
TARGET_OBJECT = "object"
TARGET_TYPES = (TARGET_ARUCO, TARGET_OBJECT)

# A detection stamped further than this in the future is bogus, not fresh.
MAX_FUTURE_STAMP_SEC = 0.5


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


# --------------------------------------------------------------------------
# Plain data types
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Pose2D:
    """A ground-plane pose: position in metres, heading (yaw) in radians."""

    x: float
    y: float
    yaw: float = 0.0
    frame_id: str = ""


@dataclass(frozen=True)
class MissionRequest:
    """What the operator asked for: which target, and where to look for it."""

    target_type: str
    destination: Pose2D
    target_id: int = -1
    target_label: str = ""
    timeout_sec: float = 0.0  # 0 = use MissionConfig.mission_timeout

    def validate(self) -> Optional[str]:
        """Return a reason the request is unusable, or None if it's fine."""
        if self.target_type not in TARGET_TYPES:
            return f"target_type must be one of {TARGET_TYPES}, got {self.target_type!r}"
        if self.target_type == TARGET_ARUCO and self.target_id < 0:
            return "an aruco mission needs target_id >= 0"
        if self.target_type == TARGET_OBJECT and not self.target_label.strip():
            return "an object mission needs a target_label, e.g. 'bottle'"
        d = self.destination
        if not all(math.isfinite(v) for v in (d.x, d.y, d.yaw)):
            return "destination x, y and yaw must be finite numbers"
        if not math.isfinite(self.timeout_sec) or self.timeout_sec < 0:
            return "timeout_sec must be >= 0"
        return None

    def describe(self) -> str:
        if self.target_type == TARGET_ARUCO:
            return f"aruco {self.target_id}"
        return f"object '{self.target_label}'"


@dataclass(frozen=True)
class Detection:
    """One sighting of a marker or object, already converted out of ROS."""

    target_type: str
    stamp: float  # seconds, on the same clock the state machine uses
    target_id: int = -1
    label: str = ""
    confidence: float = 1.0

    def describe(self) -> str:
        if self.target_type == TARGET_ARUCO:
            return f"aruco {self.target_id}"
        return f"object '{self.label}' ({self.confidence:.2f})"


@dataclass
class MissionConfig:
    """Tunables. Every field is also a ROS parameter on the mission node."""

    # Time limits in seconds. Hitting one fails the mission (see README).
    mission_timeout: float = 300.0
    navigate_timeout: float = 120.0
    search_timeout: float = 120.0
    approach_timeout: float = 90.0
    verify_timeout: float = 5.0
    # Bounded retries
    nav_max_retries: int = 2           # extra attempts after a failed drive to the destination
    max_reacquire_attempts: int = 2    # times we go back to SEARCH after losing the target etc.
    # Detections
    detection_max_age: float = 1.0     # older than this = stale, ignored
    target_lost_timeout: float = 3.0   # no fresh sighting this long during APPROACH = lost
    min_confidence: float = 0.5        # YOLO detections below this are ignored
    verify_min_detections: int = 3     # fresh sightings needed in VERIFY to call it done
    # Search pattern around the destination
    search_dwell: float = 3.0          # seconds to look around at each search pose
    search_spin_steps: int = 4         # headings to face at the destination (4 = every 90 deg)
    search_radius: float = 2.0         # metres; ring of search points around the destination
    search_ring_points: int = 4        # 0 = no ring, only turn in place
    # Approach / arrival
    stop_distance: float = 0.5         # metres short of the target to stop
    arrival_tolerance: float = 0.5     # approach "success" further than stop_distance + this = not arrived

    def validate(self) -> None:
        positive = (
            "mission_timeout", "navigate_timeout", "search_timeout", "approach_timeout",
            "verify_timeout", "detection_max_age", "target_lost_timeout",
        )
        for name in positive:
            if not getattr(self, name) > 0:
                raise ValueError(f"{name} must be > 0")
        non_negative = (
            "nav_max_retries", "max_reacquire_attempts", "search_dwell", "search_spin_steps",
            "search_radius", "search_ring_points", "stop_distance", "arrival_tolerance",
            "min_confidence",
        )
        for name in non_negative:
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0")
        if self.verify_min_detections < 1:
            raise ValueError("verify_min_detections must be >= 1")


# --------------------------------------------------------------------------
# Commands the state machine hands back to the ROS node
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class SendNavGoal:
    seq: int
    pose: Pose2D
    purpose: str


@dataclass(frozen=True)
class CancelNav:
    seq: int


@dataclass(frozen=True)
class SendApproach:
    seq: int
    target_type: str
    target_id: int
    target_label: str
    stop_distance: float


@dataclass(frozen=True)
class CancelApproach:
    seq: int


Command = Union[SendNavGoal, CancelNav, SendApproach, CancelApproach]


@dataclass(frozen=True)
class Transition:
    stamp: float
    from_state: str
    to_state: str
    detail: str


def build_search_pattern(
    center: Pose2D, spin_steps: int, radius: float, ring_points: int
) -> List[Tuple[Pose2D, str]]:
    """
    Poses to visit when the target isn't in view at the destination.

    1. Turn in place at the destination in `spin_steps` equal steps so the
       camera sweeps all the way around. Step 0 is the heading we arrived with,
       so that one isn't a goal.
    2. Drive to `ring_points` points on a circle of `radius` around the
       destination, facing outward, to look past whatever blocked the view from
       the centre.

    Deliberately simple -- a first pass to swap for a smarter pattern later.
    """
    poses: List[Tuple[Pose2D, str]] = []
    turns = max(spin_steps - 1, 0)
    for i in range(1, spin_steps):
        yaw = wrap_angle(center.yaw + 2.0 * math.pi * i / spin_steps)
        poses.append((Pose2D(center.x, center.y, yaw, center.frame_id), f"turn in place {i}/{turns}"))
    if radius > 0.0:
        for i in range(ring_points):
            angle = center.yaw + 2.0 * math.pi * i / ring_points
            pose = Pose2D(
                center.x + radius * math.cos(angle),
                center.y + radius * math.sin(angle),
                wrap_angle(angle),
                center.frame_id,
            )
            poses.append((pose, f"search point {i + 1}/{ring_points}"))
    return poses


# --------------------------------------------------------------------------
# The state machine
# --------------------------------------------------------------------------
class MissionStateMachine:
    """
    Runs one mission at a time. Not thread-safe: the ROS node holds a lock
    around every call.

    Every event method returns the list of commands the caller must carry out.
    Results for goals that were cancelled or replaced are recognised by their
    sequence number and ignored, so a late result can never move the mission.
    """

    def __init__(
        self,
        config: Optional[MissionConfig] = None,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.config = config or MissionConfig()
        self.config.validate()
        self._clock = clock

        self.state = IDLE
        self.previous_state = IDLE
        self.detail = "waiting for a mission"
        self.failure_reason = ""
        self.request: Optional[MissionRequest] = None
        self.transitions: List[Transition] = []

        self.nav_failures = 0
        self.reacquire_attempts = 0
        self.ignored_detections = 0
        self.stale_detections = 0
        self.last_ignored = ""

        self._seq = 0
        self._nav_seq: Optional[int] = None
        self._nav_purpose = ""
        self._approach_seq: Optional[int] = None
        self._mission_start = 0.0
        self._state_start = clock()
        self._last_seen: Optional[float] = None   # stamp of newest fresh matching detection
        self._verify_count = 0
        self._last_verify_stamp: Optional[float] = None
        self._search_queue: List[Tuple[Pose2D, str]] = []
        self._search_total = 0
        self._dwell_until: Optional[float] = None
        self._cmds: List[Command] = []

    # ------------------------------------------------------------- queries
    @property
    def is_active(self) -> bool:
        return self.state in ACTIVE_STATES

    @property
    def is_terminal(self) -> bool:
        return self.state in TERMINAL_STATES

    @property
    def succeeded(self) -> bool:
        return self.state == COMPLETE

    @property
    def mission_timeout(self) -> float:
        if self.request is not None and self.request.timeout_sec > 0:
            return self.request.timeout_sec
        return self.config.mission_timeout

    def state_elapsed(self) -> float:
        return max(0.0, self._clock() - self._state_start)

    def mission_elapsed(self) -> float:
        if self.request is None:
            return 0.0
        if self.is_terminal and self.transitions:
            return max(0.0, self.transitions[-1].stamp - self._mission_start)
        return max(0.0, self._clock() - self._mission_start)

    def target_description(self) -> str:
        return self.request.describe() if self.request is not None else ""

    # -------------------------------------------------------------- events
    def start(self, request: MissionRequest) -> List[Command]:
        """Begin a new mission. Raises if one is running or the request is bad."""
        if self.is_active:
            raise RuntimeError(f"a mission is already running (state {self.state})")
        error = request.validate()
        if error:
            raise ValueError(error)

        self.request = request
        self.failure_reason = ""
        self.nav_failures = 0
        self.reacquire_attempts = 0
        self.ignored_detections = 0
        self.stale_detections = 0
        self.last_ignored = ""
        self._nav_seq = None
        self._approach_seq = None
        self._last_seen = None
        self._search_queue = []
        self._dwell_until = None
        self._cmds = []
        self._mission_start = self._clock()

        d = request.destination
        self._goto(
            NAVIGATE,
            f"driving to the destination ({d.x:.2f}, {d.y:.2f}) to look for {request.describe()}",
        )
        self._send_nav(d, "destination")
        return self._flush()

    def on_nav_result(self, seq: int, succeeded: bool, detail: str = "") -> List[Command]:
        """A navigation goal finished (succeeded, failed, was rejected...)."""
        if seq != self._nav_seq or not self.is_active:
            return []
        self._nav_seq = None
        why = detail or "Nav2 reported failure"

        if self.state == NAVIGATE:
            if succeeded:
                self._enter_search("arrived at the destination")
            else:
                self.nav_failures += 1
                max_retries = self.config.nav_max_retries
                if self.nav_failures <= max_retries:
                    self._goto(
                        NAVIGATE,
                        f"navigation failed ({why}); retry {self.nav_failures}/{max_retries}",
                    )
                    self._send_nav(self.request.destination, "destination (retry)")
                else:
                    self._fail(
                        REASON_NAV_FAILED,
                        f"navigation to the destination failed {self.nav_failures} times ({why})",
                    )
        elif self.state == SEARCH:
            # Reached a search pose, or couldn't -- either way look around, then move on.
            if succeeded:
                self.detail = f"at {self._nav_purpose}; looking for {self.target_description()}"
            else:
                self.detail = f"couldn't reach {self._nav_purpose} ({why}); looking from here"
            self._dwell_until = self._clock() + self.config.search_dwell
        return self._flush()

    def on_approach_result(
        self, seq: int, succeeded: bool, final_distance: float = -1.0, detail: str = ""
    ) -> List[Command]:
        """The approach action finished."""
        if seq != self._approach_seq or self.state != APPROACH:
            return []
        self._approach_seq = None
        cfg = self.config
        limit = cfg.stop_distance + cfg.arrival_tolerance

        if not succeeded:
            self._reacquire_or_fail(
                REASON_APPROACH_FAILED, f"approach failed ({detail or 'no reason given'})"
            )
        elif final_distance >= 0.0 and final_distance > limit:
            self._reacquire_or_fail(
                REASON_APPROACH_FAILED,
                f"approach reported success but stopped {final_distance:.2f} m from the "
                f"target (more than {limit:.2f} m)",
            )
        else:
            where = f" {final_distance:.2f} m from the target" if final_distance >= 0.0 else ""
            self._verify_count = 0
            self._last_verify_stamp = None
            self._goto(
                VERIFY,
                f"approach finished{where}; waiting for a fresh look at {self.target_description()}",
            )
        return self._flush()

    def on_detection(self, det: Detection) -> List[Command]:
        """A marker/object was seen. Wrong targets and stale sightings are ignored."""
        if not self.is_active:
            return []
        if not self._matches(det):
            self.ignored_detections += 1
            self.last_ignored = det.describe()
            return []
        age = self._clock() - det.stamp
        if age > self.config.detection_max_age or age < -MAX_FUTURE_STAMP_SEC:
            self.stale_detections += 1
            return []
        if self._last_seen is None or det.stamp > self._last_seen:
            self._last_seen = det.stamp

        if self.state == SEARCH:
            self._start_approach(f"spotted {det.describe()}")
        elif self.state == VERIFY:
            # Only count sightings made after the rover stopped, one per image.
            is_new = self._last_verify_stamp is None or det.stamp > self._last_verify_stamp
            if det.stamp >= self._state_start and is_new:
                self._last_verify_stamp = det.stamp
                self._verify_count += 1
                needed = self.config.verify_min_detections
                if self._verify_count >= needed:
                    self._finish(
                        COMPLETE,
                        f"verified: saw {self.target_description()} {needed} times "
                        f"after stopping",
                    )
        return self._flush()

    def tick(self) -> List[Command]:
        """Call periodically: checks time limits, target loss and the search pattern."""
        if not self.is_active:
            return []
        cfg = self.config
        now = self._clock()

        if now - self._mission_start > self.mission_timeout:
            self._fail(
                REASON_TIMEOUT,
                f"mission time limit ({self.mission_timeout:.0f} s) reached during {self.state}",
            )
            return self._flush()

        in_state = now - self._state_start
        if self.state == NAVIGATE:
            if in_state > cfg.navigate_timeout:
                self._fail(
                    REASON_TIMEOUT,
                    f"navigation to the destination took longer than {cfg.navigate_timeout:.0f} s",
                )
        elif self.state == SEARCH:
            if in_state > cfg.search_timeout:
                self._search_exhausted(f"searched for {cfg.search_timeout:.0f} s")
            elif self._dwell_until is not None and now >= self._dwell_until:
                self._dwell_until = None
                self._next_search_pose()
        elif self.state == APPROACH:
            if in_state > cfg.approach_timeout:
                self._fail(
                    REASON_TIMEOUT, f"approach took longer than {cfg.approach_timeout:.0f} s"
                )
            elif self._last_seen is None or now - self._last_seen > cfg.target_lost_timeout:
                self._reacquire_or_fail(
                    REASON_TARGET_LOST,
                    f"lost sight of {self.target_description()} for over "
                    f"{cfg.target_lost_timeout:.1f} s during the approach",
                )
        elif self.state == VERIFY:
            if in_state > cfg.verify_timeout:
                self._reacquire_or_fail(
                    REASON_VERIFY_FAILED,
                    f"only {self._verify_count}/{cfg.verify_min_detections} fresh sightings of "
                    f"{self.target_description()} within {cfg.verify_timeout:.1f} s after stopping",
                )
        return self._flush()

    def cancel(self, detail: str = "operator cancelled the mission") -> List[Command]:
        """Operator cancel: stop whatever is running; nothing else gets sent after this."""
        if not self.is_active:
            return []
        self.failure_reason = REASON_CANCELLED
        self._finish(CANCELLED, detail)
        return self._flush()

    # ------------------------------------------------------------- helpers
    def _matches(self, det: Detection) -> bool:
        req = self.request
        if det.target_type != req.target_type or det.confidence < self.config.min_confidence:
            return False
        if req.target_type == TARGET_ARUCO:
            return det.target_id == req.target_id
        return det.label.strip().lower() == req.target_label.strip().lower()

    def _recently_seen(self) -> bool:
        return (
            self._last_seen is not None
            and self._clock() - self._last_seen <= self.config.detection_max_age
        )

    def _enter_search(self, detail: str) -> None:
        self._goto(SEARCH, f"{detail}; looking for {self.target_description()}")
        if self._recently_seen():
            self._start_approach(f"{detail}; {self.target_description()} already in view")
            return
        cfg = self.config
        self._search_queue = build_search_pattern(
            self.request.destination, cfg.search_spin_steps, cfg.search_radius,
            cfg.search_ring_points,
        )
        self._search_total = len(self._search_queue)
        self._dwell_until = self._clock() + cfg.search_dwell

    def _next_search_pose(self) -> None:
        if not self._search_queue:
            self._search_exhausted(
                f"finished the search pattern ({self._search_total} poses)"
            )
            return
        pose, label = self._search_queue.pop(0)
        self.detail = f"searching: driving to {label}"
        self._send_nav(pose, label)

    def _search_exhausted(self, why: str) -> None:
        target = self.target_description()
        if self._last_seen is not None:
            self._fail(REASON_TARGET_LOST, f"{why} without seeing {target} again")
            return
        notes = []
        if self.ignored_detections:
            notes.append(
                f"ignored {self.ignored_detections} other detections, e.g. {self.last_ignored}"
            )
        if self.stale_detections:
            notes.append(f"rejected {self.stale_detections} stale ones")
        suffix = f" ({'; '.join(notes)})" if notes else ""
        self._fail(REASON_TARGET_NOT_FOUND, f"{why} without seeing {target}{suffix}")

    def _start_approach(self, detail: str) -> None:
        cfg = self.config
        self._cancel_nav()
        self._dwell_until = None
        self._search_queue = []
        self._goto(APPROACH, f"{detail}; approaching to {cfg.stop_distance:.2f} m")
        self._approach_seq = self._next_seq()
        req = self.request
        self._cmds.append(
            SendApproach(
                self._approach_seq, req.target_type, req.target_id, req.target_label,
                cfg.stop_distance,
            )
        )

    def _reacquire_or_fail(self, reason: str, detail: str) -> None:
        self._cancel_approach()
        self._cancel_nav()
        self.reacquire_attempts += 1
        max_attempts = self.config.max_reacquire_attempts
        if self.reacquire_attempts <= max_attempts:
            self._enter_search(
                f"{detail}; searching again (attempt {self.reacquire_attempts}/{max_attempts})"
            )
        else:
            self._fail(reason, f"{detail}; no retries left")

    def _fail(self, reason: str, detail: str) -> None:
        self.failure_reason = reason
        self._finish(FAILED, detail)

    def _finish(self, state: str, detail: str) -> None:
        self._cancel_nav()
        self._cancel_approach()
        self._dwell_until = None
        self._search_queue = []
        self._goto(state, detail)

    def _goto(self, state: str, detail: str) -> None:
        now = self._clock()
        self.transitions.append(Transition(now, self.state, state, detail))
        self.previous_state = self.state
        self.state = state
        self.detail = detail
        self._state_start = now

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _send_nav(self, pose: Pose2D, purpose: str) -> None:
        self._cancel_nav()
        self._nav_seq = self._next_seq()
        self._nav_purpose = purpose
        self._cmds.append(SendNavGoal(self._nav_seq, pose, purpose))

    def _cancel_nav(self) -> None:
        if self._nav_seq is not None:
            self._cmds.append(CancelNav(self._nav_seq))
            self._nav_seq = None

    def _cancel_approach(self) -> None:
        if self._approach_seq is not None:
            self._cmds.append(CancelApproach(self._approach_seq))
            self._approach_seq = None

    def _flush(self) -> List[Command]:
        cmds, self._cmds = self._cmds, []
        return cmds
