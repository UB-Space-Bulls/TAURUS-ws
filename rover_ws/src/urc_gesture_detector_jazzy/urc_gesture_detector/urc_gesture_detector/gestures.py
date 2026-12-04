"""Gesture recognition and target locking from the TAURUS urc-detector branch."""

from dataclasses import dataclass
import json
import math
import time

import numpy as np

NOSE = 0
L_SH, R_SH, L_EL, R_EL, L_WR, R_WR = 5, 6, 7, 8, 9, 10
L_HIP, R_HIP = 11, 12
REQUIRED = [L_SH, R_SH, L_EL, R_EL, L_WR, R_WR]
JOINT_NAMES = {L_SH: "L shoulder", R_SH: "R shoulder", L_EL: "L elbow",
               R_EL: "R elbow", L_WR: "L wrist", R_WR: "R wrist",
               L_HIP: "L hip", R_HIP: "R hip"}
COMMANDS = {"FOLLOW": "FOLLOW", "STOP": "STAY", "COME": "COME", "FETCH": "FETCH"}


@dataclass
class GeometryConfig:
    kp_conf: float = 0.5
    min_torso_px: float = 12.0
    min_shoulder_ratio: float = 0.45
    straight_deg: float = 155.0
    up_deg: float = 45.0
    up_straight_deg: float = 135.0
    out_deg: float = 20.0
    down_deg: float = 55.0
    require_hips: bool = False
    camera_upright: bool = True


def angle_deg(a, b, c):
    ba, bc = a - b, c - b
    denom = np.linalg.norm(ba) * np.linalg.norm(bc)
    if denom < 1e-6:
        return 0.0
    return math.degrees(math.acos(float(np.clip(np.dot(ba, bc) / denom, -1, 1))))


def classify(kp, cf, config=None, relaxed=False):
    """Return FOLLOW/STOP/COME/FETCH/NEUTRAL/NONE/UNKNOWN and diagnostic geometry.

    UNKNOWN means untrusted geometry; NONE means visible but not a command.
    Neither is evidence of arms-down release. Default directions use the upright
    image axes so lifting a shoulder does not rotate the gesture reference.
    --shoulder-frame and --require-hips select body-relative reference frames.
    """
    cfg = config or GeometryConfig()
    kp, cf = np.asarray(kp, dtype=float), np.asarray(cf, dtype=float)
    if kp.shape != (17, 2) or cf.shape != (17,):
        return "UNKNOWN", {"reason": "expected COCO 17 keypoints with confidence"}
    required = REQUIRED + [L_HIP, R_HIP] if cfg.require_hips else REQUIRED
    missing = [joint for joint in required if
               not np.isfinite(kp[joint]).all() or not np.isfinite(cf[joint]) or
               cf[joint] < cfg.kp_conf or np.all(kp[joint] == 0)]
    if missing:
        names = [JOINT_NAMES[joint] for joint in missing]
        summary = ", ".join(names[:3]) + (", ..." if len(names) > 3 else "")
        return "UNKNOWN", {"reason": f"Weak/missing: {summary}", "missing_joints": names,
                           "hint": "Keep both shoulders, elbows and wrists in view."
                                   + (" Hips are required in this mode." if cfg.require_hips else " Hips are optional.")}

    shoulders = (kp[L_SH] + kp[R_SH]) / 2
    shoulder_w = float(np.linalg.norm(kp[L_SH] - kp[R_SH]))
    # Use shoulder width only as a plausibility/size scale, never as a required
    # wrist reach. Arm directions and extension use each arm's own segment lengths.
    torso = shoulder_w / 0.8
    body_frame = "shoulders (arms only)"
    if cfg.require_hips:
        hips = (kp[L_HIP] + kp[R_HIP]) / 2
        torso = float(np.linalg.norm(hips - shoulders))
        body_frame = "shoulders + hips"
    if torso < cfg.min_torso_px:
        return "UNKNOWN", {"reason": "body reference too small", "reference_px": torso}
    if cfg.require_hips:
        if not cfg.min_shoulder_ratio <= shoulder_w / torso <= 2.0:
            return "UNKNOWN", {"reason": "profile/implausible torso", "torso_px": torso}
        down = (hips - shoulders) / torso
        across = np.array([down[1], -down[0]])
        if abs(float(np.dot((kp[L_SH] - kp[R_SH]) / shoulder_w, down))) > 0.45:
            return "UNKNOWN", {"reason": "distorted torso"}
    else:
        across = (kp[R_SH] - kp[L_SH]) / shoulder_w
        if across[0] < 0:
            across = -across
        if across[0] < 0.3:
            return "UNKNOWN", {"reason": "shoulder line too steep; face the camera upright"}
        down = np.array([-across[1], across[0]])
        if cfg.camera_upright:
            # A raised arm naturally raises its shoulder. Treating that slope
            # as camera roll makes FOLLOW unnecessarily close to the UP limit.
            across, down = np.array([1.0, 0.0]), np.array([0.0, 1.0])
            body_frame = "upright camera (arms only)"

    margin = 5.0 if relaxed else 0.0
    extension = 0.6 if relaxed else 0.7
    arms = {}
    nose_valid = (cfg.require_hips and np.isfinite(kp[NOSE]).all() and np.isfinite(cf[NOSE]) and
                  cf[NOSE] >= cfg.kp_conf and not np.all(kp[NOSE] == 0))
    for side, (sh, el, wr) in {"L": (L_SH, L_EL, L_WR),
                               "R": (R_SH, R_EL, R_WR)}.items():
        arm = (kp[wr] - kp[sh]) / torso
        upper = (kp[el] - kp[sh]) / torso
        fore = (kp[wr] - kp[el]) / torso
        length = float(np.linalg.norm(arm))
        upper_length, fore_length = float(np.linalg.norm(upper)), float(np.linalg.norm(fore))
        reach = upper_length + fore_length
        # Reject degenerate and implausibly long projected limbs.
        if (not 0.15 <= upper_length <= 1.8 or not 0.15 <= fore_length <= 1.8 or
                not 0.25 <= upper_length / fore_length <= 4 or length < 1e-6):
            return "UNKNOWN", {"reason": f"Implausible {side} arm geometry",
                               "hint": "Keep the whole arm visible and face the camera."}
        vertical = float(np.dot(arm, down))
        outward_sign = 1 if np.dot(kp[sh] - shoulders, across) > 0 else -1
        outward = float(np.dot(arm, across) * outward_sign)
        elbow = angle_deg(kp[sh], kp[el], kp[wr])
        straight = elbow >= cfg.straight_deg - margin
        above_head = vertical < -(0.45 if relaxed else 0.5) * reach
        if nose_valid:
            above_head = above_head and np.dot(kp[wr] - kp[NOSE], down) < -0.12 * torso
        up_tilt = math.degrees(math.acos(float(np.clip(-vertical / length, -1, 1))))
        up_checks = {
            "raise wrist higher": above_head,
            "open elbow a little": elbow >= cfg.up_straight_deg - margin,
            "point arm further upward": up_tilt <= cfg.up_deg + margin,
            "raise elbow above shoulder": np.dot(upper, down) < -0.05 * reach,
            "raise wrist above elbow": np.dot(fore, down) < -0.05 * reach}
        up = all(up_checks.values())
        out = (straight and outward > extension * reach and
               outward / length >= math.cos(math.radians(cfg.out_deg + margin)) and
               np.dot(upper, across) * outward_sign > 0.1 * reach and
               np.dot(fore, across) * outward_sign > 0.1 * reach)
        # A resting arm may angle away from the body or bend at the elbow.
        # Still require the wrist well below its shoulder and the elbow below
        # its shoulder; a forearm pointing back up is not arms-down release.
        down_tilt = math.degrees(math.acos(float(np.clip(vertical / length, -1, 1))))
        down_checks = {
            "wrist below shoulder": vertical > 0.45 * reach,
            "elbow below shoulder": np.dot(upper, down) > 0.1 * reach,
            "forearm not pointing up": np.dot(fore, down) >= -0.05 * reach,
            "arm near downward": down_tilt <= cfg.down_deg + margin}
        lowered = all(down_checks.values())
        arms[side] = {"up": bool(up), "out": bool(out), "down": bool(lowered),
                      "state": "UP" if up else "OUT" if out else "DOWN" if lowered else "OTHER",
                      "elbow_deg": round(elbow, 1), "down_tilt_deg": round(down_tilt, 1),
                      "up_tilt_deg": round(up_tilt, 1),
                      "up_rejected": [name for name, passed in up_checks.items() if not passed],
                      "down_rejected": [name for name, passed in down_checks.items() if not passed]}

    left, right = arms["L"], arms["R"]
    if left["up"] and right["up"]:
        label = "STOP"
    elif (left["up"] and right["down"]) or (right["up"] and left["down"]):
        label = "FOLLOW"
    elif left["out"] and right["out"]:
        label = "COME"
    elif (left["out"] and right["down"]) or (right["out"] and left["down"]):
        label = "FETCH"
    elif left["down"] and right["down"]:
        label = "NEUTRAL"
    else:
        label = "NONE"
    detail = {"reason": "ok" if label != "NONE" else "Arms visible; no matching gesture",
              "reference_px": round(torso, 1), "body_frame": body_frame, "arms": arms}
    if label == "NONE":
        raised = [side for side in arms if arms[side]["up"]]
        if len(raised) == 1:
            other = "R" if raised[0] == "L" else "L"
            detail["reason"] = f"FOLLOW blocked: {other} arm not down"
            detail["hint"] = f"{other} arm: " + "; ".join(arms[other]["down_rejected"])
        else:
            sideways = [side for side in arms if arms[side]["out"]]
            near_up = [side for side, arm in arms.items() if arm["up_tilt_deg"] < 75]
            if len(sideways) == 1:
                other = "R" if sideways[0] == "L" else "L"
                detail["reason"] = f"FETCH blocked: {other} arm not down"
                detail["hint"] = f"{other} arm: " + "; ".join(arms[other]["down_rejected"])
            elif near_up:
                detail["hint"] = " | ".join(
                    f"{side}: " + "; ".join(arms[side]["up_rejected"]) for side in near_up)
            else:
                detail["hint"] = "FETCH: one arm sideways, other down | COME: both sideways."
    return label, detail


class GestureDebouncer:
    """Neutral release, continuous holds, cooldown and priority STOP.

    Pass capture/source time, never inference elapsed time for recorded clips.
    Missing observations break holds. Long gaps also disarm motion commands.
    """
    def __init__(self, hold_sec=0.7, release_sec=0.4, cooldown_sec=1.2,
                 stop_sec=0.35, max_gap_sec=0.25, loss_sec=0.4):
        self.hold_sec, self.release_sec = hold_sec, release_sec
        self.cooldown_sec, self.stop_sec = cooldown_sec, stop_sec
        self.max_gap_sec, self.loss_sec = max_gap_sec, loss_sec
        self.last_fire = -math.inf
        self.reset()

    def reset(self):
        self.armed = False
        self.stop_latched = False
        self.candidate = "NONE"
        self.cand_since = None
        self.neutral_since = None
        self.unknown_since = None
        self.last_time = None
        self.samples = 0
        self.confirmed = "NONE"

    def update(self, raw, now=None):
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError("timestamp must be finite")
        if self.last_time is not None:
            if now <= self.last_time:
                raise ValueError("timestamps must increase")
            if now - self.last_time > self.max_gap_sec:
                self.armed = False
                self.candidate, self.cand_since = "NONE", None
                self.neutral_since = None
        self.last_time = now

        if raw == "UNKNOWN":
            if self.unknown_since is None:
                self.unknown_since = now
            if now - self.unknown_since >= self.loss_sec:
                self.armed = False
        else:
            self.unknown_since = None
        if raw == "NEUTRAL":
            if self.neutral_since is None:
                self.neutral_since = now
            if now - self.neutral_since >= self.release_sec:
                self.armed = True
                self.stop_latched = False
        else:
            self.neutral_since = None

        if raw not in COMMANDS:
            self.candidate, self.cand_since, self.samples = "NONE", None, 0
            return self.confirmed, 0.0, False
        if raw != self.candidate or self.cand_since is None:
            self.candidate, self.cand_since, self.samples = raw, now, 1
        else:
            self.samples += 1
        required = self.stop_sec if raw == "STOP" else self.hold_sec
        progress = min((now - self.cand_since) / required, 1.0)
        allowed = ((raw == "STOP" and not self.stop_latched) or
                   (raw != "STOP" and self.armed and
                    now - self.last_fire >= self.cooldown_sec))
        fired = allowed and progress >= 1.0 and self.samples >= 3
        if fired:
            self.confirmed, self.last_fire, self.armed = raw, now, False
            if raw == "STOP":
                self.stop_latched = True
        return self.confirmed, progress, bool(fired)


def box_iou(a, b):
    lo, hi = np.maximum(a[:2], b[:2]), np.minimum(a[2:], b[2:])
    intersection = float(np.prod(np.maximum(hi - lo, 0)))
    union = float(np.prod(np.maximum(a[2:] - a[:2], 0)) +
                  np.prod(np.maximum(b[2:] - b[:2], 0)) - intersection)
    return intersection / max(union, 1e-6)


class TargetLock:
    def __init__(self, target_id=None, auto=True, loss_sec=0.6):
        self.target_id, self.auto, self.loss_sec = target_id, auto, loss_sec
        self.last_seen = None
        self.missing = False
        self.blocked = False

    def select(self, target_id):
        self.target_id, self.last_seen, self.blocked = target_id, None, False
        self.missing = False

    def update(self, ids, boxes, now):
        if self.blocked:
            return None, "reselect target"
        if self.target_id is None and self.auto and len(ids) == 1:
            self.target_id = int(ids[0])
        matches = np.flatnonzero(ids == self.target_id) if self.target_id is not None else []
        if len(matches) != 1:
            self.missing = True
            if self.last_seen is not None and now - self.last_seen > self.loss_sec:
                self.blocked = True
            return None, "target missing / select astronaut"
        idx = int(matches[0])
        # Slow inference alone is not evidence that the tracked person vanished.
        if self.missing and self.last_seen is not None and now - self.last_seen > self.loss_sec:
            self.blocked = True
            return None, "target lost; reselect"
        if any(box_iou(boxes[idx], box) > 0.25 for j, box in enumerate(boxes) if j != idx):
            self.blocked = True
            return None, "overlapping people; reselect"
        self.last_seen = now
        self.missing = False
        return idx, "locked"


def crop_bounds(box, shape, padding=0.4):
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) * padding, (y2 - y1) * padding
    h, w = shape[:2]
    return (max(0, int(x1 - dx)), max(0, int(y1 - dy)),
            min(w, int(math.ceil(x2 + dx))), min(h, int(math.ceil(y2 + dy))))


def match_crop_pose(boxes, target_box):
    scores = np.array([box_iou(box, target_box) for box in boxes])
    if len(scores) == 0 or scores.max() < 0.3:
        return None
    order = np.argsort(scores)[::-1]
    if len(order) > 1 and scores[order[0]] - scores[order[1]] < 0.15:
        return None
    return int(order[0])


def pose_arrays(result):
    if result.keypoints is None or result.keypoints.conf is None:
        return None, None
    return result.keypoints.xy.cpu().numpy(), result.keypoints.conf.cpu().numpy()


def pose_quality(kp, cf, required):
    """Prefer refinement only when it improves confidence in required joints."""
    scores = np.asarray(cf[required], dtype=float).copy()
    valid = (np.isfinite(kp[required]).all(axis=1) & np.isfinite(scores) &
             ~np.all(kp[required] == 0, axis=1))
    scores[~valid] = 0
    return float(scores.min()), float(scores.mean())


def status_rows(raw, confirmed, progress, mode, target_id, fps, armed, detail, target_status):
    arms = detail.get("arms", {})
    arm_text = " | ".join(
        f"{side} arm: {arm['state']} (elbow {arm['elbow_deg']:.0f} deg"
        + (f", down tilt {arm['down_tilt_deg']:.0f} deg" if arm['state'] == "OTHER" else "") + ")"
        for side, arm in arms.items())
    hint = detail.get("hint", "FOLLOW: one up | STAY: both up | FETCH: one sideways | COME: both sideways")
    if mode == "GESTURE" and raw in COMMANDS and raw != "STOP" and not armed:
        hint = "Gesture recognized. Lower both arms briefly to rearm, then repeat it."
    current = "FETCH (LONG RANGE)" if raw == "FETCH" else raw
    return [f"GESTURE NOW: {current} | last command: {confirmed} | hold {progress:.0%}",
            f"MODE {mode} | target {target_id} | {fps:.1f} FPS | {target_status}",
            f"{'ARMED' if armed else 'NEED ARMS DOWN'} | {detail['reason']}",
            f"{detail.get('body_frame', 'Arms')}: " + (arm_text or
                "Keep both wrists, elbows and shoulders visible."),
            hint]


def draw_status_panel(frame, rows):
    """Append feedback below the image so it never covers the hands or pose."""
    import cv2

    height, width = frame.shape[:2]
    panel = cv2.copyMakeBorder(frame, 0, 32 * len(rows) + 12, 0, 0,
                               cv2.BORDER_CONSTANT, value=(0, 0, 0))
    for row, text in enumerate(rows):
        text_width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)[0][0]
        scale = 0.7 * min(1.0, max(width - 20, 1) / max(text_width, 1))
        color = (0, 255, 255) if row == 0 else (255, 255, 255)
        cv2.putText(panel, text, (10, height + 26 + 32 * row),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2)
    return panel


def send_command(label, event=None, publisher=None):
    """Only accepted command intents reach this hook; supervisor owns movement."""
    payload = dict(event or {})
    payload.update(command=COMMANDS[label], label=label, source="gesture",
                   emitted_unix=time.time())
    if label == "FETCH":
        payload["range_mode"] = "long"
    message = json.dumps(payload, separators=(",", ":"), allow_nan=False)
    print(message, flush=True)
    if publisher is not None:
        from std_msgs.msg import String
        publisher.publish(String(data=message))
    return payload
