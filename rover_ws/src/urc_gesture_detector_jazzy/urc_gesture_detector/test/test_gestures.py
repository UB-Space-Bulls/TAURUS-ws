import json
import math
import numpy as np

from urc_gesture_detector.gestures import (
    NOSE, R_EL, R_SH, R_WR, R_HIP, L_EL, L_SH, L_WR, L_HIP, REQUIRED,
    GeometryConfig,
    GestureDebouncer,
    TargetLock,
    classify,
    crop_bounds,
    match_crop_pose,
    pose_quality,
    send_command,
    status_rows,
)


def test_upstream_gestures():
    """Deterministic geometry, time, identity and crop regressions; no models."""
    kp = np.zeros((17, 2), dtype=float)
    kp[[NOSE, L_SH, R_SH, L_HIP, R_HIP]] = [
        [200, 70], [150, 110], [250, 110], [160, 210], [240, 210]]
    cf = np.ones(17)

    def pose(left, right):
        p = kp.copy()
        for sh, el, wr, state in [(L_SH, L_EL, L_WR, left), (R_SH, R_EL, R_WR, right)]:
            sign = -1 if sh == L_SH else 1
            delta = {"up": [0, -60], "down": [0, 60], "out": [sign * 60, 0]}[state]
            p[el] = p[sh] + delta
            p[wr] = p[sh] + np.array(delta) * 2
        return p

    count = 0

    def check(condition, name):
        nonlocal count
        if not condition:
            raise AssertionError(name)
        count += 1

    for left, right, expected in [("up", "down", "FOLLOW"), ("down", "up", "FOLLOW"),
                                   ("up", "up", "STOP"), ("out", "out", "COME"),
                                   ("out", "down", "FETCH"), ("down", "out", "FETCH"),
                                   ("down", "down", "NEUTRAL"), ("up", "out", "NONE")]:
        p = pose(left, right)
        for scale in [0.15, 1.0, 3.0]:
            for rotation in [-20, 0, 20]:
                theta = math.radians(rotation)
                rot = np.array([[math.cos(theta), -math.sin(theta)],
                                [math.sin(theta), math.cos(theta)]])
                check(classify(p @ rot.T * scale + 500, cf,
                               GeometryConfig(camera_upright=False))[0] == expected,
                      f"{expected}, scale {scale}, roll {rotation}")
    p = pose("up", "down")
    weak = cf.copy()
    weak[R_WR] = 0.1
    check(classify(p, weak)[0] == "UNKNOWN", "opposite wrist required")
    check(classify(p, np.full(17, np.nan))[0] == "UNKNOWN", "NaN confidence")
    check(classify(np.full((17, 2), np.nan), cf)[0] == "UNKNOWN", "NaN coordinates")
    check(classify(p * 0.05 + 500, cf)[0] == "UNKNOWN", "tiny torso")
    profile = p.copy()
    profile[:, 0] = 200 + (profile[:, 0] - 200) * 0.2
    check(classify(profile, cf)[0] == "UNKNOWN", "profile")
    hidden_nose = cf.copy()
    hidden_nose[NOSE] = 0
    check(classify(p, hidden_nose)[0] == "FOLLOW", "head fallback")
    bent = p.copy()
    bent[L_EL] += [65, 30]
    check(classify(bent, cf)[0] != "FOLLOW", "bent arm/head scratch")
    boundary = p.copy()
    tilt = math.radians(GeometryConfig().up_deg + 2)
    boundary[L_EL] = p[L_SH] + [60 * math.sin(tilt), -60 * math.cos(tilt)]
    boundary[L_WR] = p[L_SH] + [120 * math.sin(tilt), -120 * math.cos(tilt)]
    check(classify(boundary, cf)[0] == "NONE" and
          classify(boundary, cf, relaxed=True)[0] == "FOLLOW", "angular hysteresis")

    # Approximate visible shoulder/elbow/wrist positions traced from the user's
    # two example images. Confidence is assumed here to isolate geometry; this
    # does not test model accuracy or estimate confidence from the box label.
    examples = {
        "FOLLOW": [[262, 326], [125, 384], [314, 242], [110, 494], [337, 120], [109, 639]],
        "STOP": [[263, 373], [110, 376], [288, 227], [89, 239], [279, 77], [123, 97]]}
    example_conf = np.zeros(17)
    example_conf[REQUIRED] = 1
    example_rng = np.random.default_rng(11)
    for expected, points in examples.items():
        example = np.full((17, 2), np.nan)
        example[REQUIRED] = points
        for mirror in [-1, 1]:
            transformed = example * [mirror, 1] + [500, 0]
            check(classify(transformed, example_conf)[0] == expected,
                  f"user image geometry: {expected}, mirror {mirror}")
            observed = [classify(transformed + example_rng.normal(0, 3, transformed.shape), example_conf)[0]
                        for _ in range(30)]
            check(all(label == expected for label in observed),
                  f"user image geometry tolerates 3px joint jitter: {expected}, mirror {mirror}")
        check(classify(example, example_conf, GeometryConfig(camera_upright=False))[0] == expected,
              f"shoulder-relative mode remains available for {expected}")

    def raised_arm(p, side, tilt, bend):
        sh, el, wr = ((L_SH, L_EL, L_WR) if side == "L" else (R_SH, R_EL, R_WR))
        sign = -1 if side == "L" else 1
        upper_angle, fore_angle = math.radians(tilt + bend / 2), math.radians(tilt - bend / 2)
        p[el] = p[sh] + [sign * 60 * math.sin(upper_angle), -60 * math.cos(upper_angle)]
        p[wr] = p[el] + [sign * 60 * math.sin(fore_angle), -60 * math.cos(fore_angle)]
        return p

    for command in ["FOLLOW_L", "FOLLOW_R", "STOP"]:
        for tilt, bend in [(35, 30), (44, 40), (15, 40)]:
            natural = pose("down", "down")
            if command != "FOLLOW_R":
                raised_arm(natural, "L", tilt, bend)
            if command != "FOLLOW_L":
                raised_arm(natural, "R", max(0, tilt - 8), max(0, bend - 10))
            expected = "STOP" if command == "STOP" else "FOLLOW"
            for roll in [-20, 0, 20]:
                theta = math.radians(roll)
                rot = np.array([[math.cos(theta), -math.sin(theta)],
                                [math.sin(theta), math.cos(theta)]])
                for mirror in [-1, 1]:
                    transformed = (natural * [mirror, 1]) @ rot.T + 500
                    configs = [GeometryConfig(camera_upright=False), GeometryConfig(require_hips=True)]
                    if roll == 0:
                        configs.append(GeometryConfig())
                    for config in configs:
                        check(classify(transformed, cf, config)[0] == expected,
                              f"comfortable {command}, tilt {tilt}, bend {bend}, roll {roll}, mirror {mirror}, config {config}")
    for tilt, bend, name in [(65, 0, "too sideways"), (0, 75, "sharply folded"),
                              (30, 90, "head scratch")]:
        rejected = raised_arm(pose("down", "down"), "L", tilt, bend)
        check(classify(rejected, cf)[0] not in ("FOLLOW", "STOP"), f"raised arm rejects {name}")
        raised_arm(rejected, "R", tilt, bend)
        check(classify(rejected, cf)[0] not in ("FOLLOW", "STOP"), f"both raised arms reject {name}")
    bent_out = raised_arm(raised_arm(pose("down", "down"), "L", 90, 40), "R", 90, 40)
    check(classify(bent_out, cf)[0] == "NONE", "raised-arm elbow tolerance does not loosen COME")

    # Small keypoint noise should not require re-aligning a comfortable raised pose.
    rng = np.random.default_rng(7)
    for command in ["FOLLOW_L", "FOLLOW_R", "STOP"]:
        natural = pose("down", "down")
        if command != "FOLLOW_R":
            raised_arm(natural, "L", 35, 30)
        if command != "FOLLOW_L":
            raised_arm(natural, "R", 30, 35)
        replay, events = GestureDebouncer(), []
        for frame_no, sample in enumerate([pose("down", "down")] * 12 + [natural] * 30):
            observed, _ = classify(sample + rng.normal(0, 1, sample.shape), cf)
            accepted, _, fired = replay.update(observed, (frame_no + 1) * 0.05)
            if fired:
                events.append(accepted)
        check(events == ["STOP" if command == "STOP" else "FOLLOW"],
              f"comfortable {command} confirms once despite small keypoint noise")

    arms_conf = np.zeros(17)
    arms_conf[REQUIRED] = 1
    for left, right, expected in [("up", "down", "FOLLOW"), ("down", "up", "FOLLOW"),
                                   ("up", "up", "STOP"), ("out", "out", "COME"),
                                   ("out", "down", "FETCH"), ("down", "out", "FETCH"),
                                   ("down", "down", "NEUTRAL")]:
        for arm_scale in [0.6, 1.0, 1.5]:
            upper_body = pose(left, right)
            for sh, el, wr in [(L_SH, L_EL, L_WR), (R_SH, R_EL, R_WR)]:
                upper_body[[el, wr]] = upper_body[sh] + (
                    upper_body[[el, wr]] - upper_body[sh]) * arm_scale
            # Everything except the arm chains is absent, including face and hips.
            upper_body[arms_conf == 0] = np.nan
            for mirror in [1, -1]:
                theta = math.radians(15)
                rot = np.array([[math.cos(theta), -math.sin(theta)],
                                [math.sin(theta), math.cos(theta)]])
                transformed = (upper_body * [mirror, 1]) @ rot.T + 500
                label, detail = classify(transformed, arms_conf)
                check(label == expected,
                      f"arms only {expected}, arm scale {arm_scale}, mirror {mirror}, roll 15")
                check(detail.get("body_frame") == "upright camera (arms only)", "uses upright camera frame")
    upper_body = pose("up", "down")
    upper_body[[L_HIP, R_HIP]] = np.nan
    check(classify(upper_body, arms_conf, GeometryConfig(require_hips=True))[0] == "UNKNOWN",
          "full-torso mode still requires hips")
    missing_wrist = arms_conf.copy()
    missing_wrist[R_WR] = 0
    label, detail = classify(upper_body, missing_wrist)
    check(label == "UNKNOWN" and detail.get("missing_joints") == ["R wrist"],
          "missing wrist identified; absent hips do not veto arm-only poses")
    check("R wrist" in status_rows(label, "NONE", 0, "GESTURE", 1, 30, False,
                                   detail, "locked")[2], "missing wrist visible in feedback")
    check(classify(pose("up", "up"), cf, GeometryConfig(require_hips=True))[0] == "STOP",
          "full-torso mode recognizes STOP")
    unrelated_head = pose("up", "down")
    unrelated_head[NOSE] = [200, -500]
    check(classify(unrelated_head, cf)[0] == "FOLLOW",
          "arm-only classification is independent of face estimates")

    # FOLLOW regressions: real resting-arm shapes, not only vertical sticks.
    resting_shapes = {
        "diagonal 50 degrees": ([46, 39], [92, 78]),
        "bent beside waist": ([80, 60], [40, 70]),
        "short projected forearm": ([35, 50], [55, 65])}
    for lowered_side in ["L", "R"]:
        sh, el, wr = ((L_SH, L_EL, L_WR) if lowered_side == "L" else (R_SH, R_EL, R_WR))
        sign = -1 if lowered_side == "L" else 1
        for name, (elbow, wrist) in resting_shapes.items():
            resting = pose("down", "up") if lowered_side == "L" else pose("up", "down")
            resting[el] = resting[sh] + np.array(elbow) * [sign, 1]
            resting[wr] = resting[sh] + np.array(wrist) * [sign, 1]
            for roll in [-20, 0, 20]:
                theta = math.radians(roll)
                rot = np.array([[math.cos(theta), -math.sin(theta)],
                                [math.sin(theta), math.cos(theta)]])
                for mirror in [-1, 1]:
                    transformed = (resting * [mirror, 1]) @ rot.T + 500
                    configs = [GeometryConfig(camera_upright=False), GeometryConfig(require_hips=True)]
                    if roll == 0:
                        configs.append(GeometryConfig())
                    for config in configs:
                        label, detail = classify(transformed, cf, config)
                        check(label == "FOLLOW" and detail["arms"][lowered_side]["down"],
                              f"FOLLOW: {lowered_side} {name}, roll {roll}, mirror {mirror}, config {config}")
    not_down_shapes = {
        "sideways": ([60, 0], [120, 0]),
        "too far sideways": ([52, 30], [104, 60]),
        "forearm back up": ([60, 90], [40, 40]),
        "wrist above shoulder": ([60, 30], [40, -40])}
    for name, (elbow, wrist) in not_down_shapes.items():
        other = pose("up", "down")
        other[R_EL], other[R_WR] = other[R_SH] + elbow, other[R_SH] + wrist
        label, detail = classify(other, cf)
        check(label == "NONE" and not detail["arms"]["R"]["down"], f"reject FOLLOW: {name}")
        check(detail["reason"] == "FOLLOW blocked: R arm not down" and bool(detail["hint"]),
              f"explain rejected lowered arm: {name}")
    check("rearm" in status_rows("FOLLOW", "STOP", 1, "GESTURE", 1, 30, False,
                                  {"reason": "ok"}, "locked")[-1],
          "explain recognized FOLLOW that needs arms-down release")
    for name, (elbow, wrist) in resting_shapes.items():
        neutral = pose("down", "down")
        for sh, el, wr, sign in [(L_SH, L_EL, L_WR, -1), (R_SH, R_EL, R_WR, 1)]:
            neutral[el] = neutral[sh] + np.array(elbow) * [sign, 1]
            neutral[wr] = neutral[sh] + np.array(wrist) * [sign, 1]
        for raised_side in ["L", "R"]:
            follow = neutral.copy()
            sh, el, wr = ((L_SH, L_EL, L_WR) if raised_side == "L" else (R_SH, R_EL, R_WR))
            follow[el], follow[wr] = follow[sh] + [0, -60], follow[sh] + [0, -120]
            replay, emitted, timestamp = GestureDebouncer(), [], 0.0
            for sample in [neutral] * 12 + [follow] * 30:
                timestamp = round(timestamp + 0.05, 6)
                observed, _ = classify(sample, arms_conf)
                accepted, _, fired = replay.update(observed, timestamp)
                if fired:
                    emitted.append(accepted)
            check(emitted == ["FOLLOW"], f"natural neutral -> held FOLLOW once: {name}, {raised_side}")

    deb = GestureDebouncer()
    tick = 0.0

    def feed(label, seconds):
        nonlocal tick
        events = []
        for _ in range(int(round(seconds / 0.05))):
            tick = round(tick + 0.05, 6)
            accepted, _, fired = deb.update(label, tick)
            if fired:
                events.append(accepted)
        return events

    check(not feed("FOLLOW", 1.0), "startup needs neutral")
    feed("NEUTRAL", 0.5)
    check(feed("FOLLOW", 0.85) == ["FOLLOW"], "held FOLLOW")
    check(not feed("FOLLOW", 2), "no repeated hold")
    check(not feed("UNKNOWN", 0.6) and not feed("FOLLOW", 1), "loss is not release")
    check(feed("STOP", 0.5) == ["STOP"], "STOP bypasses disarmed state")
    check(not feed("STOP", 1), "STOP does not repeat")
    check(not feed("COME", 1), "new motion command needs neutral")
    feed("NEUTRAL", 0.5)
    check(feed("COME", 0.85) == ["COME"], "rearmed COME")
    feed("NEUTRAL", 0.5)
    check(feed("FOLLOW", 0.85) == ["FOLLOW"], "different command after release")
    check(feed("STOP", 0.5) == ["STOP"], "STOP bypasses cooldown")
    feed("NEUTRAL", 0.5)
    feed("FOLLOW", 0.4)
    feed("UNKNOWN", 0.05)
    check(not feed("FOLLOW", 0.4), "missing sample breaks hold")
    deb.update("NEUTRAL", tick + 1)
    tick += 1
    check(not feed("COME", 1), "long interval disarms")
    try:
        deb.update("NEUTRAL", tick)
    except ValueError:
        check(True, "reject repeated timestamp")
    else:
        check(False, "reject repeated timestamp")

    deb, tick = GestureDebouncer(cooldown_sec=3), 0.0
    feed("NEUTRAL", 0.5)
    feed("FOLLOW", 0.85)
    feed("NEUTRAL", 0.5)
    check(not feed("COME", 0.85), "motion cooldown applies across commands")
    check(feed("COME", 1.7) == ["COME"], "motion accepted after cooldown")
    check(feed("STOP", 0.5) == ["STOP"], "priority STOP during motion cooldown")
    feed("UNKNOWN", 0.6)
    check(not feed("STOP", 0.6), "loss does not unlatch STOP")

    sparse = GestureDebouncer(stop_sec=0.1)
    sparse.update("STOP", 0)
    check(not sparse.update("STOP", 0.2)[2], "two sparse samples cannot confirm")

    for side in ["L", "R"]:
        fetch_pose = pose("out", "down") if side == "L" else pose("down", "out")
        replay, events = GestureDebouncer(), []
        for frame_no, sample in enumerate([pose("down", "down")] * 12 + [fetch_pose] * 45):
            observed, _ = classify(sample, arms_conf)
            accepted, _, fired = replay.update(observed, (frame_no + 1) * 0.05)
            if fired:
                events.append(accepted)
        check(events == ["FETCH"], f"held {side}-arm FETCH emits once after neutral")
    deb, tick = GestureDebouncer(), 0.0
    check(not feed("FETCH", 1), "FETCH needs neutral at startup")
    feed("NEUTRAL", 0.5)
    check(feed("FETCH", 0.85) == ["FETCH"], "held FETCH")
    check(not feed("FETCH", 1), "FETCH does not repeat")
    check(feed("STOP", 0.5) == ["STOP"], "STOP interrupts FETCH")
    check(not feed("FETCH", 1), "FETCH after STOP needs neutral")
    feed("NEUTRAL", 0.5)
    check(feed("FETCH", 0.85) == ["FETCH"], "FETCH rearmed after STOP")
    feed("UNKNOWN", 0.6)
    check(not feed("FETCH", 1), "missing pose does not rearm FETCH")
    inward = pose("out", "down")
    inward[L_EL], inward[L_WR] = inward[L_SH] + [60, 0], inward[L_SH] + [120, 0]
    check(classify(inward, cf)[0] == "NONE", "cross-body arm does not trigger FETCH")
    bent_fetch = raised_arm(pose("down", "down"), "L", 90, 60)
    check(classify(bent_fetch, cf)[0] == "NONE", "folded sideways arm does not trigger FETCH")
    fetch_boundary = raised_arm(pose("down", "down"), "L", 68, 0)
    check(classify(fetch_boundary, cf)[0] == "NONE" and
          classify(fetch_boundary, cf, relaxed=True)[0] == "FETCH", "FETCH angular hysteresis")
    weak_fetch = cf.copy()
    weak_fetch[L_WR] = 0
    check(classify(pose("out", "down"), weak_fetch)[0] == "UNKNOWN", "FETCH still requires its wrist")
    fetch_rows = status_rows("FETCH", "NONE", 0.5, "GESTURE", 1, 30, False,
                             {"reason": "ok"}, "locked")
    check("LONG RANGE" in fetch_rows[0] and "rearm" in fetch_rows[-1], "FETCH range and release in UI")
    import io
    from contextlib import redirect_stdout
    output = io.StringIO()
    with redirect_stdout(output):
        payload = send_command("FETCH", {"track_id": 5, "sequence": 1})
    check(json.loads(output.getvalue()) == payload and payload["command"] == "FETCH" and
          payload["range_mode"] == "long" and payload["track_id"] == 5,
          "FETCH JSON intent declares long-range rover behavior")
    weak_pose = cf.copy()
    weak_pose[R_WR] = 0.2
    check(pose_quality(p, cf, REQUIRED) > pose_quality(p, weak_pose, REQUIRED),
          "refinement must improve weakest required joint")
    invalid_pose = p.copy()
    invalid_pose[R_WR] = np.nan
    check(pose_quality(p, weak_pose, REQUIRED) > pose_quality(invalid_pose, cf, REQUIRED),
          "a missing refined wrist cannot displace a visible wrist")

    boxes = np.array([[0, 0, 100, 200], [300, 0, 500, 400]], dtype=float)
    lock = TargetLock()
    check(lock.update(np.array([1, 2]), boxes, 0)[0] is None, "multiple people need selection")
    lock.select(1)
    check(lock.update(np.array([1, 2]), boxes, 0.1)[0] == 0, "selected person not biggest")
    check(lock.update(np.array([2]), boxes[1:], 0.2)[0] is None, "never switch to bystander")
    check(lock.update(np.array([1]), boxes[:1], 1)[0] is None and lock.blocked,
          "reappearance after loss needs reselection")
    lock.select(1)
    check(lock.update(np.array([1, 2]), np.array([boxes[0], boxes[0]]), 2)[0] is None,
          "overlap blocks identity")
    lock = TargetLock()
    lock.update(np.array([1]), boxes[:1], 0)
    check(lock.update(np.array([1]), boxes[:1], 3)[0] == 0 and not lock.blocked,
          "slow first inference does not permanently block a continuously visible target")
    lock.update(np.empty(0, dtype=int), np.empty((0, 4)), 3.1)
    check(lock.update(np.array([1]), boxes[:1], 3.2)[0] == 0,
          "short observed dropout preserves selected identity")
    lock.update(np.empty(0, dtype=int), np.empty((0, 4)), 3.3)
    check(lock.update(np.array([1]), boxes[:1], 4)[0] is None and lock.blocked,
          "actual target loss still requires reselection")
    check(crop_bounds(boxes[0], (480, 640)) == (0, 0, 140, 280), "padded crop clipped")
    check(match_crop_pose(boxes, boxes[0]) == 0, "crop matches target")
    check(match_crop_pose(np.array([boxes[0], boxes[0]]), boxes[0]) is None,
          "ambiguous crop abstains")
    print(f"PASS: {count} deterministic checks (no camera/model benchmark).")
