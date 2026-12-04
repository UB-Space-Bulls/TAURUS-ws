"""Track a single operator and classify their pose in color-image coordinates."""
from dataclasses import dataclass

import numpy as np

from .gestures import (COMMANDS, L_HIP, R_HIP, REQUIRED, GeometryConfig, GestureDebouncer,
                       TargetLock, classify, crop_bounds, match_crop_pose, pose_arrays,
                       pose_quality)


@dataclass
class Observation:
    result: object
    ids: list
    index: int | None
    keypoints: object
    confidence: object
    target_status: str
    raw: str
    detail: dict
    confirmed: str
    progress: float
    fired: bool


class Detector:
    def __init__(self, model_path, device, long_range, max_gap_sec, manual_target,
                 require_hips=False, shoulder_frame=False):
        from ultralytics import YOLO

        self.model = YOLO(model_path, task="pose")
        self.crop_model = YOLO(model_path, task="pose") if long_range else None
        self.size = 960 if long_range else 640
        self.options = dict(device=device, conf=0.3, classes=[0], verbose=False)
        self.geometry = GeometryConfig(require_hips=require_hips, camera_upright=not shoulder_frame)
        self.required = REQUIRED + [L_HIP, R_HIP] if require_hips else REQUIRED
        self.lock = TargetLock(auto=not manual_target)
        self.holds = GestureDebouncer(max_gap_sec=max_gap_sec)

    def select(self, target_id):
        self.lock.select(target_id)
        self.holds.reset()

    def reset_stream(self):
        # A restarted camera or looping bag begins a new track-ID and clock epoch.
        for tracker in getattr(self.model.predictor, "trackers", ()):
            tracker.reset()
        self.select(None)
        self.holds.last_fire = -float("inf")

    def _pose(self, result, frame, idx, box):
        points, conf = pose_arrays(result)
        kp, cf = (points[idx], conf[idx]) if points is not None else (None, None)
        if self.crop_model is None:
            return kp, cf
        x1, y1, x2, y2 = crop_bounds(box, frame.shape)
        if x2 <= x1 or y2 <= y1:
            return kp, cf
        crop = self.crop_model.predict(frame[y1:y2, x1:x2], imgsz=640, **self.options)[0]
        points, conf = pose_arrays(crop)
        if points is not None:
            match = match_crop_pose(crop.boxes.xyxy.cpu().numpy() + [x1, y1, x1, y1], box)
            if match is not None:
                candidate = points[match] + [x1, y1]
                if kp is None or pose_quality(candidate, conf[match], self.required) > pose_quality(kp, cf, self.required):
                    return candidate, conf[match]
        return kp, cf

    def observe(self, frame, timestamp):
        result = self.model.track(frame, persist=True, tracker="botsort.yaml",
                                  imgsz=self.size, **self.options)[0]
        boxes = result.boxes.xyxy.cpu().numpy() if result.boxes is not None else np.empty((0, 4))
        ids = (result.boxes.id.cpu().numpy().astype(int)
               if result.boxes is not None and result.boxes.id is not None else np.empty(0, int))
        old_id = self.lock.target_id
        idx, status = self.lock.update(ids, boxes, timestamp)
        if self.lock.target_id != old_id or self.lock.blocked:
            self.holds.reset()
        raw, detail = "UNKNOWN", {"reason": status}
        kp, cf = None, None
        if idx is not None:
            kp, cf = self._pose(result, frame, idx, boxes[idx])
            if kp is None:
                detail = {"reason": "missing pose or confidence"}
            else:
                raw, detail = classify(kp, cf, self.geometry)
                if raw == "NONE" and self.holds.candidate in COMMANDS:
                    relaxed, diagnostics = classify(kp, cf, self.geometry, relaxed=True)
                    if relaxed == self.holds.candidate:
                        raw, detail = relaxed, diagnostics
                height, width = frame.shape[:2]
                joints = kp[self.required]
                if raw != "UNKNOWN" and (np.any(joints <= 2) or np.any(joints >= [width-2, height-2])):
                    raw, detail = "UNKNOWN", {"reason": "required joints at image edge"}
        confirmed, progress, fired = self.holds.update(raw, timestamp)
        return Observation(result, ids.tolist(), idx, kp, cf, status, raw, detail,
                           confirmed, progress, fired)
