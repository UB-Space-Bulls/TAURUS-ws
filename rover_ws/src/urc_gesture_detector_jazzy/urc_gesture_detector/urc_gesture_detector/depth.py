"""Measure optical-axis depth at the selected person's upper chest."""
import numpy as np

from .gestures import L_SH, R_SH


def torso_depth(depth, encoding, keypoints, confidence, threshold):
    """Return metres or None. Input must already be registered to the color image."""
    scale = {"16UC1": 0.001, "32FC1": 1.0}.get(encoding)
    if scale is None or depth.ndim != 2 or keypoints is None:
        return None
    shoulders = keypoints[[L_SH, R_SH]]
    scores = confidence[[L_SH, R_SH]]
    if (not np.isfinite(shoulders).all() or not np.isfinite(scores).all()
            or np.any(scores < threshold) or np.any(np.all(shoulders == 0, axis=1))):
        return None
    span = float(np.linalg.norm(shoulders[0] - shoulders[1]))
    if span < 6:
        return None
    # A small patch below the shoulders usually falls on clothing, away from the silhouette.
    across = (shoulders[1] - shoulders[0]) / span
    if across[0] < 0:
        across = -across
    down = np.array([-across[1], across[0]])
    x, y = np.rint(shoulders.mean(axis=0) + 0.35 * span * down).astype(int)
    radius = int(np.clip(round(0.08 * span), 2, 14))
    h, w = depth.shape
    if not (radius <= x < w - radius and radius <= y < h - radius):
        return None
    patch = depth[y-radius:y+radius+1, x-radius:x+radius+1]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if valid.size * 2 < patch.size:
        return None
    return round(float(np.median(valid)) * scale, 3)
