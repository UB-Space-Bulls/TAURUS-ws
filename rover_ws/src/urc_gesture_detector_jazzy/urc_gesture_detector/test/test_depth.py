import numpy as np
import pytest

from urc_gesture_detector.depth import torso_depth
from urc_gesture_detector.gestures import L_SH, R_SH


@pytest.fixture
def shoulders():
    kp = np.zeros((17, 2))
    kp[[L_SH, R_SH]] = [[60, 60], [100, 60]]
    return kp, np.ones(17)


@pytest.mark.parametrize("encoding,dtype,value", [
    ("16UC1", np.uint16, 2250), ("32FC1", np.float32, 2.25)])
def test_color_aligned_patch(shoulders, encoding, dtype, value):
    depth = np.full((160, 160), 8 * value, dtype=dtype)
    depth[70:80, 75:85] = value
    depth[74, 80] = 0
    assert torso_depth(depth, encoding, *shoulders, 0.5) == 2.25


@pytest.mark.parametrize("bad", [0, -1.0, np.inf, np.nan])
def test_depth_holes(shoulders, bad):
    depth = np.full((160, 160), bad, dtype=np.float32)
    depth[74, 80] = 2.25
    assert torso_depth(depth, "32FC1", *shoulders, 0.5) is None


def test_untrusted_or_out_of_bounds_shoulders(shoulders):
    kp, cf = shoulders
    depth = np.ones((160, 160), dtype=np.float32)
    cf[L_SH] = 0.1
    assert torso_depth(depth, "32FC1", kp, cf, 0.5) is None
    cf[L_SH] = 1
    assert torso_depth(depth, "32FC1", kp + 200, cf, 0.5) is None
    assert torso_depth(depth, "32FC1", None, None, 0.5) is None
