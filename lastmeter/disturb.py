"""Optional disturbances that make the simulation less ideal (all off by default).

  LM_MAP_ERR_CM    each wall (along its normal) and each fixture is misplaced in the robot's MAP by a uniform
                   random offset of up to this many cm; the simulated arena itself stays exact
  LM_LATENCY_MS    delay between a velocity command and the wheels
  LM_TRACK_SCALE   factor on the calibrated track width (a wrong slip calibration)
  LM_SLIP          each side's encoder over- or under-counts by a slowly changing factor of up to +-this (0.1 = 10 %)
  LM_LIDAR_DROP    share of LiDAR points lost at random; whole scans are lost with half that probability
  LM_LIGHT         JSON [gain, cast, noise]: brightness factor, colour cast (0.2 = channels +-20 %), pixel noise (sigma)
  LM_DISTURB_SEED  random seed of all of the above
"""
import json
import os
import random

import numpy as np

MAP_ERR = float(os.environ.get("LM_MAP_ERR_CM", 0)) / 100
LATENCY = float(os.environ.get("LM_LATENCY_MS", 0)) / 1000
TRACK_SCALE = float(os.environ.get("LM_TRACK_SCALE", 1))
SLIP = float(os.environ.get("LM_SLIP", 0))
LIDAR_DROP = float(os.environ.get("LM_LIDAR_DROP", 0))
LIGHT = json.loads(os.environ.get("LM_LIGHT", "null"))
_seed = int(os.environ.get("LM_DISTURB_SEED", 0))
_rng = random.Random(_seed)
_np = np.random.default_rng(_seed)


def offset() -> float:
    return _rng.uniform(-MAP_ERR, MAP_ERR) if MAP_ERR else 0.0


class SlipModel:
    """Encoder angles whose increments are scaled by a factor that drifts within +-SLIP (about 2 s time constant)."""

    def __init__(self):
        self.last = self.out = None
        self.e = _np.uniform(-SLIP, SLIP, 2)

    def __call__(self, angles, dt=0.016):
        a = np.array(angles)
        if self.last is None:
            self.last, self.out = a, a.copy()
        self.e = np.clip(self.e + _np.normal(0, SLIP * (dt / 2) ** 0.5, 2), -SLIP, SLIP)
        self.out = self.out + (a - self.last) * (1 + self.e)
        self.last = a
        return float(self.out[0]), float(self.out[1])


def lidar(ranges):
    if _np.random() < LIDAR_DROP / 2:
        return np.full_like(ranges, np.inf)
    ranges = ranges.copy()
    ranges[_np.random(ranges.size) < LIDAR_DROP] = np.inf
    return ranges


_cast = 1 + _np.uniform(-1, 1, 3) * (LIGHT[1] if LIGHT else 0)


def light(img):
    out = img.astype(np.float32) * LIGHT[0] * _cast + _np.normal(0, LIGHT[2], img.shape)
    return np.clip(out, 0, 255).astype(np.uint8)
