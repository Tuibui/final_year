"""Kinematic reach sequence and optical intersections for the rack USD (metres)."""
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runtime/simulation"
SCENE = ROOT / "simulation/rack.usdc"
FPS = 30
PER_REACH = 2 * FPS
# Approximate centres of physical openings, independent of ROS cell edges.
ROWS = (1.199, .989, .770, .551, .341)
COLS = (-.420, -.216, -.006, .203, .414)
TARGETS = [(row, col) for row in range(1, 6) for col in range(1, 5)] + [(row, 5) for row in range(1, 6)]
# Centre relative to palm, then principal radii. All parts are axis-aligned.
PARTS = {
    "Sleeve": ((0, -.217, .002), (.044, .172, .037)),
    "Wrist": ((0, -.066, 0), (.032, .049, .021)),
    "Palm": ((0, 0, 0), (.044, .057, .023)),
    "Thumb": ((-.041, .012, -.007), (.016, .044, .015)),
    "Index": ((-.029, .066, 0), (.011, .046, .011)),
    "Middle": ((-.009, .073, 0), (.011, .049, .012)),
    "Ring": ((.011, .070, 0), (.011, .046, .011)),
    "Little": ((.030, .056, 0), (.010, .040, .010)),
}


def pose(frame):
    """Reach, hold, withdraw, then move to the next bay outside the beam plane."""
    i, step = divmod(frame, PER_REACH)
    row, col = TARGETS[i]
    next_row, next_col = TARGETS[(i + 1) % len(TARGETS)]

    def smooth(t):
        t = min(max(t, 0), 1)
        return t * t * (3 - 2 * t)

    reach = smooth(min(step, 45 - step) / 16)
    move = smooth((step - 45) / 15)
    x, z = COLS[col - 1], ROWS[row - 1]
    return (x + move * (COLS[next_col - 1] - x), -.230 + .292 * reach,
            z + move * (ROWS[next_row - 1] - z))


def sample_stage(stage):
    """Read the exported beam segments and moving probe back from USD."""
    hand = stage.GetPrimAtPath("/World/Hand")
    origin = hand.GetAttribute("xformOp:translate")
    offsets = np.array([p.GetAttribute("xformOp:translate").Get() for p in hand.GetChildren()])
    radii = np.array([p.GetAttribute("xformOp:scale").Get() for p in hand.GetChildren()])
    beams = []
    for name, count in (("GLR", 52), ("GLV", 40)):
        curves = stage.GetPrimAtPath("/World/Beams/" + name)
        beams.append(np.asarray(curves.GetAttribute("points").Get()).reshape(count, 2, 3))
    starts, ends = np.concatenate(beams).astype(float).transpose(1, 0, 2)
    # Scale each ellipsoid to a unit sphere. Clamp the closest point to the finite segment.
    direction = (ends - starts)[:, None, :] / radii
    length2 = (direction**2).sum(axis=2)
    for frame in range(PER_REACH * len(TARGETS)):
        palm = np.array(origin.Get(frame))
        delta = (starts[:, None, :] - (palm + offsets)) / radii
        t = np.clip(-(delta * direction).sum(axis=2) / length2, 0, 1)
        nearest = delta + t[:, :, None] * direction
        blocked = ((nearest**2).sum(axis=2) <= 1).any(axis=1)
        yield frame, palm, blocked[:52].tolist(), blocked[52:].tolist()
