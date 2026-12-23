"""Estimate an effective camera orientation and radial mapping from one rack view."""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# Pixel samples on the bright near edges of the four shelf boards, top to bottom.
# Origin: top left of the 753 x 423 reference, no crop. No user image is stored.
EDGES = (
    [(119, 55), (152, 50), (190, 46), (234, 42), (288, 39), (340, 38), (396, 40), (450, 43), (494, 46), (514, 48)],
    [(152, 93), (190, 90), (234, 87), (288, 86), (340, 86), (396, 87), (450, 89), (494, 92), (514, 93), (548, 96), (578, 99)],
    [(190, 117), (234, 115), (288, 114), (340, 114), (396, 115), (450, 117), (494, 119), (514, 121), (548, 123)],
    [(234, 135), (288, 134), (340, 134), (396, 135), (450, 137), (494, 139), (514, 140)],
)
SIZE = np.array([753, 423])
HALF_FOV = np.deg2rad([103, 55]) / 2
LENS = np.array([0, -.210, 1.680])
# Front upper corners of the four 'NONE (88)' panels in the measured CAD.
HEIGHTS = [1.0933, .8743, .6553, .4362]
AXES = np.diag([1., -1., -1.])  # world relative to straight-down camera -> OpenCV
PROFILE = Path(__file__).with_name("hikvision.json")


def project(points, params):
    xyz = (points - LENS) @ AXES
    if params is None:
        return SIZE / 2 * (1 + xyz[:, :2] / xyz[:, 2:] / np.tan(HALF_FOV))
    rotation = Rotation.from_euler("xyz", params[:3], degrees=True)
    xyz = rotation.apply(xyz)
    uv = xyz[:, :2] / xyz[:, 2:]
    radius = np.linalg.norm(uv, axis=1)
    angle = np.arctan(radius)
    # OpenCV angular model with one free coefficient. Fix both edge rays
    # to the stated horizontal and vertical FOV and keep the principal point centred.

    def distort(t):
        return t * (1 + params[3] * t**2)

    scale = np.divide(distort(angle), radius, out=np.ones_like(radius), where=radius > 0)
    return SIZE / 2 * (1 + uv * scale[:, None] / distort(HALF_FOV))


def residuals(params, rows):
    errors = []
    for row in rows:
        x = np.linspace(-.54, .54, 201)
        line = np.column_stack([x, np.full_like(x, .0607), np.full_like(x, HEIGHTS[row])])
        u, v = project(line, params).T
        observed_x, observed_y = np.array(EDGES[row]).T
        errors.extend(np.interp(observed_x, u, v) - observed_y)
    return np.array(errors)


def fit(rows):
    limits = np.array([10., 10., 10., .12])
    solution = least_squares(residuals, np.zeros(4), args=(rows,), bounds=(-limits, limits))
    if not solution.success or solution.active_mask.any():
        raise RuntimeError(solution.message)
    return solution.x


def main():
    rows = set(range(len(EDGES)))
    params = fit(sorted(rows))
    held_out = np.concatenate([residuals(fit(sorted(rows - {i})), [i]) for i in sorted(rows)])
    for name, values in [("nominal", residuals(None, sorted(rows))),
                         ("fit", residuals(params, sorted(rows))), ("held-out boards", held_out)]:
        print(f"{name}: mean |vertical error| {np.abs(values).mean():.2f} px, "
              f"max {np.abs(values).max():.2f} px")
    print("OpenCV xyz rotation (deg), k1:", params)
    print("Top-row beam centre (px):", project(np.array([[0., .038, 1.199]]), params)[0])
    profile = dict(reference_size=SIZE.tolist(), lens_m=LENS.tolist(),
                   fov_deg=[103, 55], rotation_xyz_deg=params[:3].round(6).tolist(),
                   k1=round(float(params[3]), 8))
    PROFILE.write_text(json.dumps(profile, indent=2) + "\n")


if __name__ == "__main__":
    main()
