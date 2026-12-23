"""Kinematic operator for the measured rack. Distances in metres, Z up, +Y forward."""

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
from rack import COLS, FPS, ROWS, SCENE

HUMAN = SCENE.with_name("human.usdc")
SIDES = ("Left", "Right")
UPPER, LOWER = 0.318, 0.270
CYCLE = FPS * 3
# Each trial starts and ends outside the curtains. The two digits are row and column.
TRIALS = (
    ("left_only", "12", None),
    ("right_only", None, "23"),
    ("simultaneous", "12", "23"),
    ("crossed", "13", "22"),
    ("same_row", "22", "23"),
    ("occlusion", "13", "23"),
    ("staggered", "12", "23"),
)
FRAMES = CYCLE * len(TRIALS)
CENTRE = -0.111
NAVY, SKY, TRIM = "214875", "73baf0", "d6ecff"
BOOT, DARK, SKIN = "202938", "102030", "b47858"
GLOVES = ("f5f6f8", "191c21")


def smooth(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3 - 2 * t)


def joints(frame, side):
    """Solve the two-link elbow circle using an outward, downward bend preference."""
    trial, t = divmod(frame % FRAMES, CYCLE)
    name, *targets = TRIALS[trial]
    sign = side * 2 - 1
    shoulder = np.array([CENTRE + sign * 0.184, -0.394, 1.307])
    palm = np.array([CENTRE + sign * 0.194, -0.165, 1.015])
    target = targets[side]
    if target:
        if name == "staggered" and side:
            t -= 9
        row, col = map(int, target)
        x, z = COLS[col - 1], ROWS[row - 1]
        depth = -0.021 if name == "occlusion" and not side else 0.062
        # Move sideways while clear. Cross the beam plane only after alignment.
        align = smooth(min(t, 81 - t) / 20)
        insert = smooth(min(t - 20, 61 - t) / 14)
        palm += (np.array([x, -0.114, z]) - palm) * align
        palm[1] += (depth + 0.114) * insert
    wrist = palm - [0, 0.074, 0]
    axis = wrist - shoulder
    d = np.linalg.norm(axis)
    if not abs(UPPER - LOWER) < d < UPPER + LOWER:
        raise ValueError(f"Unreachable wrist at {frame} for {SIDES[side]}")
    axis /= d
    along = (d * d + UPPER**2 - LOWER**2) / (2 * d)
    pole = np.array([sign * 0.71, -0.55, -1.0])
    # Lift the higher arm and open the elbows as a wrist crosses the body.
    inward = (shoulder[0] - wrist[0]) * sign
    cross = np.clip((inward - 0.03) / 0.24, 0.0, 1.0)
    pole += cross * np.array([sign * 1.6, 0.5 + 3.5 * max(0.0, palm[2] - 1.0), 0.0])
    bend = pole - pole.dot(axis) * axis
    elbow = shoulder + along * axis + np.sqrt(UPPER**2 - along**2) * bend / np.linalg.norm(bend)
    return shoulder, elbow, wrist, palm


class Operator:
    def __init__(self, stage):
        self.stage = stage
        self.root = "/World/Operator"
        UsdGeom.Xform.Define(stage, self.root)
        self.materials = {}

    def paint(self, shape, hexcode):
        color = Gf.Vec3f(*[(v / 255) ** 2.2 for v in bytes.fromhex(hexcode)])
        if hexcode not in self.materials:
            path = self.root + "/Fabric/C" + hexcode
            mat = UsdShade.Material.Define(self.stage, path)
            shader = UsdShade.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.72)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            self.materials[hexcode] = mat
        shape.CreateDisplayColorAttr([color])
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(self.materials[hexcode])

    def ball(self, name, centre, radii, color, angles=None):
        obj = UsdGeom.Sphere.Define(self.stage, self.root + "/" + name)
        obj.CreateRadiusAttr(1)
        obj.AddTranslateOp().Set(Gf.Vec3d(*centre))
        if angles:
            obj.AddRotateXYZOp().Set(angles)
        obj.AddScaleOp().Set(radii)
        self.paint(obj, color)

    def profile(self, name, centre, rings, color):
        """Surface of elliptical rings in local Z, capped and smoothly subdivided."""
        count = 24
        points = [
            (rx * np.cos(t), ry * np.sin(t), z)
            for z, rx, ry in rings
            for t in np.arange(count) * (2 * np.pi / count)
        ]
        faces = [list(reversed(range(count)))]
        for k in range(len(rings) - 1):
            for j in range(count):
                a, b = k * count + j, k * count + (j + 1) % count
                faces.append([a, b, b + count, a + count])
        faces.append(list(range(len(points) - count, len(points))))
        mesh = UsdGeom.Mesh.Define(self.stage, self.root + "/" + name)
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
        mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
        mesh.AddTranslateOp().Set(centre)
        self.paint(mesh, color)

    def body(self):
        x, y = CENTRE, -0.448
        for side, label in enumerate(SIDES):
            sign = 2 * side - 1
            leg = x + sign * 0.111
            foot = y - sign * 0.014
            self.profile(
                label + "Trouser",
                (leg, foot, 0),
                [
                    (0.067, 0.067, 0.067),
                    (0.10, 0.071, 0.076),
                    (0.20, 0.066, 0.072),
                    (0.41, 0.068, 0.074),
                    (0.46, 0.079, 0.087),
                    (0.51, 0.073, 0.078),
                    (0.76, 0.098, 0.104),
                    (0.88, 0.09, 0.101),
                    (0.914, 0.073, 0.079),
                ],
                NAVY,
            )
            self.ball(label + "Boot", (leg, foot + 0.048, 0.066), (0.083, 0.149, 0.064), BOOT)
            self.profile(
                label + "Sole",
                (leg, foot + 0.048, 0),
                [(0, 0.085, 0.151), (0.012, 0.086, 0.152), (0.04, 0.085, 0.15)],
                DARK,
            )
        self.profile(
            "Waist", (x, y, 0), [(0.78, 0.154, 0.083), (0.855, 0.207, 0.119), (0.98, 0.18, 0.105)], NAVY
        )
        self.profile(
            "Jacket",
            (x, y, 0),
            [
                (0.884, 0.214, 0.13),
                (0.909, 0.22, 0.133),
                (0.96, 0.17, 0.109),
                (1.08, 0.157, 0.113),
                (1.23, 0.206, 0.135),
                (1.32, 0.212, 0.124),
                (1.365, 0.164, 0.102),
                (1.386, 0.072, 0.068),
            ],
            SKY,
        )
        for j, (z, rx, ry) in enumerate([(1.215, 0.204, 0.135), (1.245, 0.208, 0.135)]):
            self.profile(
                f"BackStripe{j}", (x, y, z), [(0, rx, ry), (0.006, rx, ry), (0.013, rx, ry)], TRIM
            )
        self.profile(
            "Collar",
            (x, y, 1.345),
            [(0, 0.107, 0.092), (0.046, 0.091, 0.08), (0.06, 0.085, 0.078)],
            NAVY,
        )
        self.profile(
            "Hem", (x, y, 0.882), [(0, 0.21, 0.126), (0.01, 0.222, 0.133), (0.035, 0.214, 0.132)], NAVY
        )
        self.ball("Neck", (x, y, 1.408), (0.067, 0.067, 0.105), SKIN)
        self.ball("Head", (x, y + 0.022, 1.509), (0.088, 0.102, 0.121), SKIN, (-12, 0, 0))
        self.ball("Hair", (x, y - 0.006, 1.546), (0.093, 0.097, 0.106), DARK)
        self.ball("Cap", (x, y + 0.018, 1.583), (0.104, 0.119, 0.086), SKY, (-12, 0, 0))
        self.ball("Visor", (x, y + 0.125, 1.548), (0.095, 0.081, 0.009), NAVY, (-12, 0, 0))
        self.ball("CapButton", (x, y + 0.03, 1.666), (0.012, 0.012, 0.006), NAVY)
        self.ball("Nose", (x, y + 0.117, 1.485), (0.016, 0.022, 0.019), SKIN)
        for sign, label in [(-1, "Left"), (1, "Right")]:
            self.ball(label + "Ear", (x + sign * 0.088, y + 0.012, 1.49), (0.015, 0.02, 0.029), SKIN)
            self.ball(label + "Lens", (x + sign * 0.037, y + 0.112, 1.515), (0.043, 0.012, 0.024), DARK)
        self.ball("Bridge", (x, y + 0.114, 1.515), (0.02, 0.01, 0.006), DARK)

    def arm(self, side):
        label, color = SIDES[side], GLOVES[side]
        base = label + "/"
        UsdGeom.Xform.Define(self.stage, self.root + "/" + label)

        def joint(path):
            obj = UsdGeom.Xform.Define(self.stage, self.root + "/" + base + path)
            return obj.AddTranslateOp(), obj.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)

        upper, lower = joint("Upper"), joint("Lower")
        hand = UsdGeom.Xform.Define(self.stage, self.root + "/" + base + "Glove")
        shift = hand.AddTranslateOp()
        self.ball(base + "Upper/Shoulder", (0, 0, 0), (0.075, 0.075, 0.077), SKY)
        self.profile(
            base + "Upper/Sleeve",
            (0, 0, 0),
            [
                (-0.044, 0.059, 0.059),
                (0.015, 0.078, 0.078),
                (0.145, 0.063, 0.063),
                (0.26, 0.052, 0.052),
                (0.325, 0.049, 0.049),
            ],
            SKY,
        )
        self.profile(
            base + "Upper/Stripe",
            (0, 0, 0.18),
            [(0, 0.063, 0.063), (0.008, 0.063, 0.063), (0.023, 0.061, 0.061)],
            TRIM,
        )
        self.ball(base + "Lower/Elbow", (0, 0, 0), (0.05, 0.05, 0.052), SKY)
        self.profile(
            base + "Lower/Sleeve",
            (0, 0, 0),
            [
                (-0.012, 0.045, 0.045),
                (0.065, 0.054, 0.054),
                (0.12, 0.049, 0.049),
                (0.219, 0.037, 0.037),
                (0.259, 0.031, 0.031),
            ],
            SKY,
        )
        self.profile(
            base + "Lower/Cuff",
            (0, 0, 0.218),
            [(0, 0.039, 0.039), (0.01, 0.04, 0.04), (0.047, 0.034, 0.034)],
            color,
        )
        # Each glove is a rigid, open pose. Local +Y points into the bay.
        glove = base + "Glove/"
        thumb = 1 - 2 * side
        self.ball(glove + "Wrist", (0, -0.065, 0), (0.032, 0.035, 0.023), color)
        self.ball(glove + "Palm", (0, 0, 0), (0.045, 0.063, 0.024), color)
        self.ball(
            glove + "Thumb",
            (thumb * 0.041, 0.009, -0.007),
            (0.017, 0.043, 0.015),
            color,
            (0, 0, -thumb * 15),
        )
        for name, dx, length in [
            ("Index", 0.029, 0.071),
            ("Middle", 0.009, 0.082),
            ("Ring", -0.011, 0.076),
            ("Little", -0.031, 0.057),
        ]:
            self.ball(
                glove + name,
                (thumb * dx, 0.036 + length / 2, -0.002),
                (0.0105, length / 2 + 0.012, 0.011),
                color,
                (-6, 0, 0),
            )
        for frame in range(FRAMES + 1):
            shoulder, elbow, wrist, palm = joints(frame, side)
            shift.Set(Gf.Vec3d(*palm), frame)
            for (move, rotate), a, b in [(upper, shoulder, elbow), (lower, elbow, wrist)]:
                move.Set(Gf.Vec3d(*a), frame)
                q = Gf.Rotation(Gf.Vec3d.ZAxis(), Gf.Vec3d(*(b - a))).GetQuat()
                rotate.Set(q, frame)


def build():
    if not SCENE.exists():
        raise FileNotFoundError("Build rack.usdc first")
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths = [str(SCENE)]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(FRAMES)
    stage.GetPrimAtPath("/World/Hand").SetActive(False)
    actor = Operator(stage)
    actor.body()
    for side in range(2):
        actor.arm(side)
    cam = UsdGeom.Camera.Define(stage, "/World/OperatorView")
    cam.CreateFocalLengthAttr(17)
    cam.AddTransformOp().Set(
        Gf.Matrix4d().SetLookAt((1.32, -1.53, 1.86), (-0.08, -0.12, 1.072), (0, 0, 1)).GetInverse()
    )
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/OperatorView"}}
    # Keep the shared rack portable, with only motion and the operator in this layer.
    layer = Sdf.Layer.CreateAnonymous()
    layer.TransferContent(stage.GetRootLayer())
    layer.subLayerPaths = [SCENE.name]
    layer.Export(str(HUMAN))
    print(f"Exported {HUMAN}, {FRAMES} frames")


if __name__ == "__main__":
    build()
