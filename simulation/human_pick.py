"""Full-body operator picking from all 25 openings, one hand and one opening at a time.

Every take is drawn from a seed: order, hand, standing spot, stoop or squat, tempo, approach
path, wrist roll, grasp and hesitation. Gaze leads, the feet step, the trunk follows, then
the hand arrives. The motion is procedural, not motion capture. Writes human_pick.usdc over
the unchanged rack and the measured beams. Run pick_labels.py next for the visible gloves.
"""

import argparse

import human
import numpy as np
from human import CENTRE, LOWER, NAVY, SIDES, UPPER, Operator
from pxr import Gf, Sdf, Usd, UsdGeom
from rack import COLS, FPS, OUT, ROWS, SCENE, TARGETS
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

PICK = SCENE.with_name("human_pick.usdc")
TRUTH = OUT / "human" / "pick_truth.npz"
LONGEST = 106  # frames per reach. The decision window is 4 s
HIP = np.array([CENTRE, -0.448, 0.86])  # torso pivot in the model
FEET = np.array([[CENTRE - 0.111, -0.434, 0], [CENTRE + 0.111, -0.462, 0]])
SHOULDER = np.array([0.184, 0.054, 0.447])  # from the pivot, mirrored for the left
NECK = np.array([0, 0.0, 0.53])
THIGH, SHIN, ANKLE = 0.41, 0.40, 0.09
WRIST = 0.074  # behind the palm along the glove
# Lean in degrees and squat in metres, per row. Overlapping ranges allow stooping or squatting.
POSTURE = (((-2, 6), (0, 0.02)), ((0, 14), (0, 0.07)), ((6, 30), (0, 0.24)),
           ((14, 44), (0.08, 0.42)), ((20, 50), (0.2, 0.47)))


def ease(t):
    """Minimum-jerk profile, as in unhurried human reaching."""
    t = np.clip(t, 0.0, 1.0)
    return t**3 * (10 - 15 * t + 6 * t * t)


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def turn_of(yaw, lean, side=0.0):
    """Trunk rotation: lean forward, tip sideways, then turn. Radians."""
    return Rotation.from_euler("xyz", [-lean, side, yaw]).as_matrix()


def bend(start, end, first, second, pole):
    """Middle joint of a two-link chain, bent toward the pole direction."""
    axis = end - start
    length = np.linalg.norm(axis)
    if not abs(first - second) < length < first + second:
        raise ValueError(f"Unreachable joint, distance {length:.3f}")
    axis = axis / length
    along = (length**2 + first**2 - second**2) / (2 * length)
    side = pole - pole @ axis * axis
    return start + along * axis + np.sqrt(first**2 - along**2) * side / np.linalg.norm(side)


class Track:
    """A value that eases between keys. Each key gives its start, end and new value."""

    def __init__(self, value):
        self.first, self.keys = np.asarray(value, float), []

    def to(self, start, end, value):
        self.keys.append((start, max(end, start + 1), np.asarray(value, float)))

    def sample(self, frames, sigma=0.0):
        t = np.arange(frames)
        result = np.broadcast_to(self.first, (frames, *self.first.shape)).copy()
        previous = self.first
        for start, end, value in self.keys:
            # Adding each change separately blends overlapping moves instead of jumping.
            result += ease((t - start) / (end - start)).reshape(-1, *[1] * self.first.ndim) * (value - previous)
            previous = value
        return gaussian_filter1d(result, sigma, axis=0, mode="nearest") if sigma else result


def stance(rng, row, col):
    """Draw a standing pose from which one arm reaches the opening comfortably."""
    goal = np.array([COLS[col - 1], 0.0, ROWS[row - 1]])
    leans, squats = POSTURE[row - 1]
    for _ in range(20000):
        side = int(rng.random() < 0.7)
        sign = 2 * side - 1
        lean, squat = np.deg2rad(rng.uniform(*leans)), rng.uniform(*squats)
        yaw = np.deg2rad(sign * rng.uniform(0, 22))
        tip = np.deg2rad(rng.normal(0, 2.5))
        hip = np.array([goal[0] - sign * rng.uniform(0.02, 0.32), rng.uniform(-0.85, -0.42), HIP[2] - squat])
        turn = turn_of(yaw, lean, tip)
        shoulder = hip + turn @ (SHOULDER * [sign, 1, 1])
        point = goal + [rng.uniform(-0.028, 0.028), rng.uniform(0.045, 0.068), rng.uniform(-0.018, 0.018)]
        distance = np.linalg.norm(point - [0, WRIST, 0] - shoulder)
        brow = (hip + turn @ [0, 0.23, 0.70])[1]
        feet = np.array([hip[0], hip[1] + 0.3 * np.sin(lean) + 0.35 * squat])
        width = 0.105 + rng.uniform(0, 0.03) + 0.1 * squat
        stagger, toe = rng.uniform(-0.05, 0.05), 0.5 * yaw + np.deg2rad(rng.normal(0, 4))
        turn2 = turn_of(toe, 0)[:2, :2]
        soles = np.array([feet + turn2 @ [s * width, s * stagger] for s in (-1, 1)])
        if 0.38 < distance < 0.55 and brow < -0.11 and soles[:, 1].max() < -0.33:
            return dict(side=side, lean=lean, squat=squat, yaw=yaw, tip=tip, hip=hip, point=point, feet=soles,
                        toes=toe + np.deg2rad([rng.uniform(3, 14), -rng.uniform(3, 14)]))
    raise RuntimeError(f"No comfortable stance for R{row}C{col}")


def follow(before, wanted, axis, gain=0.3):
    """Direction square to axis that turns toward wanted without flipping when they align."""
    wanted = wanted - wanted @ axis * axis
    if before is None:
        return unit(wanted)
    before = before - before @ axis * axis
    return unit(before + gain * wanted)


def choreograph(seed):
    """One take. Redraws the rare plan whose reach outlasts the decision window."""
    for attempt in range(100):
        take = perform(np.random.default_rng([seed, attempt]))
        if take:
            return take
    raise RuntimeError("No take fits the decision window")


def perform(rng):
    """Every joint of one take, as arrays over frames, or None if a reach takes too long."""
    order = rng.permutation(len(TARGETS))
    poses = [stance(rng, *TARGETS[i]) for i in order]
    start = poses[-1]
    stand = dict(hip=Track(start["hip"][:2] - start["feet"].mean(0)), squat=Track(0.0), lean=Track(0.05),
                 yaw=Track(0.0), tip=Track(0.0), gaze=Track([0.0, 0.1, 1.1]))
    soles = [Track(start["feet"][s]) for s in (0, 1)]
    toes = [Track(start["toes"][s]) for s in (0, 1)]
    hops = [[], []]
    hands = [{k: Track(v) for k, v in dict(near=0.0, inside=0.0, curl=0.25, roll=0.5, ready=0.2, arc=[0.0, 0, 0],
                                           pre=[0.0, 0, 0], point=[0.0, 0, 0], pole=[0.0, 0, 0]).items()}
             for _ in (0, 1)]
    now, starts, free = 0.0, [], [0.0, 0.0]
    before = dict(start, squat=0.0, lean=0.05)
    for pose in poses:
        starts.append(round(now))
        now = float(starts[-1])
        tempo, side = rng.uniform(0.85, 1.2), pose["side"]
        # Feet: alternate, starting with the one on the side of travel.
        travel = pose["feet"].mean(0) - before["feet"].mean(0)
        pairs = int(np.ceil(np.linalg.norm(travel) / 0.36)) if np.linalg.norm(travel) > 0.05 else 0
        beat, clock = rng.uniform(7.5, 9) / tempo, now + rng.uniform(1, 5)
        for k in range(1, pairs + 1):
            for foot in ((1, 0) if travel[0] > 0 else (0, 1)):
                place = before["feet"][foot] + (pose["feet"][foot] - before["feet"][foot]) * k / pairs
                soles[foot].to(clock, clock + beat, place)
                toes[foot].to(clock, clock + beat, before["toes"][foot]
                              + (pose["toes"][foot] - before["toes"][foot]) * k / pairs)
                hops[foot].append((clock, clock + beat, rng.uniform(0.03, 0.055)))
                clock += beat * 0.8
        if not pairs:  # keep the feet planted and only shift the weight
            pose["feet"], pose["toes"] = before["feet"], before["toes"]
        walk = clock - now
        # Gaze first, then trunk. Rise between two low picks if walking.
        stand["gaze"].to(now, now + 9 / tempo, pose["point"])
        depth, last_depth = (p["squat"] / 0.47 + p["lean"] / 0.87 for p in (pose, before))
        if pairs:
            # The further the walk, the more upright. Deep poses take longer to leave and enter.
            keep = 1 - 0.65 * min(1, np.linalg.norm(travel) / 0.6)
            middle = now + max(walk * 0.55, 8 + 9 * last_depth * (1 - keep) / 0.65)
            settle = max(now + walk + 4, middle + 10 + 6 * depth)
            stand["yaw"].to(now + 2, middle, 0.4 * before["yaw"] - np.sign(travel[0]) * min(0.38, 0.7 * abs(travel[0])))
            stand["squat"].to(now, middle, keep * min(before["squat"], pose["squat"]))
            stand["lean"].to(now, middle, 0.03 + keep * min(before["lean"], pose["lean"]))
        else:
            middle = now + 2
            settle = middle + 15 + 9 * abs(depth - last_depth)
        for key in ("yaw", "squat", "lean", "tip"):
            stand[key].to(middle, settle + rng.uniform(-2, 4), pose[key])
        stand["hip"].to(now + 1, settle, pose["hip"][:2] - pose["feet"].mean(0))
        # Hand: approach overlaps the last step. Insertion overlaps the end of the approach.
        hand = hands[side]
        approach, enter = rng.uniform(15, 21) / tempo, rng.uniform(9, 14) / tempo
        begin = max(settle - rng.uniform(9, 14), free[side], now + 6)
        pause = rng.uniform(5, 12) if rng.random() < 0.2 else -0.22 * approach
        insert = begin + approach + pause
        leave, home = rng.uniform(9, 14) / tempo, rng.uniform(15, 22) / tempo
        dwell = max(6, min(rng.uniform(9, 30), LONGEST - 8 - (insert + enter + leave - now)))
        inside, out = insert + enter, insert + enter + dwell
        if out + leave + 6 - now > LONGEST + 1:
            return None
        pre = pose["point"] * [1, 0, 1] + [rng.uniform(-0.02, 0.02), rng.uniform(-0.19, -0.14), rng.uniform(-0.01, 0.03)]
        for key, value in (("pre", pre), ("point", pose["point"]), ("arc", rng.normal(0, [0.03, 0.02, 0.05])),
                           ("roll", np.deg2rad(rng.uniform(-8, 48))), ("pole", rng.normal(0, 0.22, 3))):
            hand[key].to(begin - 1, begin, value)
        hand["near"].to(begin, begin + approach, 1.0)
        hand["inside"].to(insert, inside, 1.0)
        for _ in range(int(dwell > 16) + 1):  # feel for the part
            when = rng.uniform(inside - 2, out - 5)
            hand["point"].to(when, when + 6, pose["point"] + rng.uniform(-1, 1, 3) * [0.012, 0.008, 0.01])
        hand["curl"].to(begin, insert, rng.uniform(0.02, 0.15))
        hand["curl"].to(max(inside - 2, out - 9), out, rng.uniform(0.6, 0.95))
        hand["curl"].to(out + leave + 4, out + leave + home, rng.uniform(0.2, 0.5))
        hand["ready"].to(begin, inside, rng.uniform(0.1, 0.9))
        hand["inside"].to(out, out + leave, 0.0)
        hand["near"].to(out + 0.65 * leave, out + 0.65 * leave + home, 0.0)
        free[side] = out + 0.65 * leave + home + 1
        now = out + leave + rng.uniform(3, 7)
        before = pose
    frames = int(np.ceil(now)) + 4
    starts.append(frames)
    t = np.arange(frames) / FPS

    def sway(amount):
        """Slow aperiodic drift so nothing is ever perfectly still."""
        waves = [np.sin(2 * np.pi * (f * t + p)) for f, p in zip(rng.uniform(0.12, 0.75, 4), rng.random(4))]
        return amount * np.sum(waves, 0) / 2

    out = {"frames": frames, "starts": np.array(starts), "order": order, "sides": np.array([p["side"] for p in poses])}
    out["feet"] = np.stack([s.sample(frames, 0.8) for s in soles], 1)
    out["toes"] = np.stack([s.sample(frames, 1.0) for s in toes], 1)
    lift = np.zeros((frames, 2))
    for foot in (0, 1):
        for a, b, height in hops[foot]:
            lift[:, foot] = np.maximum(lift[:, foot], height * np.sin(np.pi * np.clip((np.arange(frames) - a) / (b - a), 0, 1)) ** 2)
    out["lift"] = lift
    # Weight sits between the feet and shifts off a lifted foot.
    weight = 1 - 0.35 * lift / 0.055
    centre = (out["feet"] * weight[..., None]).sum(1) / weight.sum(1, keepdims=True)
    hip = np.column_stack([gaussian_filter1d(centre, 3.5, axis=0, mode="nearest") + stand["hip"].sample(frames, 2), np.zeros(frames)])
    hip[:, 0] += sway(0.006)
    hip[:, 1] += sway(0.004)
    height = HIP[2] - stand["squat"].sample(frames, 2)
    for foot in (0, 1):  # a stretched leg lowers the pelvis
        flat = np.linalg.norm(out["feet"][:, foot] - hip[:, :2], axis=1)
        height = np.minimum(height, ANKLE + np.sqrt(0.795**2 - np.minimum(flat, 0.6) ** 2) - 0.02)
    hip[:, 2] = gaussian_filter1d(height, 2.5, mode="nearest") - 0.004
    lean = stand["lean"].sample(frames, 2) + sway(0.012) + 0.004 * np.sin(2 * np.pi * 0.27 * t)
    yaw = stand["yaw"].sample(frames, 2) + sway(0.02)
    tip = stand["tip"].sample(frames, 2) + sway(0.01) + 0.25 * gaussian_filter1d(lift[:, 1] - lift[:, 0], 3)
    out["hip"], out["yaw"] = hip, yaw
    out["turn"] = Rotation.from_euler("xyz", np.column_stack([-lean, tip, yaw])).as_matrix()
    # Head follows the gaze within a comfortable range.
    gaze = stand["gaze"].sample(frames, 1)
    eye = hip + np.einsum("tij,j->ti", out["turn"], NECK + [0, 0.1, 0.13])
    look = np.einsum("tji,tj->ti", out["turn"], gaze - eye)
    nod = np.clip(0.75 * np.arctan2(look[:, 2], np.hypot(look[:, 0], look[:, 1])), -0.6, 0.3) + sway(0.02)
    swing = np.clip(0.75 * np.arctan2(-look[:, 0], np.maximum(look[:, 1], 0.05)), -0.9, 0.9) + sway(0.03)
    head = gaussian_filter1d(np.column_stack([nod, 0 * nod, swing]), 1.5, axis=0, mode="nearest")
    out["head"] = Rotation.from_euler("xyz", head).as_matrix()

    out["legs"] = np.zeros((frames, 2, 3, 3))
    for f in range(frames):
        flat_turn = turn_of(0.6 * yaw[f], 0)
        for side in (0, 1):
            sign = 2 * side - 1
            top = hip[f] + flat_turn @ [sign * 0.09, 0, 0.02]
            ankle = np.array([*out["feet"][f, side], ANKLE + lift[f, side]])
            span = np.linalg.norm(ankle - top)
            if span > 0.805:
                top = ankle + (top - ankle) * 0.805 / span
            low = np.clip((HIP[2] - hip[f, 2]) / 0.45, 0, 1)
            pole = flat_turn @ [sign * (0.2 + 0.75 * low), 1 - 0.45 * low, 0]
            out["legs"][f, side] = top, bend(top, ankle, THIGH, SHIN, pole), ankle

    out["arms"], out["gloves"] = np.zeros((frames, 2, 4, 3)), np.zeros((frames, 2, 3, 3))
    out["curl"] = np.zeros((frames, 2))
    for side in (0, 1):
        sign = 2 * side - 1
        h = {k: v.sample(frames, 1.2 if k in ("near", "inside", "curl", "ready") else 0) for k, v in hands[side].items()}
        out["curl"][:, side] = h["curl"] + sway(0.03)
        drift = np.column_stack([sway(0.006), sway(0.008), sway(0.006)])
        out_ward = upward = None
        for f in range(frames):
            near, deep, flat_turn = h["near"][f], h["inside"][f], turn_of(yaw[f], 0)
            shoulder = hip[f] + out["turn"][f] @ (SHOULDER * [sign, 1, 1] + near * np.array([0, 0.025, 0.012]))
            rest = shoulder + flat_turn @ ((1 - h["ready"][f]) * np.array([sign * 0.06, 0.05, -0.55])
                                           + h["ready"][f] * np.array([-sign * 0.03, 0.27, -0.33]))
            # Low down, the free hand rests on the knee.
            low = ease((HIP[2] - hip[f, 2] - 0.16) / 0.16)
            rest = rest + low * (out["legs"][f, side, 1] + [0, -0.03, 0.085] - rest) + drift[f]
            rest[1] = min(rest[1], -0.17)
            palm = rest + near * (h["pre"][f] - rest) + deep * (h["point"][f] - h["pre"][f])
            palm = palm + 4 * near * (1 - near) * h["arc"][f] + (1 - deep) * near * drift[f]
            pole = flat_turn @ np.array([sign * 0.62, -0.55, -0.85]) + h["pole"][f] * near
            forward, last = unit(palm - shoulder), out_ward
            for _ in range(3):  # the glove follows the forearm, and straightens to enter the bay
                aim = unit(forward * [0.45, 0, 0.45] + [0, 1, 0])
                bay = near * (0.35 + 0.65 * deep)
                direction = unit((1 - bay) * forward + bay * aim)
                wrist = palm - WRIST * direction
                gap = wrist - shoulder
                reach = np.linalg.norm(gap)
                limited = np.clip(reach, 0.16, 0.578)
                wrist = shoulder + gap * limited / reach
                palm = wrist + WRIST * direction
                out_ward = follow(last, pole, unit(wrist - shoulder))
                elbow = bend(shoulder, wrist, UPPER, LOWER, out_ward)
                forward = unit(wrist - elbow)
            hang = flat_turn @ np.array([sign, 0, 0.15])
            roll = h["roll"][f]
            level = np.array([sign * np.sin(roll), 0, np.cos(roll)])
            up = (1 - near) * (1 - 0.8 * low) * hang + (near + 0.8 * low * (1 - near)) * level
            up = upward = follow(upward, up, direction)
            out["arms"][f, side] = shoulder, elbow, wrist, palm
            out["gloves"][f, side] = np.column_stack([np.cross(direction, up), direction, up])
    return out


class Picker(Operator):
    """The same operator parts, regrouped so trunk, head, feet and fingers can move."""

    HEAD = ("Head", "Hair", "Cap", "Visor", "Nose", "Ear", "Lens", "Bridge")

    def group(self, name):
        if "/" in name:
            return name
        if "Boot" in name or "Sole" in name:
            return ("LeftFoot/" if name.startswith("Left") else "RightFoot/") + name
        return ("Torso/Skull/" if any(k in name for k in self.HEAD) else "Torso/") + name

    def ball(self, name, *args, **kwargs):
        super().ball(self.group(name), *args, **kwargs)

    def profile(self, name, *args, **kwargs):
        if "Trouser" not in name:  # replaced by jointed legs
            super().profile(self.group(name), *args, **kwargs)

    def rig(self, take):
        def xform(path):
            return UsdGeom.Xform.Define(self.stage, f"{self.root}/{path}")

        def place(op, turn, move, frame):
            matrix = Gf.Matrix4d(1)
            matrix.SetRotateOnly(Gf.Matrix3d(*np.asarray(turn).T.ravel().tolist()))
            matrix.SetTranslateOnly(Gf.Vec3d(*move))
            op.Set(matrix, frame)

        def link(path):
            joint = xform(path)
            ops = joint.GetOrderedXformOps()
            return ops or [joint.AddTranslateOp(), joint.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)]

        def aim(ops, a, b, frame):
            ops[0].Set(Gf.Vec3d(*a), frame)
            ops[1].Set(Gf.Rotation(Gf.Vec3d.ZAxis(), Gf.Vec3d(*(b - a))).GetQuat(), frame)

        torso, skull = xform("Torso").AddTransformOp(), xform("Torso/Skull").AddTransformOp()
        feet = [xform(label + "Foot").AddTransformOp() for label in SIDES]
        legs, arms, gloves, fingers = [], [], [], []
        for side, label in enumerate(SIDES):
            legs.append([link(f"{label}Leg/{part}") for part in ("Thigh", "Shin")])
            for part, length, wide, narrow in (("Thigh", THIGH, 0.098, 0.07), ("Shin", SHIN, 0.07, 0.056)):
                self.profile(f"{label}Leg/{part}/Cloth", (0, 0, 0),
                             [(-0.05, wide * 0.6, wide * 0.6), (0, wide, wide), (length, narrow, narrow),
                              (length + 0.04, narrow * 0.6, narrow * 0.6)], NAVY)
            self.arm(side)  # geometry only, human.FRAMES is negative
            arms.append([link(f"{label}/{part}") for part in ("Upper", "Lower")])
            gloves.append(xform(label + "/Glove"))
            gloves[-1].ClearXformOpOrder()
            gloves[-1] = gloves[-1].AddTransformOp()
            for name, dx, length in (("Index", 0.029, 0.071), ("Middle", 0.009, 0.082),
                                     ("Ring", -0.011, 0.076), ("Little", -0.031, 0.057)):
                prim = UsdGeom.Sphere.Get(self.stage, f"{self.root}/{label}/Glove/{name}")
                fingers.append((side, (1 - 2 * side) * dx, length / 2, prim.GetOrderedXformOps()))
        pivot, neck = HIP, HIP + NECK
        for f in range(take["frames"]):
            place(torso, take["turn"][f], take["hip"][f] - take["turn"][f] @ pivot, f)
            place(skull, take["head"][f], neck - take["head"][f] @ neck, f)
            for side in (0, 1):
                turn = turn_of(take["toes"][f, side], 0)
                place(feet[side], turn, [*take["feet"][f, side], take["lift"][f, side]] - turn @ FEET[side], f)
                hip, knee, ankle = take["legs"][f, side]
                aim(legs[side][0], hip, knee, f)
                aim(legs[side][1], knee, ankle, f)
                shoulder, elbow, wrist, palm = take["arms"][f, side]
                aim(arms[side][0], shoulder, elbow, f)
                aim(arms[side][1], elbow, wrist, f)
                place(gloves[side], take["gloves"][f, side], palm, f)
            for side, dx, half, ops in fingers:
                angle = take["curl"][f, side] * 1.15
                ops[0].Set(Gf.Vec3d(dx, 0.036 + half * np.cos(angle), -0.002 - half * np.sin(angle)), f)
                ops[1].Set(Gf.Vec3f(-np.degrees(angle), 0, 0), f)


def build(seed):
    take = choreograph(seed)
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths = [str(SCENE)]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(take["frames"] - 1)
    stage.GetPrimAtPath("/World/Hand").SetActive(False)
    human.FRAMES = -1  # Operator.arm then adds no motion of its own
    actor = Picker(stage)
    actor.body()
    actor.rig(take)
    camera = UsdGeom.Camera.Define(stage, "/World/OperatorView")
    camera.CreateFocalLengthAttr(17)
    camera.AddTransformOp().Set(
        Gf.Matrix4d().SetLookAt((1.75, -2.15, 1.75), (-0.05, -0.15, 0.82), (0, 0, 1)).GetInverse())
    layer = Sdf.Layer.CreateAnonymous()
    layer.TransferContent(stage.GetRootLayer())
    layer.subLayerPaths = [SCENE.name]
    layer.Export(str(PICK))
    print(f"Exported {PICK}, seed {seed}, {take['frames']} frames")
    return take


def measure(stage, take):
    """Beams and palms read back from the USD, checking that only the gloves reach the curtain."""
    from human_truth import hits

    beams = np.concatenate([
        np.asarray(stage.GetPrimAtPath("/World/Beams/" + name).GetAttribute("points").Get()).reshape(count, 2, 3)
        for name, count in (("GLR", 52), ("GLV", 40))]).astype(float)
    gloves = [stage.GetPrimAtPath(f"/World/Operator/{side}/Glove").GetChildren() for side in SIDES]
    body = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Operator")):
        if prim.IsA(UsdGeom.Gprim) and "/Glove/" not in str(prim.GetPath()):
            points = prim.GetAttribute("points").Get() if prim.IsA(UsdGeom.PointBased) else None
            body.append((prim, None if points is None else np.asarray(points, float)))
    blocked, front, worst = [], -np.inf, ""
    for frame in range(take["frames"]):
        cache = UsdGeom.XformCache(frame)
        parts = np.array([cache.GetLocalToWorldTransform(p) for p in [*gloves[0], *gloves[1]]])
        blocked.append(hits(beams, np.linalg.inv(parts)))
        if frame % 3:
            continue
        for prim, points in body:
            m = np.array(cache.GetLocalToWorldTransform(prim))
            if points is None:  # unit sphere
                y = m[3, 1] + np.linalg.norm(m[:3, 1])
            else:
                y = (points @ m[:3, 1]).max() + m[3, 1]
            if y > front:
                front, worst = y, f"{prim.GetPath()} at frame {frame}"
    plane = beams[:, :, 1].min()
    print(f"Closest body part to the curtain: {worst}, {1000 * (plane - front):.0f} mm in front")
    if front >= plane:
        raise ValueError("The body crosses the light curtain")
    blocked = np.array(blocked)
    truth = {"rows": blocked[:, :52], "cols": blocked[:, 52:]}
    np.savez_compressed(TRUTH, **truth, starts=take["starts"], order=take["order"])
    return truth


def check(take, truth):
    """Each reach must enter its own opening with one hand, without jumps."""
    rows, cols = truth["rows"][:, ::-1], truth["cols"]
    lengths = np.diff(take["starts"])
    for i, (a, b) in enumerate(zip(take["starts"], take["starts"][1:])):
        row, col = TARGETS[take["order"][i]]
        side = take["sides"][i]
        for hand in (0, 1):
            palm = take["arms"][a:b, hand, 3]
            deep = palm[palm[:, 1] > -0.09]
            if hand != side and len(deep):
                raise ValueError(f"Reach {i}: the free hand entered the rack")
            if hand == side and np.abs(deep[:, [0, 2]] - [COLS[col - 1], ROWS[row - 1]]).max() > 0.06:
                raise ValueError(f"Reach {i}: the palm would hit the frame of R{row}C{col}")
        for bits, cells, want in ((rows[a:b], 5, row), (cols[a:b], 4, col)):
            seen = {int((np.flatnonzero(x).mean() + 0.5) * cells / len(x)) + 1 for x in bits if x.any()}
            if seen != ({want} if want <= cells else set()):
                raise ValueError(f"Reach {i}: beams show {seen} for R{row}C{col}")
    speed = np.linalg.norm(np.diff(take["arms"], axis=0), axis=-1).max((0, 1)) * FPS
    print(f"Reach length {lengths.min()}-{lengths.max()} frames, {sum(take['sides'])} right and "
          f"{sum(take['sides'] == 0)} left. Peak speed m/s: shoulder {speed[0]:.1f}, elbow {speed[1]:.1f}, palm {speed[3]:.1f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0, help="A different take for every number")
    chosen = build(parser.parse_args().seed)
    check(chosen, measure(Usd.Stage.Open(str(PICK)), chosen))
