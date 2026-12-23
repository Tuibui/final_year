"""Measure the animated USD independently of the ROS mapper and the pick plan."""

import csv

import numpy as np
from human import CYCLE, FRAMES, HUMAN, LOWER, SIDES, TRIALS, UPPER
from pxr import Usd, UsdGeom
from rack import FPS, OUT

OUTPUT = OUT / "human" / "ground_truth.csv"


def hits(segments, inverse):
    """Finite segments against unit spheres in their individual local frames."""
    local = np.einsum("bpi,sij->bspj", np.asarray(segments), inverse[:, :3, :3])
    local += inverse[None, :, None, 3, :3]
    start = local[:, :, 0]
    direction = local[:, :, 1] - start
    t = -(start * direction).sum(axis=2) / (direction**2).sum(axis=2)
    nearest = start + np.clip(t, 0, 1)[:, :, None] * direction
    return ((nearest**2).sum(axis=2) <= 1).any(axis=1)


def bits(mask):
    return "".join("1" if value else "0" for value in mask)


def samples(stage):
    beams = np.concatenate(
        [
            np.asarray(stage.GetPrimAtPath("/World/Beams/" + name).GetAttribute("points").Get()).reshape(
                count, 2, 3
            )
            for name, count in (("GLR", 52), ("GLV", 40))
        ]
    )
    camera = UsdGeom.Camera.Get(stage, "/World/Hikvision")
    eye = np.array(camera.ComputeLocalToWorldTransform(0).ExtractTranslation())
    if stage.GetTimeCodesPerSecond() != FPS or stage.GetEndTimeCode() != FRAMES:
        raise ValueError("Rebuild human.usdc before extracting ground truth")
    for frame in range(FRAMES):
        trial, step = divmod(frame, CYCLE)
        name, *targets = TRIALS[trial]
        cache = UsdGeom.XformCache(frame)
        sample = {"frame": frame, "seconds": round(frame / FPS, 6), "trial": name, "step": step}
        palms, masks, transforms, arms = [], [], [], []
        for i, side in enumerate(SIDES):
            root = stage.GetPrimAtPath("/World/Operator/" + side)
            glove = root.GetChild("Glove")
            parts = np.array([cache.GetLocalToWorldTransform(p) for p in glove.GetChildren()])
            inverse = np.linalg.inv(parts)
            transforms.append(inverse)
            masks.append(hits(beams, inverse))
            palm = parts[[p.GetName() for p in glove.GetChildren()].index("Palm"), 3, :3]
            palms.append(palm)
            upper, lower = [
                np.array(cache.GetLocalToWorldTransform(root.GetChild(part)))
                for part in ("Upper", "Lower")
            ]
            shoulder, elbow = upper[3, :3], lower[3, :3]
            wrist = elbow + LOWER * lower[2, :3]
            # Both links must stay behind the curtain. Only the gloves can break beams.
            if not (
                np.allclose(shoulder + UPPER * upper[2, :3], elbow, atol=1e-6)
                and np.allclose(wrist, palm - [0, 0.074, 0], atol=1e-6)
                and max(shoulder[1] + 0.08, elbow[1] + 0.06, wrist[1] + 0.041) < beams[:, :, 1].min()
            ):
                raise ValueError(f"Invalid arm pose at frame {frame}, {side}")
            arms.append([shoulder, elbow, wrist])
            key = side.lower()
            target = targets[i]
            sample[key + "_target"] = f"R{target[0]}C{target[1]}" if target else ""
            for joint, position in zip(("shoulder", "elbow", "wrist", "palm"), (*arms[-1], palm)):
                for axis, value in zip("xyz", position):
                    sample[f"{key}_{joint}_{axis}_m"] = round(float(value), 6)
            sample[key + "_gl_r"] = bits(masks[-1][:52])
            sample[key + "_gl_v"] = bits(masks[-1][52:])
        # Exclude the rack and other body parts. This measures glove-on-glove occlusion only.
        for i, side in enumerate(SIDES):
            sample[side.lower() + "_palm_occluded_by_glove"] = int(
                hits([[eye, palms[i]]], transforms[1 - i])[0]
            )
        union = masks[0] | masks[1]
        sample["gl_r_bits"] = bits(union[:52])
        sample["gl_v_bits"] = bits(union[52:])
        sample["hands_breaking_beams"] = sum(int(m.any()) for m in masks)
        yield sample


def main():
    stage = Usd.Stage.Open(str(HUMAN))
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    rows = list(samples(stage))
    with OUTPUT.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for row in rows[43::CYCLE]:
        print(
            row["trial"],
            row["left_target"],
            row["right_target"],
            row["hands_breaking_beams"],
            "occluded L/R",
            row["left_palm_occluded_by_glove"],
            row["right_palm_occluded_by_glove"],
        )
    print(f"Wrote {len(rows)} frames to {OUTPUT}")


if __name__ == "__main__":
    main()
