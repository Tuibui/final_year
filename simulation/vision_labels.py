"""Render per-hand visible and unoccluded masks for the clean Hikvision frames.

Extent "hand" covers fingers, thumb and palm. Extent "whole" adds the wrist and cuff.
Occluded and out-of-image area comes from projecting the posed parts, checked against
isolated renders of a few frames. Edits stay in the session layer. Labels are for
scoring only and must never reach decision logic.
"""

import argparse
import csv
import time

import cv2
import numpy as np
from rack import FPS, OUT

DATA = OUT / "human"
VISION = DATA / "vision"
WIDTH, HEIGHT = 960, 540
SIDES = ("left", "right")
EXTENTS = ("hand", "whole")
CHECKS = [90 * trial + step for trial in range(7) for step in (0, 26, 40)]
PAD = 540  # canvas margin for the part of a hand outside the image


def box(mask):
    """Half-open x1, y1, x2, y2 pixel box, or None for an empty mask."""
    ys, xs = np.nonzero(mask)
    if not len(xs):
        return None
    return [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1]


def silhouette(parts, project):
    """Fill the projected hull of each convex part on a padded canvas."""
    canvas = np.zeros((HEIGHT + 2 * PAD, WIDTH + 2 * PAD), np.uint8)
    for points in parts:
        pixels = project(points) + PAD
        cv2.fillConvexPoly(canvas, cv2.convexHull(np.rint(pixels - 0.5).astype(np.int32)), 1)
    return canvas.astype(bool)


def hand_parts(stage, cache, side, extent):
    """World points on the glove ellipsoids, plus the cuff mesh for the whole extent."""
    from pxr import UsdGeom

    root = stage.GetPrimAtPath("/World/Operator/" + side.title())
    a, b = np.meshgrid(np.linspace(0, np.pi, 25), np.linspace(0, 2 * np.pi, 48, endpoint=False))
    sphere = np.stack([np.sin(a) * np.cos(b), np.sin(a) * np.sin(b), np.cos(a)], -1).reshape(-1, 3)
    prims = [(p, sphere) for p in root.GetChild("Glove").GetChildren()
             if extent == "whole" or p.GetName() != "Wrist"]
    if extent == "whole":
        cuff = root.GetChild("Lower").GetChild("Cuff")
        prims.append((cuff, np.asarray(UsdGeom.Mesh(cuff).GetPointsAttr().Get(), float)))
    for prim, points in prims:
        matrix = np.array(cache.GetLocalToWorldTransform(prim))
        yield points @ matrix[:3, :3] + matrix[3, :3]


def owner(path):
    """Map a prim path to 1/2 (left/right hand), 3/4 (left/right wrist or cuff) or 0."""
    for value, side in enumerate(SIDES, 1):
        root = f"/World/Operator/{side.title()}/"
        if path.startswith((root + "Glove/Wrist", root + "Lower/Cuff")):
            return value + 2
        if path.startswith(root + "Glove/"):
            return value
    return 0


def select(mask, side, extent):
    value = SIDES.index(side) + 1
    return (mask == value) | ((mask == value + 2) if extent == "whole" else False)


def render(frames, checks):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": 1280, "height": 720, "renderer": "RaytracedLighting"})
    try:
        import carb.settings
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from human import HUMAN
        from pxr import UsdGeom

        context = omni.usd.get_context()
        if not context.open_stage(str(HUMAN)):
            raise RuntimeError(f"Could not open {HUMAN}")
        while context.get_stage_loading_status()[2] > 0:
            app.update()
        stage = context.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        # Upscaling would render the ids at a fraction of the image resolution.
        carb.settings.get_settings().set("/rtx/post/aa/op", 0)
        timeline = omni.timeline.get_timeline_interface()
        product = rep.create.render_product("/World/Hikvision", (WIDTH, HEIGHT))
        ids = rep.AnnotatorRegistry.get_annotator("instance_id_segmentation", init_params={"colorize": False})
        ids.attach(product)

        def capture(frame):
            timeline.set_current_time(frame / FPS)
            app.update()
            rep.orchestrator.step(rt_subframes=2, delta_time=0.0)
            if round(timeline.get_current_time() * FPS) != frame:
                raise RuntimeError(f"Timeline missed frame {frame}")
            result = ids.get_data()
            image = np.asarray(result["data"]).reshape(HEIGHT, WIDTH)
            mask = np.zeros((HEIGHT, WIDTH), np.uint8)
            for key, path in result["info"]["idToLabels"].items():
                if value := owner(str(path)):
                    mask[image == int(key)] = value
            return mask

        start = time.perf_counter()
        capture(frames[0])
        print(f"First capture, including shader setup: {time.perf_counter() - start:.1f} s", flush=True)
        start = time.perf_counter()
        layers = {"visible": {f: capture(f) for f in frames}}
        print(f"Visible pass: {time.perf_counter() - start:.1f} s", flush=True)
        # Isolate one hand at a time to obtain its shape without any occluder.
        keep = {s: [f"/World/Operator/{s.title()}/Glove", f"/World/Operator/{s.title()}/Lower/Cuff"] for s in SIDES}
        for side in SIDES:
            hidden = []
            for prim in stage.Traverse():
                path = str(prim.GetPath())
                if not prim.IsA(UsdGeom.Gprim) or any(path.startswith(k) for k in keep[side]):
                    continue
                UsdGeom.Imageable(prim).GetVisibilityAttr().Set("invisible")
                hidden.append(prim)
            app.update()
            layers[side] = {f: capture(f) for f in checks}
            for prim in hidden:
                UsdGeom.Imageable(prim).GetVisibilityAttr().Set("inherited")
        (VISION / "masks").mkdir(parents=True, exist_ok=True)
        for frame in frames:
            np.savez_compressed(VISION / "masks" / f"{frame}.npz",
                                **{name: masks[frame] for name, masks in layers.items() if frame in masks})
        print(f"Rendered masks for {len(frames)} frames", flush=True)
    finally:
        app.close()


def label(frames):
    """Derive boxes and cross-check the rendered masks against the fitted camera."""
    import json

    from fit_camera import PROFILE, project
    from human import HUMAN
    from pxr import Usd, UsdGeom

    profile = json.loads(PROFILE.read_text())
    params = [*profile["rotation_xyz_deg"], profile["k1"]]
    scale = np.array([WIDTH, HEIGHT]) / profile["reference_size"]
    stage = Usd.Stage.Open(str(HUMAN))
    with (DATA / "ground_truth.csv").open() as file:
        truth = list(csv.DictReader(file))
    rows = []
    for frame in frames:
        cache = UsdGeom.XformCache(frame)
        with np.load(VISION / "masks" / f"{frame}.npz") as masks:
            for side in SIDES:
                for extent in EXTENTS:
                    parts = hand_parts(stage, cache, side, extent)
                    full = silhouette(parts, lambda p: project(p, params) * scale)
                    crop = full[PAD:PAD + HEIGHT, PAD:PAD + WIDTH]
                    visible = select(masks["visible"], side, extent)
                    agreement = ""
                    # An isolated wrist still hides part of the palm, so check the whole shape.
                    if extent == "whole" and side in masks:
                        alone = select(masks[side], side, extent)
                        if union := (crop | alone).sum():
                            agreement = round(float((crop & alone).sum() / union), 4)
                    row = truth[frame]
                    rows.append({
                        "frame": frame, "trial": row["trial"], "step": row["step"], "side": side,
                        "extent": extent, "target": row[side + "_target"],
                        "in_beams": int("1" in row[side + "_gl_r"] + row[side + "_gl_v"]),
                        "visible_px": int(visible.sum()), "in_image_px": int(crop.sum()),
                        "full_px": int(full.sum()),
                        "visible_box": " ".join(map(str, box(visible) or [])),
                        "projection_iou": agreement,
                    })
    with (VISION / "labels.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    scores = [r["projection_iou"] for r in rows if r["projection_iou"] != ""]
    print(f"{len(rows)} labels, {len(scores)} checked. Rendered vs projected silhouette IoU: "
          f"mean {np.mean(scores):.3f}, min {np.min(scores):.3f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frame", type=int, nargs="+", default=list(range(0, 630, 2)))
    parser.add_argument("--labels-only", action="store_true", help="Reuse the saved masks")
    parser.add_argument("--render-only", action="store_true")
    args = parser.parse_args()
    if not args.labels_only:
        render(args.frame, [f for f in CHECKS if f in args.frame])
    if not args.render_only:
        label(args.frame)
