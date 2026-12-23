"""Render which part of each glove the simulated Hikvision camera can see in human_pick.usdc."""

import sys
import time
import traceback

import numpy as np
from isaacsim import SimulationApp

WIDTH, HEIGHT = 960, 540


def main(app):
    # USD libraries must load after Isaac Sim has started.
    import carb.settings
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from human_pick import PICK, TRUTH
    from rack import FPS, OUT
    from vision_labels import box, owner

    context = omni.usd.get_context()
    if not context.open_stage(str(PICK)):
        raise RuntimeError(f"Could not open {PICK}")
    while context.get_stage_loading_status()[2] > 0:
        app.update()
    carb.settings.get_settings().set("/rtx/post/aa/op", 0)  # DLSS halves the mask resolution
    ids = rep.AnnotatorRegistry.get_annotator("instance_id_segmentation", init_params={"colorize": False})
    ids.attach(rep.create.render_product("/World/Hikvision", (WIDTH, HEIGHT)))
    timeline = omni.timeline.get_timeline_interface()
    starts = np.load(TRUTH)["starts"]
    count = starts[-1]
    frames = np.arange(0, count, 2)  # 15 Hz camera
    start = time.perf_counter()
    pixels, boxes = np.zeros((len(frames), 2), int), np.zeros((len(frames), 2, 4))
    for i, frame in enumerate(frames):
        if i % 100 == 0:
            spent = time.perf_counter() - start
            left = f", about {spent / i * (len(frames) - i):.0f} s left" if i else ""
            print(f"Rendering {i}/{len(frames)}{left}", flush=True)
        timeline.set_current_time(frame / FPS)
        app.update()
        rep.orchestrator.step(rt_subframes=1 if i else 4, delta_time=0.0)
        data = ids.get_data()
        image = np.asarray(data["data"]).reshape(HEIGHT, WIDTH)
        for side in (0, 1):
            keys = [int(k) for k, path in data["info"]["idToLabels"].items() if owner(str(path)) == side + 1]
            mask = np.isin(image, keys)
            if mask.any():
                pixels[i, side] = mask.sum()
                boxes[i, side] = np.array(box(mask)) / (WIDTH, HEIGHT, WIDTH, HEIGHT)
    np.savez_compressed(OUT / "human" / "pick_labels.npz", pixels=pixels, boxes=boxes, starts=starts)
    print(f"Labelled {len(frames)} camera frames in {time.perf_counter() - start:.0f} s", flush=True)


if __name__ == "__main__":
    application = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        main(application)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
    finally:
        application.close()
