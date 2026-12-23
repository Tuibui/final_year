"""Render both rack cameras in Isaac Sim, or open the scene interactively."""
import argparse

from isaacsim import SimulationApp
from rack import OUT, SCENE

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--gui", action="store_true", help="Open the interactive stage instead of exporting PNGs")
parser.add_argument("--frame", type=int, nargs="+", default=[24], help="Time code, 30 frames/s")
parser.add_argument("--reference", action="store_true",
                    help="Compare the two camera models without the hand or CAD-only dividers")
parser.add_argument("--human", action="store_true", help="Use the two-arm operator layer")
parser.add_argument("--sequence", action="store_true", help="Render both operator views at 15 Hz")
args = parser.parse_args()
if args.sequence:
    if args.gui or args.reference:
        parser.error("--sequence is a headless operator export")
    args.human = True
if args.human and args.reference:
    parser.error("--human and --reference are separate scenes")
scene = SCENE.with_name("human.usdc") if args.human else SCENE


app = SimulationApp({"headless": not args.gui, "width": 1280, "height": 720,
                     "renderer": "RaytracedLighting"})
try:
    import omni.timeline
    import omni.usd

    context = omni.usd.get_context()
    if not context.open_stage(str(scene)):
        raise RuntimeError(f"Could not open {scene}")
    while context.get_stage_loading_status()[2] > 0:
        app.update()
    if args.sequence:
        args.frame = range(0, int(context.get_stage().GetEndTimeCode()), 2)
    if any(not 0 <= f < context.get_stage().GetEndTimeCode() for f in args.frame):
        parser.error("frame outside the scripted sequence")
    if args.reference:
        from pxr import UsdGeom
        stage = context.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        UsdGeom.Imageable(stage.GetPrimAtPath("/World/Hand")).MakeInvisible()
        # Low frontal light separates the thin board faces from their tops.
        stage.GetPrimAtPath("/World/Key").GetAttribute("xformOp:rotateXYZ").Set((78, 0, 0))
        stage.GetPrimAtPath("/World/Key").GetAttribute("inputs:intensity").Set(3300.)
        # The supplied frame shows open rows. Keep all geometry in the saved assembly.
        hidden = {f"NONE ({i})" for i in [81, 82, 83, 84, 87, 89, 90, 91, 92, 93, 96]}
        for prim in stage.GetPrimAtPath("/World/Rack").GetChildren():
            if prim.GetDisplayName().split(" (all_shelf")[0] in hidden:
                UsdGeom.Imageable(prim).MakeInvisible()
    timeline = omni.timeline.get_timeline_interface()
    fps = context.get_stage().GetTimeCodesPerSecond()
    timeline.set_current_time(args.frame[0] / fps)
    app.update()
    if args.gui:
        from omni.kit.viewport.utility import get_active_viewport

        view = "OperatorView" if args.human else ("Hikvision" if args.reference else "Overview")
        get_active_viewport().camera_path = "/World/" + view
        app.update()
        print(f"Opened {scene} at frame {args.frame[0]} in {get_active_viewport().camera_path}", flush=True)
        while app.is_running():
            app.update()
    else:
        import omni.replicator.core as rep
        from PIL import Image
        from pxr import UsdGeom

        output = OUT / "human" if args.human else OUT
        if args.sequence:
            output = output / "frames"
        output.mkdir(parents=True, exist_ok=True)
        cameras = ("Overhead", "Hikvision") if args.reference else ("Overview", "Overhead", "Hikvision")
        if args.human:
            cameras = ("OperatorView", "Hikvision")
        for camera in cameras:
            camera_path = "/World/" + camera
            size = (2688, 1520) if camera == "Hikvision" else (1280, 720)
            if camera == "Overhead":
                # RTX fits the pinhole to the render aspect. Render its whole
                # gate before sampling the nominal 2688 x 1520 camera raster.
                cam = UsdGeom.Camera.Get(context.get_stage(), camera_path)
                aspect = cam.GetHorizontalApertureAttr().Get() / cam.GetVerticalApertureAttr().Get()
                size = (2688, round(2688 / aspect))
            if args.sequence:
                size = (960, 540)
            product = rep.create.render_product(camera_path, size)
            rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach(product)
            for frame in args.frame:
                timeline.set_current_time(frame / fps)
                app.update()
                rep.orchestrator.step(rt_subframes=3 if args.sequence else 12, delta_time=0.0)
                if round(timeline.get_current_time() * fps) != frame:
                    raise RuntimeError(f"Timeline missed frame {frame}")
                prefix = "reference_" if args.reference else ""
                path = output / f"{prefix}{camera.lower()}_{frame}.png"
                image = Image.fromarray(rgb.get_data()).convert("RGB")
                if camera == "Overhead":
                    image = image.resize((2688, 1520), Image.Resampling.BILINEAR)
                if args.reference:
                    image = image.resize((753, 423), Image.Resampling.LANCZOS)
                image.save(path, compress_level=1 if args.sequence else 6)
                if camera == "Overhead" and not args.reference:
                    # Preserve the 4:3 comparison crop for the older screen recording.
                    crop = image.resize((1280, 720)).crop((160, 0, 1120, 720)).resize((640, 480))
                    crop.save(OUT / f"crop_{frame}.png")
                print(f"Saved {path}", flush=True)
            rgb.detach(product)
            product.destroy()
finally:
    app.close()
