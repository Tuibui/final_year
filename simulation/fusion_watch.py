"""Watch an operator pick from each cell in Isaac Sim with live detection and decision status.

One hand at a time visits the 25 openings. Every fourth monitored reach deliberately asks
for a neighbouring cell, and column 5 has no GL-V coverage, so those must be withheld.
The detector is simulated, with 200 ms delay and 95% recall. For the operator it boxes only the
glove pixels the camera can see. For --hand-only it uses the true position, even when hidden.
"""

import argparse
import contextlib
import io
import json
import os
import subprocess
import sys
import time
import traceback

import numpy as np
import torch
from fusion_env import DT, STEPS, WIDE, Camera, FusionEnv, rule
from fusion_train import LOGS, config, policy_steps
from PIL import Image, ImageDraw, ImageFont
from rack import COLS, FPS, OUT, PARTS, PER_REACH, ROWS, SCENE, TARGETS, sample_stage

MIN_PIXELS = 250  # smallest visible glove area at 960 x 540 treated as detectable
LEAD = 8  # control steps shown to the policy before each reach begins
SIZE = (960, 540)
GREEN, RED, AMBER, GREY, TEXT = "#4fd37a", "#ff6b5e", "#ffb043", "#33465c", "#f3f6fd"


VIEWER = """import sys, cv2, numpy as np
name, shape = 'Detection status', (870, 960, 3)
cv2.namedWindow(name, cv2.WINDOW_NORMAL)
cv2.resizeWindow(name, 960, 870)
while True:
    data = sys.stdin.buffer.read(870 * 960 * 3)
    if len(data) < 870 * 960 * 3: break
    cv2.imshow(name, np.frombuffer(data, np.uint8).reshape(shape)[:, :, ::-1])
    if cv2.waitKey(1) & 255 in (27, ord('q')) or cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1: break
"""


def plan(order):
    """Requested cell (0-based row, column) for each reach, and whether it is correct."""
    result = []
    for i, (row, col) in enumerate(TARGETS[k] for k in order):
        wrong = col == 5 or i % 4 == 3
        want = col - 1 if not wrong else (col - 2 if col > 1 else col)
        result.append((row - 1, want, not wrong))
    return result


def hand_only(rng, project):
    """The floating hand: every frame is visible to the detector."""
    from pxr import Usd

    samples = list(sample_stage(Usd.Stage.Open(str(SCENE))))
    palms, rows, cols = (np.array([s[k] for s in samples]) for k in (1, 2, 3))
    parts = np.array([PARTS[name] for name in PARTS if name != "Sleeve"])
    a, b = np.meshgrid(np.linspace(0, np.pi, 9), np.linspace(0, 2 * np.pi, 16))
    ball = np.stack([np.sin(a) * np.cos(b), np.sin(a) * np.sin(b), np.cos(a)], -1).reshape(-1, 3)
    shape = (parts[:, None, 0] + parts[:, None, 1] * ball).reshape(-1, 3)
    shots = []
    for palm in palms[::2]:
        found, jitter = rng.random() < 0.95, rng.normal(0, 0.006, 2)
        corners = project(palm + shape) + jitter
        shots.append([detection(rng, np.concatenate([corners.min(0), corners.max(0)]).clip(0, 1),
                                project(palm) + jitter)] if found else [])
    order = np.arange(len(TARGETS))
    return rows, cols, shots, PER_REACH * np.arange(len(order) + 1), order


def operator(rng, project):
    """The full-body operator: boxes come from the glove pixels rendered for the camera."""
    folder = OUT / "human"
    try:
        truth, labels = np.load(folder / "pick_truth.npz"), np.load(folder / "pick_labels.npz")
    except FileNotFoundError as error:
        raise SystemExit(f"{error}\nRun human_pick.py, then pick_labels.py") from None
    shots = []
    for pixels, boxes in zip(labels["pixels"], labels["boxes"]):
        seen = []
        for count, box in zip(pixels, boxes):
            if count >= MIN_PIXELS and rng.random() < 0.95:
                box = (box + np.tile(rng.normal(0, 0.006, 2), 2)).clip(0, 1)
                seen.append(detection(rng, box, (box[:2] + box[2:]) / 2))
        shots.append(seen)
    if not np.array_equal(labels["starts"] if "starts" in labels else [], truth["starts"]):
        raise SystemExit("The labels belong to another take. Run pick_labels.py")
    return truth["rows"], truth["cols"], shots, truth["starts"], truth["order"]


def detection(rng, box, point):
    return {"box": box, "point": point, "score": float(np.clip(rng.normal(0.88, 0.05), 0.3, 1))}


def simulate(human):
    """Precompute the sensor stream and the three decisions for every reach."""
    rng, camera = np.random.default_rng(4), Camera("cpu")

    def project(points):
        return camera(torch.tensor(np.asarray(points), dtype=torch.float32)).numpy()

    rows, cols, shots, starts, order = (operator if human else hand_only)(rng, project)
    rows = rows[:, ::-1]  # beam 52 is at the top

    def at(array, seconds, first):
        # Evidence from before the request belongs to the previous pick.
        frame = int(np.floor(seconds * FPS + 1e-6))
        return array[frame] if first <= frame < len(array) else np.zeros_like(array[0])

    def cell(blocked, cells):
        index = np.flatnonzero(blocked)
        return int((index.mean() + 0.5) * cells / len(blocked)) if len(index) else None

    targets, streams = plan(order), []
    data = {k: [] for k in ("features", "match", "hand", "score", "distance", "target")}
    for i, (want_row, want_col, _) in enumerate(targets):
        centre = project([[COLS[want_col], 0.038, ROWS[want_row]]])[0]
        stream, previous = [], None
        for step in range(STEPS):
            now = starts[i] / FPS + (step - LEAD) * DT
            x, y = at(rows, now - 0.05, starts[i]), at(cols, now - 0.107, starts[i])
            row, col = cell(x, 5), cell(y, 4)
            shot = int(np.floor((now - 0.2) * 15 + 1e-6))
            fresh, previous = shot >= 0 and shot != previous, shot
            seen = shots[shot] if starts[i] <= 2 * shot < 2 * len(shots) else []
            hand = bool(fresh and seen)
            # With both gloves in view, use the box nearest the requested cell.
            best = min(seen, key=lambda d: np.linalg.norm(d["point"] - centre), default=None)
            offset = best["point"] - centre if hand else np.zeros(2)
            match = (row, col) == (want_row, want_col)
            data["features"].append([1, 1, x.sum() / 5, y.sum() / 5,
                                     0 if row is None else (row - want_row) / 2,
                                     0 if col is None else (col - want_col) / 2,
                                     match, fresh, hand, best["score"] if hand else 0, *(5 * offset)])
            data["match"].append(match)
            data["hand"].append(hand)
            data["score"].append(best["score"] if hand else 0)
            data["distance"].append(np.linalg.norm(offset) if hand else np.inf)
            stream.append({"rows": x, "cols": y, "cell": (row, col), "seen": seen})
        data["target"].append(want_row * 4 + want_col)
        streams.append(stream)
    n = len(targets)
    kinds = {"features": torch.float32, "match": torch.bool, "hand": torch.bool, "score": torch.float32,
             "distance": torch.float32, "target": torch.long}
    data = {k: torch.tensor(np.array(v), dtype=kinds[k]) for k, v in data.items()}
    for key in ("match", "hand", "score", "distance"):
        data[key] = data[key].reshape(n, STEPS)
    data["features"] = data["features"].reshape(n, STEPS, -1)
    data["healthy"] = torch.ones(n, STEPS, dtype=torch.bool)
    # Only the current reach may decide.
    for i, length in enumerate(np.diff(starts)):
        data["healthy"][i, LEAD + round(length / FPS / DT):] = False

    from rsl_rl.runners import OnPolicyRunner

    report = json.loads((LOGS / "report_wide_seed0.json").read_text())
    with contextlib.redirect_stdout(io.StringIO()):
        runner = OnPolicyRunner(FusionEnv(16, "cpu", WIDE, pool=16), config(0), None, "cpu")
    runner.load(str(LOGS / "policy_wide_seed0.pt"), map_location="cpu")
    decisions = {name: rule(data, *map(float, values)) for name, values in report["tuned"].items()}
    decisions["RL"] = policy_steps(runner.get_inference_policy("cpu"), data)
    return starts, order, targets, streams, {k: v.tolist() for k, v in decisions.items()}


def font(size):
    return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", size)


FONTS = {}


def panel(image, frame, starts, targets, streams, decisions):
    """Camera view with the detection box, beams and decisions for one frame."""
    for size in (18, 24, 30):
        FONTS.setdefault(size, font(size))
    reach = int(np.searchsorted(starts, frame, "right")) - 1
    inside = frame - starts[reach]
    step = min(LEAD + int(inside / FPS / DT + 1e-6), STEPS - 1)
    state = streams[reach][step]
    canvas = Image.new("RGB", (SIZE[0], SIZE[1] + 330), "#0d1825")
    canvas.paste(image, (0, 0))
    draw = ImageDraw.Draw(canvas)

    def text(x, y, value, size=18, color=TEXT):
        draw.text((x, y), value, font=FONTS[size], fill=color, anchor="lm")

    detected = bool(state["seen"])
    for shot in state["seen"]:
        x1, y1, x2, y2 = shot["box"] * np.array(SIZE * 2)
        draw.rectangle((x1, y1, x2, y2), outline=GREEN, width=4)
        text(x1, y2 + 14, f"hand {shot['score']:.2f}", 18, GREEN)
    row, col = state["cell"]
    want_row, want_col, correct = targets[reach]
    here = f"R{row + 1}C{col + 1}" if row is not None and col is not None else "--"
    text(20, 570, f"REACH {reach + 1:02}/{len(targets)}", 24)
    text(230, 570, f"TARGET R{want_row + 1}C{want_col + 1}", 24, AMBER)
    text(460, 570, f"CURTAIN {here}", 24,
         GREY if here == "--" else GREEN if (row, col) == (want_row, want_col) else RED)
    text(700, 570, "HAND DETECTED" if detected else "NO HAND", 24, GREEN if detected else RED)
    for y, name, bits in ((612, "GL-R", state["rows"]), (646, "GL-V", state["cols"])):
        text(20, y, name)
        for k, bit in enumerate(bits):
            draw.rectangle((90 + k * 16, y - 11, 101 + k * 16, y + 11), fill=AMBER if bit else GREY)
    for k, (name, steps) in enumerate(decisions.items()):
        y, decided, ended = 700 + k * 40, steps[reach] <= step, frame >= starts[reach + 1] - 8
        if decided:
            label, color = "CONFIRMED", GREEN if correct else RED
        else:
            label, color = ("WITHHELD", RED if correct else GREEN) if ended else ("WAITING", TEXT)
        text(20, y, name, 24)
        text(460, y, label, 24, color)
    text(20, 842, "Expected: " + ("confirm" if correct else "withhold (wrong or uncovered cell)")
         + "   |   Simulated detector   |   Green = correct", 18, "#a3b5c9")
    return canvas


def summary(order, targets, decisions):
    for name, steps in decisions.items():
        right = [(s < STEPS) == ok for s, (_, _, ok) in zip(steps, targets)]
        missed = ["R{}C{}".format(*TARGETS[order[i]]) for i, good in enumerate(right) if not good]
        print(f"{name:25} {sum(right)}/{len(right)} correct", "wrong at: " + ", ".join(missed) if missed else "")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed, 1 is real time")
    parser.add_argument("--check", action="store_true", help="Print the decisions without opening Isaac Sim")
    parser.add_argument("--hand-only", action="store_true", help="Show the floating hand instead of the operator")
    parser.add_argument("--shots", type=int, nargs="*", help="Open the window, save these frames, then exit")
    args = parser.parse_args()
    if args.check:
        _, order, targets, _, decisions = simulate(not args.hand_only)
        summary(order, targets, decisions)
        return
    from isaacsim import SimulationApp

    viewer = None

    app = SimulationApp({"headless": False, "width": 1720, "height": 980, "renderer": "RaytracedLighting"})
    try:
        import omni.kit.renderer_capture
        import omni.replicator.core as rep
        import omni.timeline
        import omni.ui as ui
        import omni.usd
        from omni.kit.viewport.utility import get_active_viewport

        context = omni.usd.get_context()
        scene = SCENE if args.hand_only else SCENE.with_name("human_pick.usdc")
        if not context.open_stage(str(scene)):
            raise RuntimeError(f"Could not open {scene}")
        while context.get_stage_loading_status()[2] > 0:
            app.update()
        starts, order, targets, streams, decisions = simulate(not args.hand_only)
        summary(order, targets, decisions)
        get_active_viewport().camera_path = "/World/Overview" if args.hand_only else "/World/OperatorView"
        product = rep.create.render_product("/World/Hikvision", SIZE)
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach(product)
        for title in ("Stage", "Render Settings", "Property", "Content", "Console", "Main ToolBar"):
            if other := ui.Workspace.get_window(title):
                other.visible = False
        capture = omni.kit.renderer_capture.acquire_renderer_capture_interface()
        timeline = omni.timeline.get_timeline_interface()
        def advance():
            # The annotator only delivers images for frames requested through Replicator.
            rep.orchestrator.step(rt_subframes=1, delta_time=0.0)

        for _ in range(20):
            advance()
            if np.asarray(rgb.get_data()).size == SIZE[0] * SIZE[1] * 4:
                break
        else:
            raise RuntimeError(f"No camera image, last shape {np.asarray(rgb.get_data()).shape}")
        # Isaac's OpenCV has no window support. The system one does.
        viewer = subprocess.Popen(["/usr/bin/python3", "-c", VIEWER], stdin=subprocess.PIPE,
                                  env={k: v for k, v in os.environ.items()
                                       if k in ("DISPLAY", "XAUTHORITY", "HOME", "PATH", "XDG_RUNTIME_DIR")})
        total, start, shots = int(starts[-1]), time.perf_counter(), list(args.shots or [])
        print("Running. Press q in the Detection status window to stop.", flush=True)
        count = 0
        while app.is_running():
            if args.shots is not None:
                if count // 12 >= len(shots):
                    break
                frame = shots[count // 12]
            else:
                frame = int((time.perf_counter() - start) * FPS * args.speed) % total
            timeline.set_current_time(frame / FPS)
            advance()
            count += 1
            pixels = rgb.get_data()
            image = panel(Image.fromarray(np.asarray(pixels).reshape(SIZE[1], SIZE[0], 4)).convert("RGB"),
                          frame, starts, targets, streams, decisions)
            try:
                viewer.stdin.write(image.tobytes())
                viewer.stdin.flush()
            except BrokenPipeError:  # the status window was closed
                break
            if args.shots is not None and count % 12 == 0:
                (OUT / "fusion").mkdir(exist_ok=True)
                image.save(OUT / "fusion" / f"watch_{frame}.png")
                capture.capture_next_frame_swapchain(str(OUT / "fusion" / f"window_{frame}.png"))
        if args.shots is None:
            return
        print(f"{count / (time.perf_counter() - start):.1f} updates/s", flush=True)
    except KeyboardInterrupt:
        pass
    except Exception:
        # Isaac Sim exits the process on close, before Python would print this.
        traceback.print_exc()
        sys.stderr.flush()
    finally:
        if viewer:
            with contextlib.suppress(OSError):
                viewer.stdin.close()
        app.close()


if __name__ == "__main__":
    main()
