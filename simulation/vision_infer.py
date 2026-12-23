"""Run the deployed hand detector offline on the clean synthetic camera stream.

Follows the documented contract: stretch to 640 x 480 as nvstreammux does without
padding, RGB 0-255, then greedy NMS at IoU 0.45. Runs on this workstation's CPU, so
the latency says nothing about the Jetson. Model files stay outside Git.
"""

import argparse
import hashlib
import json
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

DATA = Path(__file__).resolve().parents[1] / "runtime/simulation/human"
MODEL = Path.home() / "tao/deploy/hand_efficientdet_d0_run4_e080_20261022/hand_efficientdet_d0_e080.onnx"
SHA256 = "8bdc4fc2ec3a2186e8ad35d46fe314d1294494b06a0140d6c0010bf8cdf3b600"
DECODE = """import sys, cv2
v = cv2.VideoCapture(sys.argv[1])
assert v.get(cv2.CAP_PROP_FPS) == 15 and v.get(cv2.CAP_PROP_FRAME_COUNT) == 315, 'time base'
while True:
    ok, image = v.read()
    if not ok: break
    sys.stdout.buffer.write(image.tobytes())
"""
CANVAS = (640, 480)
FLOOR = 0.05  # keep weak boxes for the threshold sweep


def iou(a, b):
    """Pairwise IoU of xyxy boxes."""
    a, b = np.reshape(a, (-1, 4)).astype(float), np.reshape(b, (-1, 4)).astype(float)
    size = np.clip(np.minimum(a[:, None, 2:], b[None, :, 2:]) - np.maximum(a[:, None, :2], b[None, :, :2]), 0, None)
    inter = size.prod(2)
    areas = (a[:, 2:] - a[:, :2]).prod(1)[:, None] + (b[:, 2:] - b[:, :2]).prod(1)[None]
    return inter / np.maximum(areas - inter, 1e-9)


def nms(rows, floor=FLOOR, limit=0.45, top=100):
    rows = rows[np.isfinite(rows).all(1) & (rows[:, 4] >= floor)]
    rows = rows[(rows[:, 2] > rows[:, 0]) & (rows[:, 3] > rows[:, 1])]
    rows, kept = rows[np.argsort(-rows[:, 4], kind="stable")], []
    while len(rows) and len(kept) < top:
        kept.append(rows[0])
        rows = rows[1:][iou(rows[:1, :4], rows[1:, :4])[0] <= limit]
    return np.array(kept).reshape(-1, 5)


def to_canvas(image, mode):
    """Return the network image and the scale that maps its boxes back."""
    height, width = image.shape[:2]
    if mode == "stretch":
        return cv2.resize(image, CANVAS), np.array([width / CANVAS[0], height / CANVAS[1]] * 2)
    ratio = min(CANVAS[0] / width, CANVAS[1] / height)
    canvas = np.zeros((CANVAS[1], CANVAS[0], 3), np.uint8)
    small = cv2.resize(image, (round(width * ratio), round(height * ratio)))
    canvas[: small.shape[0], : small.shape[1]] = small
    return canvas, np.full(4, 1 / ratio)


def images(source):
    """Yield the 30 Hz ground-truth frame number and a BGR image."""
    if source == "png":
        for frame in range(0, 630, 2):
            yield frame, cv2.imread(str(DATA / "frames" / f"hikvision_{frame}.png"))
        return
    # The Isaac environment's OpenCV has no H.264 backend. Decode with system Python.
    size = 540 * 960 * 3
    with subprocess.Popen(["/usr/bin/python3", "-c", DECODE, str(DATA / "hikvision_only.mp4")],
                          stdout=subprocess.PIPE) as decoder:
        for n in range(315):
            data = decoder.stdout.read(size)
            yield 2 * n, np.frombuffer(data, np.uint8).reshape(540, 960, 3) if len(data) == size else None
        if decoder.stdout.read(1):
            raise ValueError("Video is longer than the ground truth")
    if decoder.returncode:
        raise RuntimeError("Could not decode the video")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("png", "mp4"), default="png")
    parser.add_argument("--canvas", choices=("stretch", "pad"), default="stretch")
    parser.add_argument("--model", type=Path, default=MODEL)
    args = parser.parse_args()
    digest = hashlib.sha256(args.model.read_bytes()).hexdigest()
    import onnxruntime

    session = onnxruntime.InferenceSession(str(args.model), providers=["CPUExecutionProvider"])
    name = f"{args.source}_{args.canvas}" + ("" if digest == SHA256 else "_" + args.model.stem)
    output = DATA / "vision" / f"predictions_{name}.jsonl"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w") as file:
        file.write(json.dumps({"kind": "inference", "model_sha256": digest, "deployed_model": digest == SHA256,
                               "source": args.source, "canvas": args.canvas, "provider": "CPU"}) + "\n")
        for frame, image in images(args.source):
            if image is None:  # missing input is not zero hands
                file.write(json.dumps({"frame": frame, "status": "invalid", "boxes": []}) + "\n")
                continue
            canvas, scale = to_canvas(image, args.canvas)
            tensor = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32).transpose(2, 0, 1)[None]
            start = time.perf_counter()
            raw = session.run(None, {"rgb": tensor})[0][0]
            elapsed = 1000 * (time.perf_counter() - start)
            found = nms(raw)
            found[:, :4] *= scale
            file.write(json.dumps({"frame": frame, "status": "ok", "latency_ms": round(elapsed, 2),
                                   "boxes": found.round(4).tolist()}) + "\n")
    print(output, "deployed model" if digest == SHA256 else "NOT the deployed model")


if __name__ == "__main__":
    main()
