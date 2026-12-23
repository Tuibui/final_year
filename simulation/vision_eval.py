"""Score hand predictions against rendered labels, by hand, trial and phase."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from vision_infer import DATA, iou

VISION = DATA / "vision"
MIN_PIXELS = 150  # smaller visible hands are ignored, neither required nor penalised
HEIGHT = 540
ROI = 0.5


def load_labels(path=VISION / "labels.csv", extent="hand"):
    frames = defaultdict(list)
    with Path(path).open() as file:
        for row in csv.DictReader(file):
            if row["extent"] != extent:
                continue
            for key in ("frame", "step", "in_beams", "visible_px", "in_image_px", "full_px"):
                row[key] = int(row[key])
            row["box"] = [float(v) for v in row["visible_box"].split()] or None
            row["shown"] = row["visible_px"] / row["full_px"]
            frames[row["frame"]].append(row)
    return dict(frames)


def load_predictions(path):
    with Path(path).open() as file:
        header, *rows = map(json.loads, file)
    if header.get("kind") not in ("inference", "fixture"):
        raise ValueError("Predictions must declare inference or fixture")
    if len({r["frame"] for r in rows}) != len(rows):
        raise ValueError("Duplicate prediction frame")
    return header, {r["frame"]: r for r in rows}


def match(hands, boxes, limit):
    """Greedy by score. Returns hand index -> box index, and false positive indices."""
    matched, false = {}, []
    overlap = iou([h["box"] or [0, 0, 0, 0] for h in hands], [b[:4] for b in boxes])
    for j in sorted(range(len(boxes)), key=lambda k: -boxes[k][4]):
        free = [i for i in range(len(hands)) if i not in matched and overlap[i, j] >= limit]
        if free:
            matched[max(free, key=lambda i: overlap[i, j])] = j
        else:
            false.append(j)
    return matched, false


def in_roi(box):
    """Same half-open top-region rule as hand_detect::center_in_top_region."""
    return 0 <= (box[1] + box[3]) / 2 < HEIGHT * ROI


def score(labels, predictions, threshold=0.30, limit=0.5):
    """One record per scorable hand, plus frame totals. Invalid frames stay separate."""
    hands, frames, unknown = [], [], []
    for frame, truth in sorted(labels.items()):
        result = predictions.get(frame)
        if result is None or result["status"] != "ok":
            unknown.append(frame)
            continue
        boxes = [b for b in result["boxes"] if b[4] >= threshold]
        matched, false = match(truth, boxes, limit)
        required = [i for i, h in enumerate(truth) if h["visible_px"] >= MIN_PIXELS]
        for i in required:
            hands.append({**truth[i], "hit": i in matched, "score": boxes[matched[i]][4] if i in matched else None})
        frames.append({"frame": frame, "trial": truth[0]["trial"], "false": len(false),
                       "expected": sum(in_roi(truth[i]["box"]) for i in required),
                       "counted": sum(in_roi(b) for b in boxes)})
    return hands, frames, unknown


def phase(hand):
    return "in beams" if hand["in_beams"] else "outside beams"


def rate(rows):
    return f"{sum(r['hit'] for r in rows)}/{len(rows)} ({np.mean([r['hit'] for r in rows]):.0%})" if rows else "n/a"


def report(labels, header, predictions, threshold, limit):
    hands, frames, unknown = score(labels, predictions, threshold, limit)
    hits, false = sum(h["hit"] for h in hands), sum(f["false"] for f in frames)
    kind = "FIXTURE, not inference" if header["kind"] == "fixture" else f"{header['source']} {header['canvas']}"
    print(f"\n== {kind} | score >= {threshold} | IoU >= {limit}")
    print(f"frames {len(frames)}, unknown {len(unknown)}, recall {rate(hands)}, "
          f"precision {hits / max(hits + false, 1):.0%}, false positives {false}")
    exact = np.mean([f["expected"] == f["counted"] for f in frames])
    print(f"ROI hand count correct in {exact:.0%} of frames")
    print(f"{'trial':14}{'left in':>16}{'left out':>16}{'right in':>16}{'right out':>16}{'FP':>5}")
    for trial in dict.fromkeys(f["trial"] for f in frames):
        cells = [rate([h for h in hands if h["trial"] == trial and h["side"] == s and phase(h) == p])
                 for s in ("left", "right") for p in ("in beams", "outside beams")]
        print(f"{trial:14}" + "".join(f"{c:>16}" for c in cells)
              + f"{sum(f['false'] for f in frames if f['trial'] == trial):>5}")
    for low, high in ((0, .25), (.25, .5), (.5, .75), (.75, 1.01)):
        for side in ("left", "right"):
            print(f"visible {low:.0%}-{min(high, 1):.0%} {side:5}",
                  rate([h for h in hands if h["side"] == side and low <= h["shown"] < high]))
    both = defaultdict(list)
    for h in hands:
        if h["in_beams"]:
            both[h["frame"]].append(h["hit"])
    pairs = [all(v) for v in both.values() if len(v) == 2]
    print(f"both hands in beams and scorable: {len(pairs)} frames, both detected {sum(pairs)}")
    times = [p["latency_ms"] for p in predictions.values() if "latency_ms" in p]
    if times:
        print(f"workstation CPU latency ms: median {np.median(times):.1f}, p95 {np.percentile(times, 95):.1f}")


def overlay(labels, predictions, frames, threshold):
    """Contact sheet: visible masks tinted, labels thin, predictions thick."""
    import cv2

    tiles = []
    for frame in frames:
        image = cv2.imread(str(DATA / "frames" / f"hikvision_{frame}.png"))
        with np.load(VISION / "masks" / f"{frame}.npz") as masks:
            for value, color in ((1, (0, 160, 255)), (2, (255, 200, 0))):
                area = masks["visible"] == value
                image[area] = (0.5 * image[area] + 0.5 * np.array(color)).astype(np.uint8)
        for hand in labels[frame]:
            if hand["box"]:
                x1, y1, x2, y2 = map(int, hand["box"])
                cv2.rectangle(image, (x1, y1), (x2 - 1, y2 - 1), (0, 255, 0), 1)
        for *corners, value in predictions[frame]["boxes"]:
            if value >= threshold:
                x1, y1, x2, y2 = map(int, corners)
                cv2.rectangle(image, (x1, y1), (x2, y2), (0, 0, 255), 3)
                cv2.putText(image, f"{value:.2f}", (x1, y2 + 22), 0, .7, (0, 0, 255), 2)
        cv2.putText(image, f"{frame} {labels[frame][0]['trial']}", (12, 525), 0, .8, (255, 255, 255), 2)
        tiles.append(image)
    while len(tiles) % 2:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    cv2.imwrite(str(VISION / "overlay.png"), sheet)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("predictions", type=Path, nargs="*", default=[VISION / "predictions_png_stretch.jsonl"])
    parser.add_argument("--threshold", type=float, default=0.30)
    parser.add_argument("--iou", type=float, default=0.5)
    parser.add_argument("--extent", choices=("hand", "whole"), default="hand")
    parser.add_argument("--overlay", type=int, nargs="*")
    args = parser.parse_args()
    labels = load_labels(extent=args.extent)
    print(f"label extent: {args.extent}")
    for path in args.predictions:
        header, predictions = load_predictions(path)
        report(labels, header, predictions, args.threshold, args.iou)
    if args.overlay:
        overlay(labels, predictions, args.overlay, args.threshold)


if __name__ == "__main__":
    main()
