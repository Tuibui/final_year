"""Assemble the 15 Hz Isaac Sim sequence with synchronized beam and mapper readouts."""

import csv
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parents[1] / "runtime/simulation/human"
BG, MUTED, TEXT = "#0d1825", "#a3b5c9", "#f3f6fd"
LEFT, RIGHT, BOTH = "#ffb043", "#46d4f7", "#d0a5ff"
TITLES = {
    "left_only": "Left hand",
    "right_only": "Right hand",
    "simultaneous": "Two hands, simultaneous entry",
    "crossed": "Crossed reach",
    "same_row": "Two hands in the same row",
    "occlusion": "Overlapping hands in the camera view",
    "staggered": "Right hand enters 300 ms later",
}
FONTS = {
    n: ImageFont.truetype("DejaVuSans-Bold.ttf" if n >= 21 else "DejaVuSans.ttf", n)
    for n in (18, 21, 24, 34)
}


def compose(row, mapper):
    frame = int(row["frame"])
    trial = row["trial"]
    canvas = Image.new("RGB", (1920, 864), BG)
    draw = ImageDraw.Draw(canvas)

    def text(x, y, value, size=18, color=TEXT):
        draw.text((x, y), value, font=FONTS[size], fill=color, anchor="lm")

    index = list(TITLES).index(trial)
    text(30, 35, f"{index + 1:02} / {len(TITLES):02}", 24, RIGHT)
    text(166, 35, TITLES[trial], 34)
    text(1540, 35, f"FRAME   {frame:03}       TIME   {float(row['seconds']):05.2f} s", 21)
    text(30, 86, "ISAAC SIM    /    OPERATOR", 18, MUTED)
    text(988, 86, "VIRTUAL HIKVISION    /    2.8 mm", 18, MUTED)
    for i, camera in enumerate(("operatorview", "hikvision")):
        with Image.open(OUT / "frames" / f"{camera}_{frame}.png") as image:
            canvas.paste(image, (960 * i, 108))
    draw.rectangle((958, 108, 961, 648), fill=BG)
    text(32, 689, "SCRIPTED TARGETS", 18, MUTED)
    for j, (key, color) in enumerate((("left", LEFT), ("right", RIGHT))):
        target = row[key + "_target"] or "idle"
        y = 743 + j * 50
        glove = ("#f5f6f8", "#191c21")[j]
        draw.ellipse((32, y - 11, 54, y + 11), fill=glove, outline=MUTED, width=2)
        text(68, y, key.upper(), 24, color)
        text(203, y, target, 24, TEXT)
    for j, (axis, count) in enumerate((("gl_r", 52), ("gl_v", 40))):
        label = ("GL-R", "GL-V")[j]
        y = 733 + j * 59
        text(362, y, label, 21)
        for i in range(count):
            l = row["left_" + axis][i] == "1"
            r = row["right_" + axis][i] == "1"
            color = BOTH if l and r else LEFT if l else RIGHT if r else "#32465d"
            x = 453 + i * 16
            draw.rounded_rectangle((x, y - 14, x + 11, y + 14), radius=3, fill=color)
    text(362, 689, "BEAMS   /   RAW INDEX ORDER", 18, MUTED)
    text(1140, 689, "BOTH", 18, BOTH)
    text(1330, 689, "ROS 2    /    ONE-HAND MODE", 18, MUTED)
    multiple = mapper["multiple_hands"] == "True"
    result = "Multiple hands flagged" if multiple else mapper["confirmed"] or "No confirmed cell"
    text(1330, 740, result, 24, "#ff9684" if multiple else TEXT)
    if row["right_palm_occluded_by_glove"] == "1":
        text(1330, 794, "Left glove covers right palm centre", 21, BOTH)
    else:
        text(1330, 794, "Hands breaking beams    " + row["hands_breaking_beams"], 21, MUTED)
    draw.rectangle((0, 855, 1919 * (index + int(row["step"]) / 90) / len(TITLES), 863), fill=RIGHT)
    return canvas


def main():
    with (OUT / "ground_truth.csv").open() as f, (OUT / "mapper.csv").open() as g:
        rows = list(zip(csv.DictReader(f), csv.DictReader(g), strict=True))
    target = OUT / "operator.mp4"
    video = cv2.VideoWriter(str(target), cv2.VideoWriter_fourcc(*"avc1"), 15, (1920, 864))
    if not video.isOpened():
        raise RuntimeError("Use the workstation system Python with an H.264-enabled OpenCV build")
    clean = OUT / "hikvision_only.mp4"
    camera = cv2.VideoWriter(str(clean), cv2.VideoWriter_fourcc(*"avc1"), 15, (960, 540))
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot create {clean}")
        for row, mapper in rows[::2]:
            if row["frame"] != mapper["frame"] or row["trial"] != mapper["trial"]:
                raise ValueError("Ground truth and mapper output are out of sync")
            # Use the original RGB frame before the diagnostic overlays are added.
            source = OUT / "frames" / f"hikvision_{row['frame']}.png"
            frame = cv2.imread(str(source))
            if frame is None or frame.shape != (540, 960, 3):
                raise ValueError(f"Missing or invalid camera frame {source}")
            camera.write(frame)
            image = compose(row, mapper)
            if row["frame"] in ("220", "310", "490"):
                image.save(OUT / ("view_" + row["frame"] + ".png"))
            video.write(cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR))
    finally:
        camera.release()
        video.release()
    print(target, clean)


if __name__ == "__main__":
    main()
