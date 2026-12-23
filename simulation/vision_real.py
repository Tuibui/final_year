"""Score the deployed detector on labelled real camera stills, by glove colour.

Reads COCO files and images in place. Prints totals only and writes nothing. These are
single stills, usually with one hand, so they do not measure crossing or occlusion.
"""

import argparse
import json
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from vision_eval import match
from vision_infer import MODEL, nms, to_canvas

COCO = Path.home() / "tao/run6_transfer/cam_run6/test/_annotations.coco.json"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--coco", type=Path, default=COCO)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--threshold", type=float, default=0.30)
    parser.add_argument("--iou", type=float, default=0.5)
    args = parser.parse_args()
    import onnxruntime

    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = 2
    session = onnxruntime.InferenceSession(str(args.model), options, providers=["CPUExecutionProvider"])
    data = json.loads(args.coco.read_text())
    boxes = defaultdict(list)
    for item in data["annotations"]:
        x, y, w, h = item["bbox"]
        boxes[item["image_id"]].append({"box": [x, y, x + w, y + h]})

    def run(entry):
        image = cv2.imread(str(args.coco.parent / entry["file_name"]))
        if image is None:
            return entry, None
        results = {}
        for mode in ("stretch", "pad"):
            canvas, scale = to_canvas(image, mode)
            tensor = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32).transpose(2, 0, 1)[None]
            found = nms(session.run(None, {"rgb": tensor})[0][0], floor=args.threshold)
            found[:, :4] *= scale
            matched, false = match(boxes[entry["id"]], found.tolist(), args.iou)
            results[mode] = (len(boxes[entry["id"]]), len(matched), len(false))
        return entry, results

    totals, missing = defaultdict(lambda: np.zeros(4, int)), 0
    with ThreadPoolExecutor(6) as pool:
        for entry, results in pool.map(run, data["images"]):
            if results is None:
                missing += 1
                continue
            for mode, values in results.items():
                totals[entry["source"], mode] += (1, *values)
    print(f"score >= {args.threshold}, IoU >= {args.iou}, unreadable images {missing}")
    for (source, mode), (images, hands, hits, false) in sorted(totals.items()):
        print(f"{source:12} {mode:8} images {images:4} hands {hands:4} recall {hits / max(hands, 1):6.1%} "
              f"false positives {false}")


if __name__ == "__main__":
    main()
