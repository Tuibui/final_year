"""Checks for the offline vision evaluation. Fixtures here are not inference results."""

import unittest

import cv2
import numpy as np
from vision_eval import VISION, in_roi, load_labels, match, score
from vision_infer import DATA, images, iou, nms, to_canvas
from vision_labels import HEIGHT, WIDTH, box, owner


def hand(side, corners, **extra):
    return {"frame": 0, "trial": "fixture", "step": 0, "side": side, "in_beams": 1, "visible_px": 900,
            "in_image_px": 900, "full_px": 900, "shown": 1.0, "box": corners, **extra}


LEFT, RIGHT = [100, 100, 130, 130], [300, 100, 330, 130]


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.labels = {0: [hand("left", LEFT), hand("right", RIGHT)]}

    def run_score(self, boxes, status="ok"):
        return score(self.labels, {0: {"frame": 0, "status": status, "boxes": boxes}})

    def test_perfect_and_duplicate(self):
        hands, frames, _ = self.run_score([[*LEFT, .9], [*RIGHT, .8], [*LEFT, .7]])
        self.assertTrue(all(h["hit"] for h in hands))
        self.assertEqual(frames[0]["false"], 1)
        self.assertEqual((frames[0]["expected"], frames[0]["counted"]), (2, 3))

    def test_unknown_is_not_zero_hands(self):
        hands, frames, unknown = self.run_score([], "invalid")
        self.assertEqual((hands, frames, unknown), ([], [], [0]))
        self.assertEqual(score(self.labels, {})[2], [0])
        hands, frames, unknown = self.run_score([])
        self.assertEqual([h["hit"] for h in hands], [False, False])
        self.assertEqual(unknown, [])

    def test_threshold_and_tiny_hand(self):
        self.assertFalse(self.run_score([[*LEFT, .29]])[0][0]["hit"])
        self.labels[0][1]["visible_px"] = 10
        hands, frames, _ = self.run_score([[*LEFT, .9], [*RIGHT, .9]])
        self.assertEqual((len(hands), frames[0]["false"]), (1, 0))

    def test_match_is_one_to_one(self):
        matched, false = match(self.labels[0], [[*LEFT, .5], [*LEFT, .9]], .5)
        self.assertEqual((matched, false), ({0: 1}, [0]))
        self.assertEqual(match(self.labels[0], [], .5), ({}, []))

    def test_roi_boundary_is_outside(self):
        self.assertTrue(in_roi([0, 260, 10, 279]))
        self.assertFalse(in_roi([0, 260, 10, 280]))


class GeometryTests(unittest.TestCase):
    def test_iou_and_nms(self):
        self.assertAlmostEqual(iou([0, 0, 10, 10], [5, 0, 15, 10])[0, 0], 1 / 3)
        rows = np.array([[0, 0, 10, 10, .9], [0, 0, 10, 9, .8], [50, 50, 60, 60, .7],
                         [0, 0, 0, 5, .9], [0, 0, 10, 10, np.nan], [0, 0, 9, 9, .01]])
        np.testing.assert_allclose(nms(rows)[:, 4], [.9, .7])

    def test_canvas_round_trip(self):
        image = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        image[270:360, 480:720] = 255
        for mode in ("stretch", "pad"):
            canvas, scale = to_canvas(image, mode)
            self.assertEqual(canvas.shape, (480, 640, 3))
            np.testing.assert_allclose(np.array(box(canvas[:, :, 0] > 127)) * scale, [480, 270, 720, 360], atol=2)

    def test_prim_owner(self):
        root = "/World/Operator/"
        self.assertEqual([owner(root + p) for p in (
            "Left/Glove/Palm", "Right/Glove/Index", "Left/Glove/Wrist", "Right/Lower/Cuff", "Right/Lower/Sleeve")],
            [1, 2, 3, 4, 0])


@unittest.skipUnless((VISION / "labels.csv").exists(), "Render labels first")
class RenderedDataTests(unittest.TestCase):
    def test_labels(self):
        labels, whole = load_labels(), load_labels(extent="whole")
        self.assertEqual(sorted(labels), list(range(0, 630, 2)))
        checks = [float(h["projection_iou"]) for f in whole.values() for h in f if h["projection_iou"]]
        self.assertEqual(len(checks), 42)
        self.assertGreater(min(checks), .93)
        for frame in labels.values():
            self.assertEqual([h["side"] for h in frame], ["left", "right"])
        # The left glove hides the right hand here, but not in the crossed trial.
        self.assertLess(labels[490][1]["shown"], .05)
        self.assertGreater(labels[310][1]["shown"], .2)

    def test_video_matches_even_frames(self):
        stills = {f: cv2.resize(cv2.imread(str(DATA / "frames" / f"hikvision_{f}.png")), (240, 135)).astype(int)
                  for f in range(0, 630, 2)}
        for frame, image in images("mp4"):
            if frame % 90 not in (24, 26, 28, 60, 64):
                continue  # compare only while a hand is moving
            small = cv2.resize(image, (240, 135)).astype(int)
            errors = {d: np.abs(small - stills[frame + d]).mean() for d in (-2, 0, 2)}
            self.assertEqual(min(errors, key=errors.get), 0, (frame, errors))


if __name__ == "__main__":
    unittest.main()
