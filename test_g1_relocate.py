from pathlib import Path
import unittest

import numpy as np
from PIL import Image, ImageDraw

if __package__:
    from .g1_offset import SWATCHES
    from .g1_relocate import locate
else:
    from g1_offset import SWATCHES
    from g1_relocate import locate


MEDIA = Path(__file__).resolve().parent / "media"
CENTRES = {"1": (-.025, -.379), "2": (-.025, .379),
           "3": (.005, .294), "4": (.005, -.294)}


def photo(name):
    with Image.open(MEDIA / name) as im:
        return im.convert("RGB")


def shift(image, du, dv):
    return Image.fromarray(np.roll(np.asarray(image), (dv, du), axis=(0, 1)))


class RelocateTests(unittest.TestCase):
    def test_recorded_views(self):
        # The input is the first sample after release from a 4 mm spawn gap.
        # The open-gripper control ends with all four blocks settled in place.
        for name, tolerance in (("g1_input.jpg", .0015), ("end_open.jpg", .0008)):
            frame = photo(name)
            for key, expected in CENTRES.items():
                with self.subTest(file=name, key=key):
                    result = locate(frame, key)
                    self.assertIsInstance(result, list)
                    self.assertTrue(all(type(value) is float for value in result))
                    self.assertLess(np.linalg.norm(np.subtract(result, expected)), tolerance)

    def test_image_translation_both_axes(self):
        frame = photo("end_open.jpg")
        # The pinhole camera spans 1.10 m at a depth of 1.35 m. On the
        # closer top plane a pixel subtends about 1.116 mm. Allow for tilt.
        metres_per_px = 1.10 * 1.315 / (1.35 * 960)
        for du, dv in ((19, -78), (-18, 77)):
            moved = shift(frame, du, dv)
            for key in CENTRES:
                with self.subTest(key=key, du=du, dv=dv):
                    delta = np.subtract(locate(moved, key), locate(frame, key))
                    np.testing.assert_allclose(delta, np.array([-dv, -du]) * metres_per_px,
                                               atol=.00006, rtol=0)

    def test_basket_wrong_side_and_out_of_bounds(self):
        frame = photo("end_open.jpg")
        for other in (photo("end_a.jpg"), frame.transpose(Image.Transpose.FLIP_LEFT_RIGHT),
                      shift(frame, 0, 150), shift(frame, 0, -150), shift(frame, -60, 0)):
            with self.assertRaises(ValueError):
                locate(other, "2")

    def test_missing_duplicate_hole_and_non_square(self):
        frame = photo("end_open.jpg")
        duplicate = frame.copy()
        duplicate.paste(frame.crop((115, 264, 165, 312)), (115, 180))
        hole = frame.copy()
        ImageDraw.Draw(hole).rectangle((135, 282, 145, 292), fill="black")
        rectangle = Image.new("RGB", frame.size)
        ImageDraw.Draw(rectangle).rectangle((112, 273, 167, 302), fill=SWATCHES["2"])
        for other in (Image.new("RGB", frame.size), duplicate, hole, rectangle):
            with self.assertRaises(ValueError):
                locate(other, "2")

    def test_input_contract(self):
        frame = photo("g1_input.jpg")
        for bad in (frame.convert("L"), frame.resize((1280, 720)), np.asarray(frame), None):
            with self.assertRaises(ValueError):
                locate(bad, "2")
        for key in (2, "0", "12", None, []):
            with self.assertRaises(ValueError):
                locate(frame, key)


if __name__ == "__main__":
    unittest.main()
