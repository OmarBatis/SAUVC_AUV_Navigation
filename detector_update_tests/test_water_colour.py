"""Colour after YOLO, method water_contrast (object_detection.colour.WaterColourModel)."""
import json
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/object_detection_auv"))
from object_detection.colour import ColourClassifier, water_evidence, srgb_to_linear, default_water_model_path

VIEWS = Path(__file__).resolve().parent / "data/colour_views"


def linear_to_srgb_u8(lin):
    lin = np.clip(lin, 0., 1.)
    srgb = np.where(lin <= .0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - .055)
    return np.clip(srgb * 255. + .5, 0, 255).astype(np.uint8)


def underwater_rod(paint_rgb, coverage, distance, size=(120, 200), columns=None):
    """Thin rod (fraction `coverage` of one pixel column) in pool water, linear image model:
    pixel = coverage * (paint * light * t + veil * (1 - t)) + (1 - coverage) * veil.
    `columns` {column: coverage} paints several columns instead (a wide flare)."""
    h, w = size
    beta, veil, light = np.array([.23, .065, .043]), np.array([.012, .065, .09]), .8
    t = np.exp(-beta * distance)
    water = np.broadcast_to(veil, (h, w, 3)).copy()
    rod = np.asarray(paint_rgb) * light * t + veil * (1 - t)
    for column, cover in (columns or {w // 2: coverage}).items():
        water[:, column] = cover * rod + (1 - cover) * veil
    gain = .18 / veil.mean()                                    # auto exposure on the water
    return linear_to_srgb_u8(water * gain)[:, :, ::-1].copy()   # BGR


class WaterEvidenceTests(unittest.TestCase):
    """Physics of the features: signs that separate the paints whatever the gains."""

    def test_sub_pixel_rods_keep_the_sign_of_their_colour_against_the_water(self):
        box = [90, 10, 110, 110]
        cases = {"red": ([.35, .02, .012], -1), "yellow": ([.49, .35, .007], 1), "blue": ([.003, .02, .40], 0)}
        for name, (paint, green_sign) in cases.items():
            for coverage, distance in ((1., 2.), (.4, 4.)):
                with self.subTest(colour=name, coverage=coverage, distance=distance):
                    ev = water_evidence(underwater_rod(paint, coverage, distance), box, "Flare")
                    self.assertFalse(ev["weak"])
                    lrb_g, qg, qb = ev["x"][1], ev["x"][2], ev["x"][4]
                    if name == "blue":
                        self.assertGreater(qb, 1.)                  # brighter than the water in blue
                    else:
                        self.assertLess(qb, -1.)                    # darker than the water in blue
                        self.assertEqual(np.sign(qg), green_sign)   # red darker / yellow brighter in green

    def test_plain_water_is_not_an_object(self):
        image = underwater_rod([.35, .02, .012], 0., 2.)
        self.assertTrue(water_evidence(image, [90, 10, 110, 110], "Flare")["weak"])

    def test_box_at_the_image_edge_gives_no_colour(self):
        # Water on one side only and a possibly cut-off object: yellow rods at the edge looked
        # like the orange flare in the development views.
        image = underwater_rod([.49, .35, .007], 1., 2., columns={3: 1.})
        ev = water_evidence(image, [0, 10, 8, 110], "Flare")
        self.assertTrue(ev["weak"])
        self.assertEqual(ev["reason"], "flare at the image edge")
        self.assertFalse(water_evidence(underwater_rod([.49, .35, .007], 1., 2.), [90, 10, 110, 110], "Flare")["weak"])

    def test_padded_box_near_edge_uses_the_visible_side_if_the_shaft_is_clear(self):
        sleeve = {c: 1. for c in range(6, 13)}
        image = underwater_rod([.55, .16, .01], 1., 4., columns=sleeve)
        evidence = water_evidence(image, [0, 10, 17, 110], "Flare")
        self.assertFalse(evidence["weak"])
        self.assertTrue(evidence["one_side"])

    def test_a_darker_seam_does_not_shrink_a_wide_flare_to_a_rod(self):
        orange = [.55, .16, .01]
        sleeve = {c: 1. for c in range(96, 104)}
        sleeve[100] = 0.                                            # seam: one column shows the water
        wide = water_evidence(underwater_rod(orange, 1., 4., columns=sleeve), [90, 10, 110, 110], "Flare")
        rod = water_evidence(underwater_rod(orange, 1., 4.), [90, 10, 110, 110], "Flare")
        self.assertAlmostEqual(np.exp(wide["x"][8]) * 100, 8., delta=.5)   # width / box height
        self.assertAlmostEqual(np.exp(rod["x"][8]) * 100, 1., delta=.5)

    def test_linearisation_round_trip(self):
        values = np.arange(256, dtype=np.uint8)
        self.assertTrue(np.array_equal(linear_to_srgb_u8(srgb_to_linear(values)), values))


class WaterColourModelTests(unittest.TestCase):
    """The shipped models (fitted on simulator views of layouts 101-104) on views of the held-out
    layouts 201-203 (water: colour_model.json; the bare render of water:=clear:
    colour_model_no_water.json, as simulation.launch.py selects them)."""

    @classmethod
    def setUpClass(cls):
        cls.classifier = ColourClassifier({"method": "water_contrast"})
        cls.no_water = ColourClassifier({"method": "water_contrast", "model_path": str(
            default_water_model_path().parent / "colour_model_no_water.json")})
        cls.views = json.loads((VIEWS / "index.json").read_text())

    def test_shipped_models_exist_and_original_default_is_unchanged(self):
        self.assertTrue(default_water_model_path().exists())
        self.assertTrue((default_water_model_path().parent / "colour_model_no_water.json").exists())
        self.assertEqual(ColourClassifier().config["method"], "hue_ranges")
        self.assertIsNone(ColourClassifier().water_model)

    @staticmethod
    def frame_of(view):
        """The stored crop pasted back where it was in the camera frame (the classifier reads the
        box, the water beside it and the frame height)."""
        crop = cv2.imread(str(VIEWS / view["image"]))
        width, height = view["frame_size"]
        x, y = view["offset"]
        frame = np.zeros((height, width, 3), np.uint8)
        frame[y:y + crop.shape[0], x:x + crop.shape[1]] = crop
        return frame

    def classify(self, view):
        classifier = self.no_water if view["water"] == "clear" else self.classifier
        return classifier.classify(self.frame_of(view), view["bbox"], view["shape"])

    def test_held_out_task_objects_never_get_a_wrong_colour(self):
        objects = [v for v in self.views if v["truth"] != "background"]
        right = 0
        for view in objects:
            result = self.classify(view)
            truth = view["truth"].split("_")[0]
            with self.subTest(view=view["image"], source=view["source"]):
                self.assertIn(result.colour, (truth, "unknown"), result.reason)
            right += result.colour == truth
        self.assertGreaterEqual(right, int(.6 * len(objects)))

    def test_boxes_on_no_task_object_get_no_colour(self):
        # YOLO boxes on walls, lane lines, mats, a gate post seen up close ... Not every such box
        # is rejected in the held-out views (3 of 152 got a colour, docs/VALIDATION.md 4.4); these
        # fixtures all must be.
        coloured = [(v["image"], v["source"], self.classify(v).colour) for v in self.views
                    if v["truth"] == "background" and self.classify(v).colour != "unknown"]
        self.assertEqual(coloured, [])

    def test_a_gate_post_seen_up_close_is_not_a_task_flare(self):
        # s203_0127: the green/black gate post 1 m away, boxed as a "Flare" by YOLO; without the
        # black-band rule it was read "orange".
        view = next(v for v in self.views if v["source"].startswith("s203_0127.png"))
        result = self.classify(view)
        self.assertEqual(result.colour, "unknown")
        self.assertIn("black bands", result.reason)

    def test_alternating_dark_bands_mark_the_proposal_as_structure(self):
        image = underwater_rod([.35, .02, .012], 1., 2., columns={c: 1. for c in range(96, 104)})
        image[32:43, 96:104] = 24
        image[70:81, 96:104] = 24
        result = self.classifier.classify(image, [90, 10, 110, 110], "Flare")
        self.assertTrue(result.structure)
        self.assertEqual(result.colour, "unknown")

    def test_small_orange_flare_needs_a_resolved_sleeve(self):
        box = [194, 125, 206, 158]  # 33 px, below the normal 36 px cutoff
        paint = [.55, .16, .01]
        size = (300, 400)
        sleeve = underwater_rod(paint, 1., 8., size=size, columns={c: 1 for c in range(199, 202)})
        narrow = underwater_rod(paint, 1., 8., size=size)
        result = self.classifier.classify(sleeve, box, "Flare")
        self.assertEqual((result.colour, result.reason), ("orange", "resolved orange sleeve"))
        self.assertEqual(self.classifier.classify(narrow, box, "Flare").colour, "unknown")

    def test_unknown_reasons_are_explicit(self):
        result = self.classifier.classify(np.zeros((40, 40, 3), np.uint8), [10, 5, 30, 35], "Flare")
        self.assertEqual(result.colour, "unknown")
        self.assertTrue(result.reason)


class CheckColourModelScriptTests(unittest.TestCase):
    """scripts/check_colour_model.py: the held-out check a team runs on its own pool clips."""

    def test_right_unknown_and_wrong_are_counted_per_true_label(self):
        sys.path.insert(0, str(ROOT / "scripts"))
        import check_colour_model
        from object_detection.colour import ColourResult
        answers = iter(["yellow", "unknown", "orange", "unknown", "red"])
        classify = lambda image, bbox, shape: ColourResult(colour=next(answers), reason="test")
        samples = [{"image": "a", "bbox": [0, 0, 1, 1], "shape": "Flare", "label": label}
                   for label in ("yellow", "yellow", "yellow", "background", "background")]
        table = check_colour_model.tally(samples, classify, lambda path: np.zeros((4, 4, 3), np.uint8))
        self.assertEqual((table["yellow"]["right"], table["yellow"]["unknown"], table["yellow"]["wrong"]), (1, 1, 1))
        self.assertEqual(dict(table["yellow"]["wrong_as"]), {"orange": 1})
        self.assertEqual((table["background"]["right"], table["background"]["wrong"]), (1, 1))


if __name__ == "__main__":
    unittest.main()
