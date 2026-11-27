import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
import cv2
import numpy as np
import torch
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/object_detection_auv"))
from object_detection.colour import ColourClassifier,TemporalColours,ColourResult,navigation_label
from object_detection.pipeline import ShapeColourPipeline
from object_detection.shape_model import ThreeShapeModel,shape_groups


def bgr(h,s=240,v=230):
    return cv2.cvtColor(np.uint8([[[h,s,v]]]),cv2.COLOR_HSV2BGR)[0,0]


def scene(h,shape="Flare",s=240,v=230):
    image = np.full((160,160,3),bgr(90,180,110),np.uint8)
    image[30:130,50:110] = bgr(h,s,v)
    return image,[50,30,110,130],shape


class ColourTests(unittest.TestCase):
    def setUp(self):
        self.classifier = ColourClassifier()

    def test_all_flare_colours(self):
        for colour,hue in [("red",0),("red",178),("orange",17),("yellow",31),("blue",115)]:
            image,box,shape = scene(hue)
            with self.subTest(colour=colour,hue=hue):
                self.assertEqual(self.classifier.classify(image,box,shape).colour,colour)

    def test_drum_colours(self):
        for colour,hue in [("red",1),("blue",112)]:
            image,box,shape = scene(hue,"Drum")
            self.assertEqual(self.classifier.classify(image,box,shape).colour,colour)

    def test_blue_water_is_not_object_evidence(self):
        image = np.full((160,160,3),bgr(115,180,150),np.uint8)
        result = self.classifier.classify(image,[50,30,110,130],"Flare")
        self.assertEqual(result.colour,"unknown")

    def test_thin_red_flare_surrounded_by_water(self):
        image = np.full((160,160,3),bgr(110,170,100),np.uint8)
        image[30:130,77:83] = bgr(0)
        result = self.classifier.classify(image,[50,25,110,135],"Flare")
        self.assertEqual(result.colour,"red")

    def test_two_pixel_rod_in_front_of_a_lane_line_keeps_its_colour(self):
        # Rendered pool: saturated blue floor with a brightness gradient and a dark-blue
        # lane line running behind a 2 px yellow rod. The lane line must not vote blue.
        image = np.zeros((200,200,3),np.uint8)
        for x in range(200):
            image[:,x] = bgr(100,252,90+x//8)
        image[:,88:112] = bgr(108,252,70)                    # lane line behind the rod
        thin = ColourClassifier({"thin_flare_evidence": True})        # as configured by the advanced stack
        for colour,hue in [("yellow",28),("red",0),("blue",118)]:
            scene_ = image.copy()
            scene_[40:180,99:101] = bgr(hue,205,170)
            with self.subTest(colour=colour):
                self.assertEqual(thin.classify(scene_,[90,35,110,185],"Flare").colour,colour)
        # The original mode keeps its previous behaviour (option off by default).
        self.assertEqual(self.classifier.config["thin_flare_evidence"], False)

    def test_single_warm_pixel_does_not_override_blue(self):
        image,box,shape = scene(115)
        image[70,80] = bgr(0)
        result = self.classifier.classify(image,box,shape)
        self.assertEqual(result.colour,"blue")

    def test_highlights_do_not_supply_hue_evidence(self):
        image,box,shape = scene(17)
        image[40:60,65:95] = [255,255,255]
        result = self.classifier.classify(image,box,shape)
        self.assertEqual(result.colour,"orange")

    def test_dark_and_achromatic_targets_are_unknown(self):
        for sat,value in [(240,10),(0,230)]:
            image,box,shape = scene(31,s=sat,v=value)
            self.assertEqual(self.classifier.classify(image,box,shape).colour,"unknown")

    def test_red_orange_mixture_is_unknown(self):
        image,box,shape = scene(0)
        image[80:130,50:110] = bgr(17)
        self.assertEqual(self.classifier.classify(image,box,shape).colour,"unknown")

    def test_hue_boundary_is_unknown(self):
        image,box,shape = scene(10)
        self.assertEqual(self.classifier.classify(image,box,shape).colour,"unknown")

    def test_gate_has_multiple_marking_colours(self):
        image,box,_ = scene(0)
        image[30:130,80:110] = bgr(60)
        self.assertEqual(self.classifier.classify(image,box,"Gate").colour,"multicolour")

    def test_unsupported_green_flare_is_unknown(self):
        image,box,shape = scene(60)
        self.assertEqual(self.classifier.classify(image,box,shape).colour,"unknown")
        self.assertIsNone(navigation_label("Flare","unknown"))
        self.assertEqual(navigation_label("Flare","orange"),"orange_flare")


class TemporalColourTests(unittest.TestCase):
    def test_duplicate_stamp_does_not_confirm_a_colour(self):
        tracker = TemporalColours(stable_frames=2, max_age=1.4)
        box = [[20., 30., 40., 130.]]
        red = [ColourResult(colour='red')]
        self.assertFalse(tracker.update(['Flare'], box, red, 1.)[0].stable)
        self.assertFalse(tracker.update(['Flare'], box, red, 1.)[0].stable)
        self.assertTrue(tracker.update(['Flare'], box, red, 2.)[0].stable)

    def test_stability_and_colour_conflict(self):
        temporal = TemporalColours()
        args = (["Flare"],[[20,10,30,100]])
        first = temporal.update(*args,[ColourResult("red",.9)],1.)
        second = temporal.update(*args,[ColourResult("red",.9)],1.1)
        changed = temporal.update(*args,[ColourResult("orange",.9)],1.2)
        self.assertEqual(first[0].colour,"unknown")
        self.assertEqual(second[0].colour,"red")
        self.assertEqual(changed[0].colour,"unknown")

    def test_unknown_does_not_reuse_a_latched_colour(self):
        temporal = TemporalColours(stable_frames=1)
        temporal.update(["Drum"],[[10,10,80,80]],[ColourResult("blue",.9)],1)
        result = temporal.update(["Drum"],[[10,10,80,80]],[ColourResult()],1.1)
        self.assertEqual(result[0].colour,"unknown")

    def test_matching_soft_rejection_keeps_recent_colour_for_display_only(self):
        temporal = TemporalColours(max_age=2.4, bridge_uncertain=True)
        args = (["Flare"], [[20, 10, 30, 100]])
        orange = ColourResult(colour="orange")
        soft = ColourResult(reason="flare too small for a reliable colour", fractions={"orange": .95})
        temporal.update(*args, [orange], 1.)
        self.assertTrue(temporal.update(*args, [orange], 2.)[0].stable)
        recent = temporal.update(*args, [soft], 3.)[0]
        self.assertEqual((recent.colour, recent.recent_colour), ("unknown", "orange"))
        self.assertIsNone(navigation_label("Flare", recent.colour))
        self.assertTrue(temporal.update(*args, [orange], 4.)[0].stable)
        temporal.update(*args, [soft], 5.)
        expired = temporal.update(*args, [soft], 6.)[0]
        self.assertEqual((expired.colour, expired.recent_colour), ("unknown", ""))

    def test_new_evidence_can_confirm_after_one_soft_frame(self):
        temporal = TemporalColours(max_age=2.4, bridge_uncertain=True)
        args = (["Drum"], [[20, 30, 40, 45]])
        red = ColourResult(colour="red")
        soft = ColourResult(reason="ambiguous between colours", fractions={"red": .8, "blue": .2})
        other = ColourResult(reason=soft.reason, fractions={"blue": .8, "red": .2})
        temporal.update(*args, [red], 1.)
        pending = temporal.update(*args, [soft], 2.)[0]
        self.assertEqual((pending.colour, pending.recent_colour), ("unknown", ""))
        self.assertTrue(temporal.update(*args, [red], 3.)[0].stable)
        contradicted = temporal.update(*args, [other], 4.)[0]
        self.assertEqual((contradicted.colour, contradicted.recent_colour), ("unknown", ""))
        self.assertFalse(temporal.update(*args, [red], 5.)[0].stable)

    def test_same_shape_instances_keep_separate_colours(self):
        temporal = TemporalColours()
        shapes = ["Flare","Flare"]
        boxes = [[10,10,20,100],[80,10,90,100]]
        temporal.update(shapes,boxes,[ColourResult("red",.9),ColourResult("blue",.9)],1)
        result = temporal.update(shapes,boxes[::-1],[ColourResult("blue",.9),ColourResult("red",.9)],1.1)
        self.assertEqual([r.colour for r in result],["blue","red"])
        self.assertNotEqual(result[0].track_id,result[1].track_id)

    def test_expired_track_requires_new_evidence(self):
        temporal = TemporalColours()
        for t in [1,1.1]:
            temporal.update(["Flare"],[[10,10,20,100]],[ColourResult("blue",.9)],t)
        result = temporal.update(["Flare"],[[10,10,20,100]],[ColourResult("blue",.9)],3)
        self.assertEqual(result[0].colour,"unknown")


class BlueFlareRecoveryTests(unittest.TestCase):
    def test_low_score_box_needs_two_distinct_blue_observations(self):
        pipeline = ShapeColourPipeline.__new__(ShapeColourPipeline)
        pipeline.temporal = {}
        pipeline.confidence = .30
        image, box, shape = scene(115)
        proposal = {'shape': shape, 'bbox': box, 'confidence': .10}
        pipeline._detect = lambda _, confidence: [] if confidence >= .3 else [proposal.copy()]
        pipeline.classifier = SimpleNamespace(
            config={'recover_blue_flares': True, 'stable_frames': 1, 'track_max_age': 1.4},
            water_model=object(),
            classify=lambda image, bbox, shape: ColourResult(colour='blue'))
        self.assertEqual(pipeline.process(image, 'back', 1.), [])
        self.assertEqual(pipeline.process(image, 'back', 1.), [])
        result = pipeline.process(image, 'back', 2.)
        self.assertEqual([record['navigation_label'] for record in result], ['blue_flare'])
        pipeline.classifier.classify = lambda *args: ColourResult(colour='red')
        self.assertEqual(pipeline.process(image, 'back', 3.), [])


class GroupingTests(unittest.TestCase):
    def test_score_groups_follow_names_not_numeric_order(self):
        groups = shape_groups({0:"yellow_flare",1:"red_flare",2:"red_drum",3:"orange_flare",
                               4:"gate",5:"blue_flare",6:"blue_drum"})
        self.assertEqual(groups,{"Flare":[0,1,3,5],"Gate":[4],"Drum":[2,6]})

    def test_class_merge_preserves_boxes_and_uses_maximum(self):
        class Fixed(torch.nn.Module):
            def forward(self,x):
                return torch.tensor([[[1.],[2.],[3.],[4.],[.1],[.9],[.2],[.8],[.4],[.3],[.6]]])
        groups = {"Flare":[0,1,3,5],"Gate":[4],"Drum":[2,6]}
        actual = ThreeShapeModel(Fixed(),groups)(torch.zeros(1,3,1,1))
        np.testing.assert_allclose(actual.numpy().ravel(),[1,2,3,4,.9,.4,.6],atol=1e-6)

    def test_exported_model_has_three_output_scores(self):
        path = ROOT/"src/object_detection_auv/object_detection/models3/shape3_from_best4.torchscript"
        extra = {"config.txt":""}
        model = torch.jit.load(str(path),_extra_files=extra).eval()
        metadata = json.loads(extra["config.txt"])
        self.assertEqual(list(metadata["names"].values()),["Flare","Gate","Drum"])
        torch.set_num_threads(2)
        with torch.inference_mode():
            actual = model(torch.zeros(1,3,640,640))
        self.assertEqual(tuple(actual.shape),(1,7,8400))


