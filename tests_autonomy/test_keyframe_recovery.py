"""Measured image recovery, ambiguity rejection and covariance regressions."""
from pathlib import Path
import sys
import unittest
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/auv_autonomy'))
from auv_autonomy.geometry import Camera,DOWN_OPTICAL
from auv_autonomy.sonar_vo import SonarVisualOdometry,metric_translation
from auv_autonomy.keyframes import VisualKeyframes


class KeyframeTests(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(2)
        self.camera=Camera(320,240,[250.,0,160.,0,250.,120.,0,0,1.],[])
        self.points=np.array([[x,y,1.] for x in [-.3,0,.3] for y in [-.3,0,.3]])
        rng=np.random.default_rng(35)
        self.image=cv2.GaussianBlur(rng.integers(0,255,(240,320),dtype=np.uint8),(5,5),.8)
        self.moved=cv2.warpAffine(self.image,np.float32([[1,0,-3],[0,1,0]]),(320,240))

    def process(self,vo,image,t):return vo.process(image,self.camera,DOWN_OPTICAL,self.points,t,camera_height=-.6)

    def initialized(self):
        vo=SonarVisualOdometry();self.process(vo,self.image,1.)
        self.process(vo,self.moved,1.1)
        self.assertTrue(vo.keyframes.references)
        return vo

    def test_user_reported_point_697_std_recovers_only_after_two_image_matches(self):
        vo=self.initialized();vo.variance=.6970617875065727**2
        self.process(vo,self.moved,1.6)
        self.assertGreater(np.sqrt(vo.variance),.6)
        self.assertIn('second image',vo.keyframes.reason)
        _,_,valid,_,_,_=self.process(vo,self.moved,2.1)
        self.assertTrue(valid);self.assertIsNotNone(vo.recovery)
        self.assertLess(np.sqrt(vo.variance),.1)
        self.assertGreaterEqual(vo.variance,vo.keyframes.references[0].variance)
        np.testing.assert_allclose(vo.xy,[0.,-3/250],atol=.008)

    def test_good_stationary_tracking_does_not_accumulate_per_frame_uncertainty_forever(self):
        vo=self.initialized()
        for i in range(180):self.process(vo,self.moved,1.2+i*.1)
        self.assertLess(np.sqrt(vo.variance),.11)
        self.assertGreater(vo.variance,.0025)
        self.assertEqual(len(vo.keyframes.references),1)

    def test_unknown_texture_does_not_reduce_covariance(self):
        vo=self.initialized();vo.variance=.49
        unrelated=np.random.default_rng(991).integers(0,255,self.image.shape,dtype=np.uint8)
        self.process(vo,unrelated,1.6);self.process(vo,unrelated,2.1)
        self.assertIsNone(vo.recovery);self.assertGreaterEqual(vo.variance,.49)

    def test_ambiguous_identical_descriptors_are_rejected(self):
        frames=VisualKeyframes()
        pixels=np.array([[x,y] for x in range(30,300,25) for y in range(30,220,25)],float)
        features=(pixels,np.zeros((len(pixels),32),np.uint8))
        frames.save(features,DOWN_OPTICAL,(np.array([0.,0.,1.]),1.),np.zeros(2),.003,1.,-.6)
        result=frames.match(features,self.image.shape,self.camera,DOWN_OPTICAL,
            (np.array([0.,0.,1.]),1.),np.zeros(2),.49,2.,metric_translation,height=-.6)
        self.assertIsNone(result)

    def test_uncertain_reference_cannot_manufacture_a_low_uncertainty_fix(self):
        vo=self.initialized();vo.keyframes.references[0].variance=.5;vo.variance=.55
        self.process(vo,self.moved,1.6);self.process(vo,self.moved,2.1)
        self.assertGreaterEqual(vo.variance,.5)
        self.assertGreater(np.sqrt(vo.variance),.6)

    def test_large_verified_position_correction_emits_a_revision(self):
        vo=self.initialized();vo.xy+=np.array([.2,0.]);vo.variance=.49
        self.process(vo,self.moved,1.6);self.process(vo,self.moved,2.1)
        self.assertEqual(vo.revision,1)
        self.assertGreater(vo.recovery['correction_m'],.15)

    def test_pressure_inconsistent_reference_match_is_rejected(self):
        vo=self.initialized();vo.variance=.49
        for reference in vo.keyframes.references:reference.height=-1.5
        self.process(vo,self.moved,1.6);self.process(vo,self.moved,2.1)
        self.assertIsNone(vo.recovery);self.assertGreaterEqual(vo.variance,.49)

    def test_reference_memory_is_bounded(self):
        frames=VisualKeyframes(maximum=4);features=frames.features(self.image)
        for i in range(10):frames.save(features,DOWN_OPTICAL,(np.array([0.,0.,1.]),1.),np.array([i*.6,0.]),.01,i*1.1)
        self.assertEqual(len(frames.references),4)


if __name__=='__main__':unittest.main()
