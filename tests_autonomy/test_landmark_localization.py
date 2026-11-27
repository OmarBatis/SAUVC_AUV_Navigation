"""Object-based localization without floor descriptors or simulator poses."""
from pathlib import Path
import copy
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/auv_autonomy'))
from auv_autonomy.landmark_localization import LandmarkLocalization
from auv_autonomy.models import Target


def gate(stamp=1.,position=(2.,0.,0.),method='gate_structural_keypoints_pnp'):
    return Target('gate',position,np.eye(3)*.04**2,stamp,confidence=.95,height=1.5,
                  normal=[1.,0.,0.],method=method,hits=3)


class LandmarkTests(unittest.TestCase):
    def initialized(self):
        loc=LandmarkLocalization()
        for t in [1.,1.2,1.4]:loc.observe([gate(t)],[0.,0.,-.7],np.eye(3),.1**2,t,.1**2)
        self.assertIn('gate',loc.anchors)
        return loc

    def test_trusted_gate_anchor_is_frozen(self):
        loc=self.initialized();initial=copy.deepcopy(loc.anchors['gate'])
        for t in [2.,2.2,2.4]:loc.observe([gate(t)],[.2,0.,-.7],np.eye(3),.632**2,t,.632**2)
        np.testing.assert_allclose(loc.anchors['gate'].position,initial.position)
        self.assertEqual(loc.anchors['gate'].variance,initial.variance)

    def test_reported_covariance_can_be_constrained_by_repeat_gate_measurements(self):
        loc=self.initialized()
        first=loc.observe([gate(2.)],[.2,0.,-.7],np.eye(3),.632**2,2.,.632**2)
        self.assertIsNone(first)
        result=loc.observe([gate(2.2)],[.2,0.,-.7],np.eye(3),.634**2,2.2,.634**2)
        self.assertIsNotNone(result);np.testing.assert_allclose(result['correction'],[-.2,0.])
        self.assertLess(np.sqrt(result['variance']),.6)
        self.assertGreaterEqual(result['variance'],loc.anchors['gate'].variance)

    def test_high_covariance_cannot_initialize_a_fictitiously_trusted_anchor(self):
        loc=LandmarkLocalization()
        for t in [1.,1.2,1.4,1.6]:self.assertIsNone(loc.observe([gate(t)],[0,0,-.7],np.eye(3),.632**2,t,.632**2))
        self.assertFalse(loc.anchors)

        low_covariance=LandmarkLocalization()
        for t in [1.,1.2,1.4]:low_covariance.observe([gate(t)],[0,0,-.7],np.eye(3),.01,t,.01,allow_initialization=False)
        self.assertFalse(low_covariance.anchors)

    def test_late_gate_initialization_inherits_reported_point_475_uncertainty(self):
        loc=LandmarkLocalization()
        for t in [1.,1.2,1.4]:
            self.assertIsNone(loc.observe([gate(t)],[0,0,-.7],np.eye(3),.475**2,t,.475**2))
        self.assertIn('gate',loc.anchors)
        self.assertGreater(loc.anchors['gate'].variance,.475**2)
        for t in [2.,2.2]:result=loc.observe([gate(t)],[.05,0,-.7],np.eye(3),.634**2,t,.634**2)
        self.assertIsNotNone(result);self.assertLess(np.sqrt(result['variance']),.6)
        self.assertGreater(np.sqrt(result['variance']),.475)

    def test_initialization_rejects_anchor_without_repeat_measurement_budget(self):
        loc=LandmarkLocalization()
        for t in [1.,1.2,1.4]:loc.observe([gate(t,position=(3.,0.,0.))],[0,0,-.7],np.eye(3),.55**2,t,.55**2)
        self.assertFalse(loc.anchors)

    def test_repeated_red_drum_class_is_not_a_localization_anchor(self):
        loc=LandmarkLocalization();drum=Target('red_drum',[2,0,0],np.eye(3)*.01,1.,hits=5,method='known_height_bbox_approx')
        for t in [1.,1.2,1.4]:loc.observe([drum],[0,0,-.7],np.eye(3),.01,t,.01)
        self.assertFalse(loc.anchors)

    def test_duplicate_same_label_detections_are_rejected(self):
        loc=LandmarkLocalization()
        for t in [1.,1.2,1.4]:loc.observe([gate(t),gate(t,position=(2.,1.,0.))],[0,0,-.7],np.eye(3),.01,t,.01)
        self.assertFalse(loc.anchors)

    def test_approximate_gate_bbox_cannot_anchor_pose(self):
        loc=LandmarkLocalization()
        self.assertFalse(loc.quality(gate(method='gate_bbox_approx'),np.eye(3)))

    def test_tilted_gate_plane_is_rejected(self):
        target=gate();target.normal=np.array([.8,0.,.6])
        self.assertFalse(LandmarkLocalization().quality(target,np.eye(3)))

    def test_yaw_uncertainty_is_propagated_into_landmark_measurement(self):
        loc=LandmarkLocalization()
        close=loc.observation_covariance(gate(position=(2.,0.,0.)),np.eye(3))
        distant=loc.observation_covariance(gate(position=(4.,0.,0.)),np.eye(3))
        self.assertGreater(distant[1,1],close[1,1]*3)
        self.assertFalse(loc.quality(gate(position=(4.,0.,0.)),np.eye(3)))

    def test_large_inconsistent_innovation_is_not_applied(self):
        loc=self.initialized()
        for t in [2.,2.2]:self.assertIsNone(loc.observe([gate(t)],[20,0,-.7],np.eye(3),.4,t,.4))

    def test_conflicting_landmark_height_is_rejected(self):
        loc=self.initialized()
        for t in [2.,2.2]:self.assertIsNone(loc.observe([gate(t,position=(2.,0.,1.))],[0,0,-.7],np.eye(3),.4,t,.4))

    def test_single_unstable_correction_does_not_restore_confidence(self):
        loc=self.initialized()
        self.assertIsNone(loc.observe([gate(2.)],[.2,0,-.7],np.eye(3),.4,2.,.4))
        self.assertIsNone(loc.observe([gate(2.2)],[.5,0,-.7],np.eye(3),.4,2.2,.4))


if __name__=='__main__':unittest.main()
