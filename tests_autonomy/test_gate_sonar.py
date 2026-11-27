"""Gate post association at the simulator's actual two-degree scan spacing."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/auv_autonomy'))
from auv_autonomy.gate_sonar import match_gate_posts,GATE_SPAN
from auv_autonomy.scenario import horizontal_scan
from auv_autonomy.geometry import yaw_matrix
from auv_autonomy.tracking import TargetTracker
from auv_autonomy.models import Target


class GateSonarTests(unittest.TestCase):
    def scan(self,distance,yaw=0.,lateral=0.,seed=3):
        layout={'props':[{'kind':'gate','x':6.,'y':0.,'z':-1.4,'yaw':0.}]}
        angles=np.linspace(-np.pi,np.pi,181);rotation=yaw_matrix(yaw)
        position=np.array([6.-distance,lateral,-.7])
        ranges=horizontal_scan(position,rotation,layout,angles,rng=np.random.default_rng(seed))
        center=(rotation.T@(np.array([6.,0.,-.7])-position))[:2]
        normal=rotation.T@np.array([1.,0.,0.])
        return angles,ranges,center,normal

    def test_measures_posts_before_inside_and_after_gate(self):
        for distance in [2.4,1.4,1.,.6,.2,0.,-.2,-.6,-1.,-1.3]:
            with self.subTest(distance=distance):
                a,r,center,normal=self.scan(distance)
                measured,direction,cov=match_gate_posts(a,r,center+[.08,.02],normal)
                self.assertLess(np.linalg.norm(measured-center),.06)
                self.assertGreater(direction@normal[:2],.99)
                self.assertGreater(np.linalg.eigvalsh(cov).min(),0.)

    def test_sparse_beams_must_not_invent_unseen_posts(self):
        # Remove the returns of one post (e.g. a beam/occlusion gap): the prediction must
        # not stand in for the missing measurement.
        a,r,c,n=self.scan(1.8)
        post=c-GATE_SPAN/2*np.array([-n[1],n[0]])
        bearing=np.arctan2(post[1],post[0])
        r=r.copy();r[np.abs(np.angle(np.exp(1j*(a-bearing))))<np.radians(5.)]=6.
        with self.assertRaises(ValueError):match_gate_posts(a,r,c,n)
        with self.assertRaises(ValueError):match_gate_posts(a,np.full_like(r,6.),c,n)

    def test_beam_width_detects_thin_posts_between_beam_centres(self):
        # 4.2 cm posts at 1.8 m subtend ~1.3 deg; 2 deg beams still return them.
        a,r,c,n=self.scan(1.8)
        measured,direction,cov=match_gate_posts(a,r,c,n)
        self.assertLess(np.linalg.norm(measured-c),.08)

    def test_single_post_cannot_define_a_gate(self):
        a,r,c,n=self.scan(.6);r[a<0]=6.
        with self.assertRaises(ValueError):match_gate_posts(a,r,c,n)

    def test_wrong_span_and_wrong_orientation_are_rejected(self):
        a,r,c,n=self.scan(.6)
        with self.assertRaises(ValueError):match_gate_posts(a,r,c,n,span=GATE_SPAN+.25)
        with self.assertRaises(ValueError):match_gate_posts(a,r,c,[0.,1.])

    def test_prediction_only_associates_and_cannot_supply_measurement(self):
        a,r,c,n=self.scan(.6)
        first=match_gate_posts(a,r,c,n)[0]
        second=match_gate_posts(a,r,c+[.15,.06],n)[0]
        np.testing.assert_allclose(first,second)

    def test_wall_returns_are_not_post_pairs(self):
        a=np.linspace(-np.pi,np.pi,181)
        r=np.full_like(a,6.);mask=np.abs(a)<.8;r[mask]=1./np.cos(a[mask])
        with self.assertRaises(ValueError):match_gate_posts(a,r,[1.,0.],[1.,0.])

    def test_approximate_and_late_boxes_cannot_corrupt_a_measured_gate(self):
        tracker=TargetTracker();precise=Target('gate',[4.,0.,-.7],np.eye(3)*.01,2.,
            normal=[1.,0.,0.],method='gate_sonar_posts')
        original=tracker.update([precise],2.)[0]
        approx=Target('gate',[4.3,.2,-.7],np.eye(3)*.1,3.,method='gate_bbox_approx')
        result=tracker.update([approx],3.)[0]
        np.testing.assert_allclose(result.position,original.position)
        self.assertEqual(result.stamp,2.);self.assertEqual(result.method,'gate_sonar_posts')
        late=Target('gate',[4.2,0.,-.7],np.eye(3)*.01,1.,normal=[1.,0.,0.])
        result=tracker.update([late],3.)[0]
        np.testing.assert_allclose(result.position,original.position);self.assertEqual(len(tracker.tracks),1)


if __name__=='__main__':unittest.main()
