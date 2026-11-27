"""Route following, acceleration bound, clock freshness and VO coasting regressions."""
from pathlib import Path
import math
import sys
import unittest
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/auv_autonomy'))
from auv_autonomy.guidance import RouteFollower,ramp_vector
from auv_autonomy.mapping import OccupancyMap
from auv_autonomy.models import Target,Obstacle
from auv_autonomy.planning import rect_trajectory_clearance,semantic_obstacles,choose_omni_velocity
from auv_autonomy.sonar_vo import SonarVisualOdometry
from auv_autonomy.geometry import Camera,yaw_matrix
from auv_autonomy.timing import is_fresh


class GuidanceTests(unittest.TestCase):
    def test_clock_lead_tolerance_does_not_accept_stale_or_bad_clock_data(self):
        self.assertTrue(is_fresh(5.599999999,5.6,.35))
        # A sensor stamp slightly ahead of the receiving node's /clock is fresh
        # (clock transport delay); a large lead is a clock fault.
        self.assertTrue(is_fresh(5.,5.1,.35))
        self.assertFalse(is_fresh(5.,5.4,.35))
        self.assertFalse(is_fresh(5.5,5.,.35))
        self.assertFalse(is_fresh(5.,float('nan'),.35))

    def test_stale_route_start_does_not_reverse_the_robot(self):
        follower=RouteFollower();follower.reset([[0,0],[1,0],[2,0],[3,0],[4,0]])
        waypoint=follower.waypoint([2.3,0],.65)
        self.assertGreater(waypoint[0],2.8)
        progress=follower.progress
        follower.waypoint([2.26,.02],.65)
        self.assertGreaterEqual(follower.progress,progress)

    def test_lookahead_never_shortcuts_an_occupied_corner(self):
        grid=OccupancyMap((-2,6,-2,6),.2);blocked=np.zeros_like(grid.observed)
        blocked[grid.cell([1.,0.])]=True
        follower=RouteFollower();follower.reset([[0,0],[0,1.5],[2,1.5],[3,1.5]])
        point=follower.waypoint([0,0],2.7,grid,blocked)
        self.assertIsNotNone(point)
        cells=[grid.cell(p) for p in np.linspace([0,0],point,100)]
        self.assertTrue(all(not blocked[c] for c in cells))

    def test_omni_planner_translates_sideways_without_turning_first(self):
        # Omnidirectional vehicle: a lateral goal is reached by sway, not stop-turn-surge.
        v,w,clear,_=choose_omni_velocity(np.array([0.,.3]),np.zeros(2),0.,[],.30,.20,.12,.35,.25,.45)
        self.assertTrue(clear);self.assertGreater(v[1],.25);self.assertAlmostEqual(w,0.)

    def test_vector_acceleration_matches_braking_bound(self):
        velocity=ramp_vector([.3,.3],[0,0],.25,.1)
        self.assertAlmostEqual(np.linalg.norm(velocity-[.3,.3]),.025)

    def test_braking_rollout_footprint_rotates_with_yaw_rate(self):
        # A long thin hull clears a side obstacle when straight but not after rotating.
        centres=[np.array([.0,.45])];radii=[.02]
        straight=rect_trajectory_clearance([[0.,0.]],[0.],[0.,0.],centres,radii,.42,.32,.25,0.)[0][0]
        turning=rect_trajectory_clearance([[0.,0.]],[1.2],[0.,0.],centres,radii,.42,.32,.25,0.)[0][0]
        self.assertGreater(straight,0.);self.assertLess(turning,straight)

    def test_gate_range_uncertainty_does_not_close_the_clear_width(self):
        gate=Target('gate',[.8,0,-.65],np.diag([.5**2,.04**2,.04**2]),1.,height=1.5,normal=[1,0,0])
        posts=semantic_obstacles([gate],np.array([0.,0.,-.65]),np.eye(3),1.,-.88,-.50)
        self.assertEqual(len(posts),2);self.assertLess(max(p.radius for p in posts),.14)
        v,_,safe,_=choose_omni_velocity(np.array([.25,0.]),np.array([.2,0.]),0.,posts,.30,.20,.12,.35,.25,.45)
        self.assertTrue(safe);self.assertGreater(v[0],.1)

    def test_escape_from_uncertainty_inflated_wall_prior(self):
        wall=[Obstacle(np.array([-.65,y]),.05+.30,0,'pool_wall_prior') for y in np.linspace(-1.5,1.5,7)]
        v,_,safe,report=choose_omni_velocity(np.array([-.2,0.]),np.zeros(2),0.,wall,.30,.20,.12,.35,.25,.45)
        self.assertTrue(safe);self.assertTrue(report.get('escape'));self.assertGreater(v[0],0.)

    def test_vo_coasting_is_bounded_and_featureless_start_is_invalid(self):
        camera=Camera(320,240,[250.,0,160.,0,250.,120.,0,0,1.],[])
        points=np.array([[x,y,1.] for x in [-.3,0,.3] for y in [-.3,0,.3]])
        rng=np.random.default_rng(7)
        image=cv2.GaussianBlur(rng.integers(0,255,(240,320),dtype=np.uint8),(5,5),1.)
        vo=SonarVisualOdometry()
        vo.process(image,camera,np.eye(3),points,1.)
        shifted=cv2.warpAffine(image,np.float32([[1,0,-3],[0,1,0]]),(320,240))
        self.assertTrue(vo.process(shifted,camera,np.eye(3),points,1.1)[2])
        old=vo.xy.copy();blank=np.zeros_like(image)
        self.assertTrue(vo.process(blank,camera,np.eye(3),points,1.2)[2]);self.assertTrue(vo.coasting)
        self.assertLess(np.linalg.norm(vo.xy-old),.02)
        # Coasting on the last measured velocity is bounded by max_coast (0.5 s).
        self.assertTrue(vo.process(blank,camera,np.eye(3),points,1.4)[2]);self.assertTrue(vo.coasting)
        self.assertFalse(vo.process(blank,camera,np.eye(3),points,1.7)[2])
        self.assertFalse(vo.coasting)


if __name__=='__main__':unittest.main()
