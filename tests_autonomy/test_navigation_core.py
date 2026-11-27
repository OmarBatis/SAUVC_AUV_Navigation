import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/auv_autonomy'))
from auv_autonomy.geometry import Camera,FRONT_OPTICAL,DOWN_OPTICAL,yaw_matrix,quaternion_matrix,matrix_quaternion
from auv_autonomy.sonar_vo import fit_plane,metric_translation,SonarVisualOdometry
from auv_autonomy.acoustics import synthesize,detect_bearing,BearingMap,HYDROPHONES_V3
from auv_autonomy.vehicle import DOWN_CAMERA_MOUNT,HULL_TOP_Z,HULL_BOTTOM_Z
from auv_autonomy.scenario import generate_layout,write_world,floor_z,bottom_returns,SPAWN
from auv_autonomy.mapping import OccupancyMap,avoidance_threshold,avoidance_preference,match_red_drum
from auv_autonomy.models import Target,Obstacle
from auv_autonomy.planning import choose_omni_velocity,semantic_obstacles,rect_trajectory_clearance,PERSISTENT_AFTER_GATE


def octagon_robot(**mappings):
    """The simulation robot (XYZ Octagon xacro) expanded like the launch file does."""
    import xacro
    values=dict({'body_mesh':'/dev/null','down_width':'800','down_height':'600'},**mappings)
    return ET.fromstring(xacro.process_file(str(ROOT/'src/simple_auv_simulation/urdf/auv_octagon.urdf.xacro'),
                                            mappings=values).toxml())


def target(label,position,tid=1,stamp=1.,normal=None):
    return Target(label,position,np.eye(3)*.02**2,stamp,1.,.15 if label=='orange_flare' else .03,
                  1.5 if label in ('orange_flare','gate') else .8,normal,track_id=tid,hits=3)


class LayoutTests(unittest.TestCase):
    def test_seed_reproducibility_and_fresh_layouts(self):
        self.assertEqual(generate_layout(33),generate_layout(33))
        self.assertNotEqual(generate_layout(33),generate_layout(34))
        self.assertNotEqual(generate_layout()['seed'],generate_layout()['seed'])

    def test_four_drums_and_exactly_one_red_pinger(self):
        for seed in range(100):
            layout=generate_layout(seed)
            drums=[p for p in layout['props'] if 'drum' in p['kind']]
            self.assertEqual(len(drums),4)
            self.assertEqual(sum(p['kind']=='blue_drum' for p in drums),1)
            ping=[p for p in drums if p.get('pinger')]
            self.assertEqual(len(ping),1);self.assertEqual(ping[0]['kind'],'red_drum')
            self.assertLessEqual(abs(layout['pinger_frequency_hz']-45000.),1000.)

    def test_floor_profile_and_sensor_plane_on_both_slopes(self):
        # SAUVC 2027 pool (Figure 5): 1.28 m shallow end (y = +25), slope, 2.0 m main arena; level
        # across the 25 m width. The down camera fits the floor plane on the flat AND on the slope.
        self.assertLess(floor_z(0.,0.),floor_z(0.,24.))
        self.assertAlmostEqual(floor_z(0.,0.),-2.0,places=6)
        self.assertAlmostEqual(floor_z(0.,24.5),-1.28,places=6)
        self.assertAlmostEqual(floor_z(-8.,15.),floor_z(8.,15.),places=6)
        for y in [-20.,0.,8.,15.,22.,24.]:
            points=bottom_returns([3.,y,-.6],np.eye(3),DOWN_OPTICAL,np.array(DOWN_CAMERA_MOUNT),np.random.default_rng(3))
            n,d,error,count=fit_plane(points)
            self.assertGreater(d,.2);self.assertLess(error,.02);self.assertGreaterEqual(count,5)

    def test_world_keeps_original_pool_materials_and_has_pinger(self):
        sim=ROOT/'src/simple_auv_simulation'
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'world.sdf';write_world(sim/'worlds/sauvc_2027.world',sim/'models',path,generate_layout(2))
            world=ET.parse(path).getroot().find('world')
            self.assertEqual([i.findtext('uri') for i in world.findall('include')],['model://sauvc_pool_2027'])
            self.assertEqual(world.findtext('include/name'),'competition_pool_model')
            self.assertEqual(world.findtext('scene/background'),'0.1 0.1 0.1 1.0')
            # v3: the pinger is a property of one red drum (scenario truth); it has no
            # visual model. 4 drums, 3 task flares, orange flare, gate, square, mat,
            # 3 golf balls, payload ball and the embedded robot (absent here).
            names={m.get('name') for m in world.findall('model')}
            self.assertTrue({'gate','orange_flare','red_flare','yellow_flare','blue_flare','surfacing_square',
                             'target_mat','payload_ball','golf_ball_red','golf_ball_yellow','golf_ball_blue'}<=names)
            self.assertEqual(sum(1 for n in names if n.endswith('drum') or 'drum_' in n),4)
            plugins=[p.get('name') for p in world.findall('plugin')]
            self.assertIn('sauvc::WorldMonitor',plugins)

    def test_camera_optical_axes(self):
        np.testing.assert_allclose(FRONT_OPTICAL@[0,0,1],[1,0,0])
        np.testing.assert_allclose(DOWN_OPTICAL@[0,0,1],[0,0,-1])
        np.testing.assert_allclose(yaw_matrix(np.pi)@FRONT_OPTICAL@[0,0,1],[-1,0,0],atol=1e-12)

    def test_advanced_drum_materials_are_visible_without_marking_the_pinger(self):
        sim=ROOT/'src/simple_auv_simulation';layout=generate_layout(2)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'world.sdf';write_world(sim/'worlds/sauvc_2027.world',sim/'models',path,layout)
            world=ET.parse(path).getroot().find('world')
            red_materials=[]
            for prop in layout['props']:
                if prop['kind']=='red_drum':
                    model=world.find(f"model[@name='{prop['name']}']")
                    red_materials.append(model.findtext('link/visual/material/diffuse'))
            self.assertEqual(len(red_materials),3);self.assertEqual(len(set(red_materials)),1)
            self.assertGreater(float(red_materials[0].split()[0]),.6)
            write_world(sim/'worlds/sauvc_2027.world',sim/'models',path,layout,colour_drums=False)
            world=ET.parse(path).getroot().find('world')
            self.assertIsNone(world.find("model[@name='blue_drum']/link/visual/material"))

    def test_down_camera_can_see_complete_drum_rim_at_alignment_offset(self):
        from auv_autonomy.mission_fsm import DRUM_RIM_CLEARANCE,MAGNET_STOWED_LOWEST_Z
        robot=octagon_robot()
        camera=robot.find(".//sensor[@name='down_camera']/camera")
        width=int(camera.findtext('image/width'));height=int(camera.findtext('image/height'))
        focal=width/(2*np.tan(float(camera.findtext('horizontal_fov'))/2))
        # ALIGN_DROP first views the rim with the lowest point 0.25 m higher than the drop height:
        # a 0.16 m centering error plus the 0.30 m drum radius must still fit in the image.
        altitude=DRUM_RIM_CLEARANCE+.25-MAGNET_STOWED_LOWEST_Z+DOWN_CAMERA_MOUNT[2]
        self.assertLess((.16+.30)*focal/altitude,height/2)

    def test_simulated_claw_stage_never_runs_into_its_end_stops(self):
        # Mission run int24 + isolated Gazebo/DART runs: with the joint speed limit equal to the
        # controller's cmd_max the stage ignored its stop command and coasted into the end stop,
        # and a stage that hit an end stop stayed locked there. The commanded travel (0 - CLAW_TRAVEL
        # at <= cmd_max) must stay strictly inside the joint limits.
        from auv_autonomy.vehicle import CLAW_TRAVEL
        robot=octagon_robot()
        limit=robot.find("joint[@name='claw_extend']/limit")
        controller=[p for p in robot.iter('plugin') if p.findtext('joint_name')=='claw_extend'][0]
        cmd_max=float(controller.findtext('cmd_max'))
        self.assertGreaterEqual(float(limit.get('velocity')),cmd_max+.05)
        self.assertGreaterEqual(float(limit.get('upper')),CLAW_TRAVEL+.015)
        self.assertLessEqual(float(limit.get('lower')),-.015)


class VisualTests(unittest.TestCase):
    def setUp(self):self.camera=Camera(800,600,[[477,0,400],[0,477,300],[0,0,1]],[])

    def test_translation_on_measured_sloped_surface_with_rotation(self):
        rng=np.random.default_rng(2)
        world=np.column_stack([rng.uniform(-.5,.5,120),rng.uniform(-.4,.4,120),np.zeros(120)])
        world[:,2]=-1.3+.04*world[:,0]
        c0=np.array([0,0,-.5]);c1=c0+[.035,-.02,.01]
        r0=DOWN_OPTICAL;r1=yaw_matrix(.025)@DOWN_OPTICAL
        p0=(world-c0)@r0;p1=(world-c1)@r1
        a=self.camera.project(p0);b=self.camera.project(p1)
        a+=rng.normal(0,.12,a.shape);b+=rng.normal(0,.12,b.shape)
        n0,d0,_,_=fit_plane(p0);n1,d1,_,_=fit_plane(p1)
        delta,var,count=metric_translation(a,b,self.camera,r0,r1,(n0,d0),(n1,d1))
        np.testing.assert_allclose(delta,c1-c0,atol=.002)
        self.assertGreater(count,100)

    def test_metric_scale_follows_surface_range(self):
        points=np.array([[u,v] for u in range(150,650,40) for v in range(100,500,40)],float)
        moved=points+[3.,0.]
        a=metric_translation(points,moved,self.camera,DOWN_OPTICAL,DOWN_OPTICAL,([0,0,1],1.),([0,0,1],1.))[0]
        b=metric_translation(points,moved,self.camera,DOWN_OPTICAL,DOWN_OPTICAL,([0,0,1],2.),([0,0,1],2.))[0]
        np.testing.assert_allclose(b,2*a,atol=1e-10)

    def test_actual_klt_pipeline(self):
        rng=np.random.default_rng(4)
        gray=rng.integers(0,255,(600,800),dtype=np.uint8)
        gray=cv2.GaussianBlur(gray,(5,5),1.)
        moved=cv2.warpAffine(gray,np.float32([[1,0,-4],[0,1,0]]),(800,600))
        points=np.array([[x,y,1.] for x in [-.3,0,.3] for y in [-.3,0,.3]])
        vo=SonarVisualOdometry()
        self.assertFalse(vo.process(gray,self.camera,DOWN_OPTICAL,points,1.)[2])
        xy,velocity,valid,count,_,_=vo.process(moved,self.camera,DOWN_OPTICAL,points,1.1)
        self.assertTrue(valid);self.assertGreater(count,100)
        np.testing.assert_allclose(xy,[0,-4/477],atol=.002)

    def test_featureless_images_are_invalid(self):
        gray=np.zeros((600,800),np.uint8)
        points=np.array([[x,y,1.] for x in [-.3,0,.3] for y in [-.3,0,.3]])
        vo=SonarVisualOdometry();vo.process(gray,self.camera,DOWN_OPTICAL,points,1.)
        self.assertFalse(vo.process(gray,self.camera,DOWN_OPTICAL,points,1.1)[2])

    def test_bad_plane_is_rejected(self):
        with self.assertRaises(ValueError):fit_plane(np.zeros((9,3)))
        with self.assertRaises(ValueError):fit_plane(np.array([[x,y,.05] for x in [-1,0,1] for y in [-1,0,1]]))


class AcousticTests(unittest.TestCase):
    def test_45khz_tdoa_bearings(self):
        for source in ([6,2,-1],[4,-3,-.8],[-5,2,-1],[2,7,-.7]):
            # v3 four-element array (carrier-phase bearing); the Octagon pair is tested in
            # test_octagon_systems.py (time difference -> cone)
            pcm=synthesize(source,[0,0,-.6],np.eye(3),rng=np.random.default_rng(10),snr_db=28,reflection=.08,
                           array=HYDROPHONES_V3)
            result=detect_bearing(pcm,192000)
            self.assertTrue(result.valid,result.reason)
            expected=np.array(source)-[0,0,-.6];expected/=np.linalg.norm(expected)
            # Navigation uses the HORIZONTAL bearing only. The elevation from the single
            # 12 mm vertical baseline is biased by the floor reflection and is not used.
            azimuth=math.atan2(result.direction[1],result.direction[0])-math.atan2(expected[1],expected[0])
            error=abs(math.atan2(math.sin(azimuth),math.cos(azimuth)))
            self.assertLess(error,math.radians(3.))
            self.assertLess(abs(result.frequency-45000),150.)

    def test_noise_and_wrong_frequency_rejected(self):
        noise=np.random.default_rng(2).normal(size=(4,5000))
        self.assertFalse(detect_bearing(noise,192000).valid)
        pcm=synthesize([4,1,-1],[0,0,-.6],np.eye(3),frequency=37500,rng=np.random.default_rng(2))
        self.assertFalse(detect_bearing(pcm,192000).valid)

    def test_sample_rate_and_continuous_tone_rejected(self):
        self.assertFalse(detect_bearing(np.ones((4,1000)),48000).valid)
        tone=np.sin(np.arange(5000)*2*np.pi*45000/192000)
        self.assertFalse(detect_bearing(np.tile(tone,(4,1)),192000).valid)

    def test_stationary_bearings_do_not_invent_range(self):
        mapper=BearingMap()
        for t in range(10):mapper.add([0,0],[1,.2],.05,float(t))
        self.assertIsNone(mapper.position)

    def test_bearing_map_uses_motion_baseline(self):
        mapper=BearingMap();source=np.array([8.,3.])
        for i,y in enumerate(np.linspace(-1.5,1.5,15)):
            origin=np.array([0.,y]);direction=source-origin
            mapper.add(origin,direction,.04,float(i))
        np.testing.assert_allclose(mapper.position,source,atol=1e-7)
        self.assertGreater(mapper.baseline,2.)

    def test_red_drum_association_requires_acoustic_agreement(self):
        red=target('red_drum',[8,2,-1],tid=2);red.radius=.3
        other=target('red_drum',[8,-2,-1],tid=3)
        blue=target('blue_drum',[8,2,-1],tid=4)
        chosen=match_red_drum([other,blue,red],np.array([8,2]),np.eye(2)*.05,[0,0,0],np.array([8,2])/np.linalg.norm([8,2]))
        self.assertEqual(chosen.track_id,2)


class PlannerTests(unittest.TestCase):
    def test_reactive_avoidance_preference_starts_at_metric_threshold(self):
        far,active=avoidance_preference([.35,0],[1.6,0],.15,1.5)
        self.assertFalse(active);np.testing.assert_allclose(far,[.35,0])
        near,active=avoidance_preference([.35,0],[1.49,0],.15,1.5)
        self.assertTrue(active);self.assertLess(near[0],.35);self.assertLess(near[1],0.)
    def test_speed_and_uncertainty_change_avoidance_threshold(self):
        self.assertEqual(avoidance_threshold(.35),1.5)
        self.assertGreater(avoidance_threshold(.7),avoidance_threshold(.35))
        self.assertGreater(avoidance_threshold(.35,sigma=.8),avoidance_threshold(.35,sigma=.1))

    def test_global_astar_routes_around_inflated_obstacle(self):
        grid=OccupancyMap((-2,8,-4,4),.2)
        blocked=grid.blocked(.5,[(np.array([3,0]),.4)])
        route=grid.astar([0,0],[6,0],blocked)
        self.assertTrue(route)
        self.assertTrue(all(not blocked[grid.cell(p)] for p in route))
        self.assertGreater(max(abs(p[1]) for p in route),.8)

    def test_sonar_echoes_of_a_drum_below_the_vehicle_do_not_block_the_route_over_it(self):
        # Long-range wide-beam sonar returns of a low drum mark its cells occupied; the
        # drum lies below the vehicle, so the route over it stays open (explained cells),
        # while an unexplained occupied goal is never made traversable.
        grid=OccupancyMap((-2,10,-4,4),.2)
        for _ in range(4):
            grid.integrate([0,0],np.eye(3),[0.],[5.7],maximum=6.)
        drum=np.array([6.,0.])
        self.assertTrue(grid.blocked(.5)[grid.cell(drum)])
        self.assertEqual(grid.astar([0,0],drum,grid.blocked(.5)),[])
        open_route=grid.astar([0,0],drum,grid.blocked(.5,explained=[(drum,.6)]))
        self.assertTrue(open_route)
        np.testing.assert_allclose(open_route[-1],grid.xy(grid.cell(drum)))
        near=grid.astar([0,0],drum,grid.blocked(.5),goal_tolerance=1.2)
        self.assertTrue(near)
        self.assertLessEqual(np.linalg.norm(near[-1]-drum),1.2+grid.resolution)
        self.assertFalse(grid.blocked(.5)[grid.cell(near[-1])])

    def test_tool_in_drum_permission_uses_hull_bottom_and_covers_duplicate_tracks(self):
        # Claw lowered into the selected drum (lowest point below the rim, hull above it):
        # neither the selected drum track nor a duplicate track of the same drum is an
        # obstacle; another drum 1.4 m away that overlaps vertically still is.
        rim=-1.10
        selected=Target('red_drum',[0.,0.,rim-.15],np.eye(3)*.02**2,1.,radius=.3,height=.3,track_id=43)
        duplicate=Target('red_drum',[.12,.05,rim-.15],np.eye(3)*.02**2,1.,radius=.3,height=.3,track_id=74)
        other=Target('red_drum',[1.4,0.,rim-.15],np.eye(3)*.02**2,1.,radius=.3,height=.3,track_id=12)
        base_z=rim+.12+.15                                   # hull bottom 12 cm above the rim
        vehicle_bottom,vehicle_top,hull_bottom=rim-.10,base_z+.15,base_z-.15
        permission=[{'kind':'tool_in_drum','track_id':43,'centre':[0.,0.],'radius':.288,'rim_z':rim}]
        obstacles=semantic_obstacles([selected,duplicate,other],np.array([0.,0.,base_z]),np.eye(3),1.,vehicle_bottom,
                                     vehicle_top,permission,hull_bottom=hull_bottom)
        self.assertEqual([o.track_id for o in obstacles],[12])
        over=[dict(permission[0],kind='over_drum')]           # over_drum judges the LOWEST point
        obstacles=semantic_obstacles([selected],np.array([0.,0.,base_z]),np.eye(3),1.,vehicle_bottom,vehicle_top,over,
                                     hull_bottom=hull_bottom)
        self.assertEqual(len(obstacles),1)

    def test_jammed_claw_lifted_over_the_rim_can_back_off_only_with_the_drum_permission(self):
        # Mission run int24 geometry: rim -0.937 m, stage jammed at 0.40 m, vehicle risen to
        # 0.27 m depth (claw tips 3 cm above the rim). The 8 cm vertical margin still makes the
        # drum an obstacle; RECOVER_CLAW passes it as 'tool_in_drum' once the measured depth puts
        # the claw above the rim, so backing off is not blocked.
        from auv_autonomy.vehicle import ClawState, lowest_point_base_z
        # SAUVC 2027: drum rim 1.70 m deep; the Octagon rope jammed at 0.40 m, risen until the
        # magnet (with the ball) is 3 cm above the rim.
        rim=-1.70
        drum=Target('red_drum',[0.,0.,rim-.15],np.eye(3)*.02**2,1.,radius=.3,height=.3,track_id=22)
        lowest=lowest_point_base_z(ClawState(extension=.40,holding_ball=True))
        base_z=rim+.03-lowest
        vehicle_bottom=base_z+lowest
        self.assertGreater(vehicle_bottom,rim)                     # physically above the rim
        args=(np.array([.1,0.,base_z]),np.eye(3),1.,vehicle_bottom,base_z+HULL_TOP_Z)
        self.assertEqual(len(semantic_obstacles([drum],*args,hull_bottom=base_z+HULL_BOTTOM_Z)),1)
        permission=[{'kind':'tool_in_drum','track_id':22,'centre':[0.,0.],'radius':.288,'rim_z':rim}]
        self.assertEqual(semantic_obstacles([drum],*args,permission,hull_bottom=base_z+HULL_BOTTOM_Z),[])

    def test_unconfirmed_conflicting_detection_is_not_a_wall(self):
        vague=Target('orange_flare',[1.,0.,-.6],np.eye(3)*.7**2,1.,radius=.075,height=1.5,track_id=53,hits=1)
        self.assertEqual(semantic_obstacles([vague],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45),[])
        vague.hits=3
        self.assertEqual(len(semantic_obstacles([vague],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45)),1)
        sharp=Target('orange_flare',[1.,0.,-.6],np.eye(3)*.1**2,1.,radius=.075,height=1.5,track_id=54,hits=1)
        self.assertEqual(len(semantic_obstacles([sharp],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45)),1)

    def test_no_escape_motion_while_the_claw_is_lowered(self):
        inside=[Obstacle(np.array([.05,0.]),.3,7,'red_drum')]
        v,w,clear,report=choose_omni_velocity(np.zeros(2),np.zeros(2),0.,inside,.30,.20,.12,.06,.25,.45)
        self.assertTrue(clear and report.get('escape'))
        v,w,clear,report=choose_omni_velocity(np.zeros(2),np.zeros(2),0.,inside,.30,.20,.12,.06,.25,.45,allow_escape=False)
        self.assertFalse(clear)
        np.testing.assert_allclose(v,[0.,0.])

    def test_unconfirmed_tracks_expire_quickly_confirmed_tracks_persist(self):
        from auv_autonomy.tracking import TargetTracker
        tracker=TargetTracker(max_age=60.,confirm_hits=3,tentative_age=4.)
        spurious=Target('blue_flare',[10.,2.6,-.74],np.eye(3)*.7,1.)
        tracker.update([spurious],1.)
        real=lambda t:Target('blue_flare',[15.4,3.6,-1.],np.eye(3)*.01,t)
        for t in (1.5,2.,2.5):
            tracker.update([real(t)],t)
        self.assertEqual(len(tracker.snapshot(4.9)),2)
        alive=tracker.snapshot(5.2)
        self.assertEqual(len(alive),1)
        self.assertAlmostEqual(alive[0].position[0],15.4,places=3)
        self.assertEqual(len(tracker.snapshot(50.)),1)

    def test_range_conflicts_neither_confirm_nor_inflate_tracks(self):
        # Back camera, orange flare 13 m away: floor-contact and known-height ranges
        # disagree, the observation is kept with sigma ~4 m. Three such frames must not
        # create a confirmed 8 m-inflated obstacle, nor degrade the existing track.
        from auv_autonomy.tracking import TargetTracker
        tracker=TargetTracker(max_age=600.,process_noise=5e-4,confirm_hits=3,tentative_age=4.,informative_sigma=1.5)
        real=lambda t:Target('orange_flare',[7.6,-2.4,-.75],np.diag([.6**2,.6**2,.25**2]),t,radius=.075,height=1.5)
        for t in (1.,1.5,2.):
            tracker.update([real(t)],t)
        before=tracker.snapshot(2.)[0].covariance.copy()
        conflict=lambda x,t:Target('orange_flare',[x,-1.6,-.97],np.diag([3.96**2,.5**2,.2**2]),t,radius=.075,height=1.5)
        for t in (3.,3.5,4.):
            tracker.update([conflict(15.1,t),conflict(8.4,t+.01)],t+.01)
        tracks=tracker.snapshot(4.01)
        self.assertEqual(len(tracks),1)
        self.assertAlmostEqual(tracks[0].position[0],7.6,places=6)
        np.testing.assert_allclose(tracks[0].covariance,before)
        self.assertEqual(tracker.snapshot(20.)[0].track_id,tracks[0].track_id)
        # without the limit (previous behaviour) the conflicting frames create a track
        old=TargetTracker(max_age=600.,process_noise=5e-4)
        for t in (3.,3.5,4.):
            old.update([conflict(15.1,t)],t)
        self.assertEqual(old.snapshot(4.)[0].hits,3)

    def test_less_precise_observation_does_not_inflate_a_track(self):
        from auv_autonomy.tracking import TargetTracker
        tracker=TargetTracker(max_age=600.,process_noise=0.)
        tracker.update([Target('red_drum',[5.,0.,-1.],np.eye(3)*.01,1.)],1.)
        tracker.update([Target('red_drum',[5.2,0.,-1.],np.eye(3)*.09,2.)],2.)
        track=tracker.snapshot(2.)[0]
        # fixed w=0.55: 1/(0.55/0.01 + 0.45/0.09) = 0.0167; trace weight w=0.9: 0.0110
        self.assertLess(track.covariance[0,0],.0115)
        self.assertGreater(track.position[0],5.)
        self.assertLess(track.position[0],5.03)

    def test_reobservation_after_odometry_drift_does_not_duplicate_a_track(self):
        from auv_autonomy.tracking import TargetTracker
        drum_at=lambda x,t:Target('red_drum',[x,-.9,-1.25],np.diag([.005**2,.005**2,.02**2]),t,radius=.3,height=.3)
        plain=TargetTracker(max_age=600.,process_noise=5e-4)          # localizer settings
        aware=TargetTracker(max_age=600.,process_noise=5e-4)
        for t in (1.,1.2,1.4):
            plain.update([drum_at(21.5,t)],t)
            aware.update([drum_at(21.5,t)],t,vehicle_var=.45**2)
        # 5 s later (VO over the uniform mat) the pose estimate has drifted 0.3 m and its
        # sigma grew from 0.45 to 0.55 m
        plain.update([drum_at(21.8,6.)],6.)
        aware.update([drum_at(21.8,6.)],6.,vehicle_var=.55**2)
        self.assertEqual(len(plain.snapshot(6.)),2)           # duplicate without the drift term
        self.assertEqual(len(aware.snapshot(6.)),1)

    def test_lidar_updates_do_not_require_object_identity(self):
        grid=OccupancyMap((-2,8,-4,4),.2)
        grid.integrate([0,0],np.eye(3),[0],[3.],maximum=6.)
        self.assertGreater(grid.logodds[grid.cell([3.,0])],.8)
        self.assertLess(grid.logodds[grid.cell([1.,0])],0.)

    def test_local_planner_checks_complete_braking_trajectory(self):
        # Footprint rectangle 0.60 x 0.40 m + 0.12 m margin, latency + ramp + braking rollout.
        obstacles=[Obstacle(np.array([1.1,0.]),.15)]
        v,w,clear,report=choose_omni_velocity(np.array([.35,0.]),np.array([.25,0.]),0.,obstacles,.30,.20,.12,.35,.25,.45)
        self.assertTrue(clear)
        value,_=rect_trajectory_clearance([v],[w],[.25,0.],[o.position for o in obstacles],[o.radius for o in obstacles],
                                          .42,.32,.25,.45)
        self.assertGreater(value[0],0.)
        self.assertGreater(np.linalg.norm(v-[.35,0]),.03)

    def test_orange_can_never_be_contact_exempt(self):
        orange=target('orange_flare',[1,0,-.6],tid=9);orange.height=1.5
        obstacles=semantic_obstacles([orange],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45,
                                     permissions=[{'kind':'flare_contact','track_id':9,'label':'orange_flare'}])
        self.assertEqual(len(obstacles),1)

    def test_gate_and_orange_flare_stay_obstacles_after_the_camera_loses_them(self):
        # Mission run int21 (low-cost suite, no sonar): on the way back to the Surfacing Square the
        # 60 s old gate track had been dropped (30 s limit) and the hull touched a post: the odometry
        # had drifted 0.9 m since the gate was mapped. The gate and the orange flare now persist,
        # inflated with age; other stale tracks are still dropped.
        gate=target('gate',[1.5,0,-.75],tid=4,stamp=0.,normal=np.array([1.,0.,0.]));gate.hits=117
        orange=target('orange_flare',[2.,3.,-.65],tid=13,stamp=0.);orange.hits=17
        red=target('red_flare',[2.,-3.,-.95],tid=5,stamp=0.);red.hits=40
        self.assertEqual(PERSISTENT_AFTER_GATE,())       # disabled in the release (mission run int23, see planning.py)
        after=dict(persistent_labels=('gate','orange_flare'))              # the optional mechanism
        obstacles=semantic_obstacles([gate,orange,red],np.array([0.,0.,-.75]),np.eye(3),61.,-.95,-.55,**after)
        kinds=sorted({o.label for o in obstacles})
        self.assertEqual(kinds,['gate_post','orange_flare'])
        posts=[o for o in obstacles if o.label=='gate_post']
        self.assertGreater(min(o.radius for o in posts),.022+.6)          # inflated by the 61 s of drift
        self.assertGreater(min(o.radius for o in posts),1.5423/2-.2)      # ...enough to close the opening
        fresh=semantic_obstacles([gate],np.array([0.,0.,-.75]),np.eye(3),5.,-.95,-.55,**after)
        self.assertLess(max(o.radius for o in fresh),.25)                   # a fresh gate stays passable
        old=semantic_obstacles([gate],np.array([0.,0.,-.75]),np.eye(3),1000.,-.95,-.55,**after)
        self.assertLessEqual(max(o.radius for o in old),.022+.1+1.2+1e-6)    # inflation is capped
        # Before the gate is passed a stale gate is dropped as in v3.0: the vehicle must still be able
        # to cross it when the detector loses it at the standoff (batch regression run: a persistent,
        # inflated gate closed its own opening and ALIGN_GATE timed out).
        # (mission run int22: a spurious orange-flare track on a gate post persisted and blocked CROSS_GATE)
        before=semantic_obstacles([gate,orange],np.array([0.,0.,-.75]),np.eye(3),61.,-.95,-.55)
        self.assertEqual(before,[])

    def test_uncoloured_rod_is_exempt_only_with_its_own_track_id(self):
        # A flare identified by its golf ball is often an UNCOLOURED rod track: the bump
        # permission names that track id; any other rod stays an obstacle.
        bumped=target('flare',[.8,0,-.95],tid=29);bumped.height=.8;bumped.radius=.008
        other=target('flare',[.8,1.,-.95],tid=40);other.height=.8;other.radius=.008
        permission=[{'kind':'flare_contact','track_id':29,'label':'yellow_flare'}]
        obstacles=semantic_obstacles([bumped,other],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45,permissions=permission)
        self.assertEqual([o.track_id for o in obstacles],[40])
        unknown=[{'kind':'flare_contact','track_id':-1,'label':'yellow_flare'}]
        obstacles=semantic_obstacles([bumped],np.array([0.,0.,-.6]),np.eye(3),1.,-.85,-.45,permissions=unknown)
        self.assertEqual(len(obstacles),1)


if __name__=='__main__':unittest.main()
