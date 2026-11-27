from collections import deque
import json
import math
import numpy as np
import cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo,Image,LaserScan,PointCloud
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker,MarkerArray
from auv_nav_msgs.msg import TargetArray
from cv_bridge import CvBridge
from std_msgs.msg import Bool,UInt32,String
from .geometry import Camera,upright_range,gate_keypoints,gate_pose,gate_pose_from_tops,floor_object_range,implied_upright_height
from .models import Target,canonical_label
from object_detection.colour import gray_world
from .ros_utils import from_target_message
from .sonar_vo import fit_plane
from .tracking import TargetTracker
from .ros_utils import PoseHistory,seconds,target_message
from .runtime import rig,run,latest_sensor_qos
from .timing import is_fresh
from .landmark_localization import UNIQUE_LABELS
from .gate_sonar import match_gate_posts,find_post_pairs
from .vehicle import HULL_LENGTH,HULL_WIDTH


def downward_drum_range(camera,bbox,up):
    cx,cy,w,h=bbox
    if min(w,h)<12 or abs(up[2])<.6:raise ValueError('Drum rim not observable')
    center=camera.rays([[cx,cy]])[0]
    rays=camera.rays([[cx-w/2,cy],[cx+w/2,cy],[cx,cy-h/2],[cx,cy+h/2]])
    scales=(up@center)/(rays@up)
    points=rays*scales[:,None]
    spans=[np.linalg.norm(points[0]-points[1]),np.linalg.norm(points[2]-points[3])]
    scale=.6/max(spans)
    rim=center*scale
    position=rim-up*.15
    sigma=max(.04,.10*np.linalg.norm(position))
    return position,np.eye(3)*sigma**2



def fuse_estimates(estimates):
    """Information-form fusion of independent position estimates (camera frame).
    Inconsistent estimates (chi-square 3 dof > 11.3) are not averaged: the one closer
    to the camera is kept with its covariance inflated to cover the disagreement."""
    if len(estimates)==1:return estimates[0]
    (a,pa,ma),(b,pb,mb)=estimates[:2]
    delta=a-b
    if float(delta@np.linalg.solve(pa+pb+np.eye(3)*1e-9,delta))>11.3:
        near,pn,mn=(a,pa,ma) if np.linalg.norm(a)<np.linalg.norm(b) else (b,pb,mb)
        return near,pn+np.outer(delta,delta)/4.,mn+'_conflict'
    ia,ib=np.linalg.inv(pa+np.eye(3)*1e-9),np.linalg.inv(pb+np.eye(3)*1e-9)
    p=np.linalg.inv(ia+ib)
    return p@(ia@a+ib@b),p,ma+'+'+mb


# Tracks live in the drifting odom frame and are consumed RELATIVE to the current pose
# estimate (avoidance, alignment, manipulation), which shares the odometry drift. Their
# covariance is therefore the measurement covariance plus a 1 cm pose-interpolation
# term, NOT the absolute odometry covariance (that grows with distance travelled and
# would inflate every obstacle by 2 sigma_abs, closing the gate opening after ~10 m).
# Drift accumulated after an observation is modelled by the tracker process noise and
# the planner's age term. Absolute sigma is used only against start-frame arena priors.
RELATIVE_POSE_COV=np.eye(3)*1e-4

class MetricLocalizer(Node):
    def __init__(self):
        super().__init__('metric_localizer')
        self.declare_parameter('show_window',True)
        # Gate profile: 'navigation' (red/green posts, 1.5 m tall, standing) or
        # 'qualification' (orange posts, 1.0 m hanging from the surface).
        self.declare_parameter('gate_profile','navigation')
        self.declare_parameter('sonar_gate_without_camera',False)
        self.declare_parameter('white_balance','gray_world')
        # Flare size gate (rulebook: orange 150 cm, task flares 80 cm + golf ball).
        self.declare_parameter('orange_flare_min_height',1.17)
        self.declare_parameter('task_flare_max_height',1.10)
        self.flare_heights=deque(maxlen=200);self.relabelled={'orange':0,'task':0}
        profile=self.get_parameter('gate_profile').value
        self.gate_span=1.5423 if profile=='navigation' else 1.54
        self.gate_height=1.5 if profile=='navigation' else 1.0
        self.gate_posts=('red','green') if profile=='navigation' else ('orange','orange')
        self.sonar_gate_without_camera=bool(self.get_parameter('sonar_gate_without_camera').value) or profile=='qualification'
        self.sonar_pairs=[]
        cv2.setNumThreads(2)
        self.valid,self.valid_time=False,-1.
        self.revision=0;self.minimum_stamp=-1.
        self.landmark_seen={}
        self.gate_hint=None;self.gate_visual_time=-1.;self.gate_pending=None
        self.gate_scan_time=-1.;self.gate_sonar_matches=0
        self.rig=rig(self);self.poses=PoseHistory();self.tracker=TargetTracker(max_age=600.,process_noise=5e-4,confirm_hits=3,tentative_age=4.,informative_sigma=1.5)
        # Retain the matching image throughout the accepted 0.8 s detection
        # latency. Fifteen frames at 30 Hz expired after only about 0.5 s.
        self.bridge=CvBridge();self.cameras={};self.images={n:deque(maxlen=36) for n in self.rig}
        self.relative_pub=self.create_publisher(TargetArray,'/perception/relative_targets',10)
        self.landmark_pub=self.create_publisher(TargetArray,'/perception/landmark_measurements',10)
        self.gate_status_pub=self.create_publisher(String,'/perception/gate_sonar_status',10)
        self.map_pub=self.create_publisher(TargetArray,'/perception/tracked_targets',10)
        self.markers_pub=self.create_publisher(MarkerArray,'/perception/markers',10)
        self.range_image_publishers={name:self.create_publisher(Image,'/perception/ranged_image/'+name,5) for name in self.rig}
        self.create_subscription(Odometry,'/localization/odom',self.poses.add,30)
        self.create_subscription(Bool,'/localization/valid',self.on_valid,10)
        self.create_subscription(UInt32,'/localization/revision',self.on_revision,10)
        self.create_subscription(LaserScan,'/sensors/obstacle_scan',self.on_scan,qos_profile_sensor_data)
        # Floor plane (bottom-looking sonar) for floor-contact ranging of props standing on the floor.
        self.floor=None
        self.create_subscription(PointCloud,'/sensors/bottom_points',self.on_bottom,qos_profile_sensor_data)
        # Drums seen from above (task_perception colour discs) are fused like detections.
        self.create_subscription(TargetArray,'/perception/overhead_drums',self.on_overhead,10)
        for name in self.rig:
            self.create_subscription(CameraInfo,'/'+name+'_camera/camera_info',lambda msg,n=name:self.info(n,msg),qos_profile_sensor_data)
            self.create_subscription(Image,'/'+name+'_camera/image_raw',lambda msg,n=name:self.images[n].append(msg),latest_sensor_qos())
            self.create_subscription(Detection2DArray,'/perception/detections/'+name,lambda msg,n=name:self.detect(n,msg),10)
        self.create_timer(.2,self.publish_map)
        # Gate fit diagnostics (v4.0.5): every 5 s while gate boxes arrive, how many gave a 3-D
        # fit and why the others did not - published with the mission events (/mission/fsm).
        self.gate_diag={'boxes':0,'pnp':0,'tops':0,'box_only':0,'dropped_cut':0,'why':{}}
        self.gate_diag_pub=self.create_publisher(String,'/mission/fsm',50)
        self.create_timer(5.,self.publish_gate_diagnostics)

    def on_bottom(self,msg):
        r,mount,frame=self.rig['down']
        if msg.header.frame_id!=frame or len(msg.points)<5:return
        try:
            # Fit in the down-camera optical frame (n_o.p = d_o), then express in base:
            # p = r^T (x - m)  =>  (r n_o).x = d_o + (r n_o).m
            normal,distance,rmse,count=fit_plane(np.array([[p.x,p.y,p.z] for p in msg.points]))
            n_base=r@normal
            self.floor=(seconds(msg.header.stamp),n_base,distance+float(n_base@mount),rmse)
        except ValueError:
            self.floor=None

    def floor_in_camera(self,name,stamp):
        if self.floor is None or abs(self.floor[0]-stamp)>.4 or self.floor[3]>.04:return None
        r,mount,_=self.rig[name];_,normal,distance,_=self.floor
        return r.T@normal,distance-float(normal@mount)

    def on_overhead(self,msg):
        if msg.header.frame_id!='base_link' or not msg.targets:return
        stamp=seconds(msg.header.stamp);now=self.get_clock().now().nanoseconds*1e-9
        if stamp<=self.minimum_stamp or not is_fresh(now,stamp,.8):return
        try:position,rotation,_=self.poses.at(stamp,.2)
        except ValueError:return
        pairs=[]
        for item in msg.targets:
            base=from_target_message(item)
            mapped=Target(base.label,position+rotation@base.position,rotation@base.covariance@rotation.T+RELATIVE_POSE_COV,
                          stamp,base.confidence,base.radius,base.height,None,base.method,'down')
            mapped.range_from_camera=base.range_from_camera
            pairs.append((base,mapped))
        self.publish_pairs(pairs,msg.header.stamp,now,'down')

    def on_valid(self,msg):
        self.valid,self.valid_time=msg.data,self.get_clock().now().nanoseconds*1e-9

    def on_revision(self,msg):
        if msg.data==self.revision:return
        self.revision=msg.data
        if self.poses.samples:self.minimum_stamp=self.poses.samples[-1][0]
        self.poses.samples.clear();self.tracker.tracks.clear();self.tracker.last_time=None
        self.landmark_seen.clear()
        self.gate_hint=None;self.gate_pending=None;self.gate_visual_time=self.gate_scan_time=-1.
        self.valid=False;self.valid_time=-1.
        for frames in self.images.values():frames.clear()

    def info(self,name,msg):
        if msg.distortion_model not in ('','plumb_bob','rational_polynomial'):return
        try:self.cameras[name]=Camera(msg.width,msg.height,msg.k,msg.d)
        except ValueError:pass

    def on_scan(self,msg):
        stamp=seconds(msg.header.stamp);now=self.get_clock().now().nanoseconds*1e-9
        reason='waiting for visually validated gate'
        try:
            if msg.header.frame_id!='base_link' or stamp<=max(self.gate_scan_time,self.minimum_stamp):return
            self.gate_scan_time=stamp
            if not is_fresh(now,stamp,.35):raise ValueError('gate sonar stale')
            if self.gate_hint is None:
                if not self.sonar_gate_without_camera:raise ValueError(reason)
                self.sonar_only_gate(msg,stamp,now);return
            if not is_fresh(now,self.gate_visual_time,20.):raise ValueError('gate visual association expired')
            if stamp<=self.gate_hint.stamp:return
            position,rotation,pose_cov=self.poses.at(stamp,.2)
            hint=self.gate_hint
            if rotation[2,2]<.97:raise ValueError('gate sonar requires near-level vehicle')
            if abs(position[2]-hint.position[2])>(hint.height-.3)/2-.1:
                raise ValueError('sonar slice outside gate opening')
            predicted=rotation.T@(hint.position-position);normal=rotation.T@hint.normal
            if np.linalg.norm(predicted[:2])>3.5:raise ValueError('gate outside sonar association range')
            angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
            point,normal_xy,cov=match_gate_posts(angles,msg.ranges,predicted,normal,msg.range_min,msg.range_max)
            base_point=np.r_[point,predicted[2]];base_normal=np.r_[normal_xy,0.]
            world_point=position+rotation@base_point;world_normal=rotation@base_normal
            previous=self.gate_pending;self.gate_pending=(stamp,world_point,world_normal)
            if previous is None or not 0<stamp-previous[0]<=.5 or np.linalg.norm(world_point-previous[1])>.12 or world_normal@previous[2]<.98:
                raise ValueError('confirming sonar gate post pair')
            covariance=np.zeros((3,3));covariance[:2,:2]=cov;covariance[2,2]=.04**2
            base=Target('gate',base_point,covariance,stamp,hint.confidence,hint.radius,hint.height,
                        base_normal,'gate_sonar_posts','sonar',hint.track_id,2)
            mapped=Target('gate',world_point,rotation@covariance@rotation.T+RELATIVE_POSE_COV,stamp,
                         hint.confidence,hint.radius,hint.height,world_normal,'gate_sonar_posts','sonar',hint.track_id,2)
            self.publish_pairs([(base,mapped)],msg.header.stamp,now,'sonar')
            self.gate_sonar_matches+=1;reason='measured both gate posts'
        except (ValueError,np.linalg.LinAlgError) as error:reason=str(error)
        self.gate_status_pub.publish(String(data=json.dumps({'reason':reason,'matches':self.gate_sonar_matches})))

    def sonar_only_gate(self,msg,stamp,now):
        """Qualification profile: two compact returns at the known span, confirmed on 3 scans."""
        reason='no sonar post pair'
        try:
            position,rotation,pose_cov=self.poses.at(stamp,.2)
            if rotation[2,2]<.97:raise ValueError('gate sonar requires near-level vehicle')
            angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
            hypotheses=find_post_pairs(angles,msg.ranges,self.gate_span)
            if not hypotheses:raise ValueError(reason)
            _,centre,normal,cov=hypotheses[0]
            world_point=position+rotation@np.r_[centre,0.];world_normal=rotation@np.r_[normal,0.]
            self.sonar_pairs=[p for p in self.sonar_pairs if 0<stamp-p[0]<1.5 and np.linalg.norm(p[1][:2]-world_point[:2])<.15]
            self.sonar_pairs.append((stamp,world_point,world_normal))
            if len(self.sonar_pairs)<3:raise ValueError('confirming sonar-only post pair (%d/3)'%len(self.sonar_pairs))
            base_point=np.r_[centre,-self.gate_height/2-position[2]] if self.gate_height<1.2 else np.r_[centre,0.]
            covariance=np.zeros((3,3));covariance[:2,:2]=cov;covariance[2,2]=.25**2
            base=Target('gate',np.r_[centre,0.],covariance,stamp,.9,self.gate_span/2,self.gate_height,np.r_[normal,0.],
                        'sonar_post_pair','sonar',0,3)
            mapped=Target('gate',world_point,rotation@covariance@rotation.T+RELATIVE_POSE_COV,stamp,.9,self.gate_span/2,self.gate_height,
                          world_normal,'sonar_post_pair','sonar',0,3)
            self.publish_pairs([(base,mapped)],msg.header.stamp,now,'sonar')
            self.gate_sonar_matches+=1;reason='sonar-only post pair confirmed'
        except (ValueError,np.linalg.LinAlgError) as error:reason=str(error)
        self.gate_status_pub.publish(String(data=json.dumps({'reason':reason,'matches':self.gate_sonar_matches,'mode':'sonar_only'})))

    def publish_gate_diagnostics(self):
        diag=self.gate_diag
        if not diag['boxes']:return
        why=', '.join('%s x%d'%(k,v) for k,v in sorted(diag['why'].items(),key=lambda kv:-kv[1])[:4])
        text=('gate fits (5 s): %d boxes -> %d 4-point, %d post-tops, %d box only, %d cut boxes dropped%s'
              %(diag['boxes'],diag['pnp'],diag['tops'],diag['box_only'],diag['dropped_cut'],('; failures: '+why) if why else ''))
        self.gate_diag_pub.publish(String(data=json.dumps({'t':round(self.get_clock().now().nanoseconds*1e-9,2),'event':text})))
        self.get_logger().info(text)
        self.gate_diag={'boxes':0,'pnp':0,'tops':0,'box_only':0,'dropped_cut':0,'why':{}}

    def detect(self,name,msg):
        if name not in self.cameras:return
        stamp=seconds(msg.header.stamp);now=self.get_clock().now().nanoseconds*1e-9
        if stamp<=self.minimum_stamp:return
        if not is_fresh(now,stamp,.8):return
        try:position,rotation,pose_cov=self.poses.at(stamp,.2)
        except ValueError:return
        cam=self.cameras[name];r,mount,_=self.rig[name]
        up=(rotation@r).T@np.array([0.,0.,1.])
        image=raw=None
        if self.images[name]:
            match=min(self.images[name],key=lambda m:abs(seconds(m.header.stamp)-stamp))
            if abs(seconds(match.header.stamp)-stamp)<.07:
                image=raw=self.bridge.imgmsg_to_cv2(match,'bgr8')
                # Same underwater colour constancy as the detector's colour stage: gate post
                # colours are thresholded in HSV, and water removes red with range.
                if self.get_parameter('white_balance').value=='gray_world':image,_=gray_world(image)
        pairs=[]
        visualization=None if image is None else image.copy()
        for detection in msg.detections:
            if not detection.results:continue
            hypothesis=detection.results[0].hypothesis
            try:
                label=canonical_label(hypothesis.class_id)
                # Looking straight down, only drums have a usable metric model (rim plane);
                # a flare seen from above is a dot, and the vehicle's own claw is in view.
                if name=='down' and not label.endswith('drum'):continue
                center=getattr(detection.bbox.center,'position',detection.bbox.center)
                bbox=(center.x,center.y,detection.bbox.size_x,detection.bbox.size_y)
                cx,cy,w,h=bbox
                # A gate box may run off the BOTTOM of the image (feet below the view when the
                # camera is above the top bar or close): its post tops still give a pose.
                cut=cy+h/2>cam.height-2
                if cx-w/2<2 or cy-h/2<2 or cx+w/2>cam.width-2 or (cut and label!='gate'):continue
                normal=None
                if label=='gate':
                    height,radius=self.gate_height,self.gate_span/2+.03
                    p=None;diag=self.gate_diag;diag['boxes']+=1;why=[]
                    # White-balanced frame first, then the camera frame itself: in the dark blue
                    # frames of the big pool grey-world amplifies chroma noise next to the green
                    # post and can move its end points (the PnP checks then reject the fit).
                    for frame in [f for f in (image,raw if raw is not image else None) if f is not None]:
                        try:
                            keypoints=gate_keypoints(frame,bbox,self.gate_posts)
                        except ValueError as error:
                            why.append('keypoints: %s'%error);continue
                        try:
                            if cut:raise ValueError('feet outside the image')
                            p,normal,cov=gate_pose(cam,keypoints,self.gate_span,self.gate_height,0.,up_camera=up)
                            method='gate_structural_keypoints_pnp';diag['pnp']+=1;break
                        except ValueError as error:
                            p,normal=None,None;why.append('4-point fit: %s'%error)
                        try:
                            # Feet cut off or the 4-point fit rejected: the two post tops on the
                            # horizontal top bar, 1.54 m apart, with gravity known.
                            p,normal,cov=gate_pose_from_tops(cam,keypoints,self.gate_span,self.gate_height,up)
                            method='gate_post_tops';diag['tops']+=1;break
                        except ValueError as error:
                            p,normal=None,None;why.append('tops fit: %s'%error)
                    if p is None:
                        for reason in set(why) or {'no image matched the detection'}:
                            diag['why'][reason]=diag['why'].get(reason,0)+1
                        if cut:
                            diag['dropped_cut']+=1;continue       # a cut box has no usable height
                        diag['box_only']+=1
                        p,cov=upright_range(cam,bbox,self.gate_height+.028,up);method='gate_bbox_approx'
                elif label.endswith('drum') and name=='down':
                    height,radius=.3,.3
                    p,cov=downward_drum_range(cam,bbox,up);method='known_diameter_rim_plane'
                else:
                    # Rulebook 2027.3.2: orange flare ~150 cm tall, ~15 cm DIAMETER (r = 0.075 m);
                    # task flares 80 cm tall, ~1.6 cm diameter (r = 0.008 m) + 4.27 cm golf ball on top;
                    # drums 60 cm diameter (r = 0.30 m), 30 cm deep. An uncoloured 'flare' is ranged as a
                    # task flare (closer estimate for an orange one: conservative) with the orange radius.
                    plane=self.floor_in_camera(name,stamp)
                    if label.endswith('flare') and plane is not None:
                        # Size gate: water shifts colours (an orange rod can read red), but the
                        # height above the floor contact separates the 1.5 m orange flare from
                        # the 0.84 m task flares (rod + golf ball) at any colour.
                        label=self.flare_by_size(cam,bbox,up,plane,label)
                    height=1.5 if label=='orange_flare' else (.3 if label.endswith('drum') else .843)
                    radius=.075 if label in ('orange_flare','flare') else (.3 if label.endswith('drum') else .008)
                    estimates=[]
                    if plane is not None:
                        # All these props stand on the floor: floor contact of the box bottom
                        # (+ known width for drums) is far better conditioned than box height.
                        try:
                            c,cv,cues=floor_object_range(cam,bbox,up,plane,radius,height,
                                                         diameter_visible=label.endswith('drum') or label=='orange_flare')
                            estimates.append((c,cv,'floor_contact' if len(cues)==1 else 'floor_contact_known_width'))
                        except ValueError:pass
                    if not label.endswith('drum'):
                        # Thin upright rods: the box height is the prop height (not valid for drums,
                        # whose box includes the visible top opening).
                        try:
                            c,cv=upright_range(cam,bbox,height,up)
                            if label in ('flare','drum'):cv=cv*2.
                            estimates.append((c,cv,'known_height_bbox'))
                        except ValueError:pass
                    if not estimates:raise ValueError('no valid ranging cue')
                    p,cov,method=fuse_estimates(estimates)
                point=r@p+mount;covariance=r@cov@r.T+np.eye(3)*(.02*np.linalg.norm(point))**2
                if not label.endswith('drum') and abs(point[0])<HULL_LENGTH/2+.15 and abs(point[1])<HULL_WIDTH/2+.15 \
                        and -.65<point[2]<.25:
                    continue      # inside the vehicle's own volume (claw, hull): a self-detection
                base=Target(label,point,covariance,stamp,float(hypothesis.score),radius,height,
                    None if normal is None else r@normal,method,name)
                base.range_from_camera=float(np.linalg.norm(p))
                mapped=Target(label,position+rotation@point,rotation@covariance@rotation.T+RELATIVE_POSE_COV,
                    stamp,float(hypothesis.score),radius,height,
                    None if normal is None else rotation@r@normal,method,name)
                mapped.range_from_camera=base.range_from_camera
                pairs.append((base,mapped))
                if visualization is not None:
                    x0,y0,x1,y1=int(cx-w/2),int(cy-h/2),int(cx+w/2),int(cy+h/2)
                    cv2.rectangle(visualization,(x0,y0),(x1,y1),(40,220,255),2)
                    label_text=label.replace('_',' ').title()
                    text=f'{label_text} | {base.range_from_camera:.2f} m | {hypothesis.score:.2f}'
                    cv2.putText(visualization,text,(x0,max(16,y0-7)),cv2.FONT_HERSHEY_SIMPLEX,.48,(40,220,255),2)
            except (ValueError,np.linalg.LinAlgError):continue
        self.publish_pairs(pairs,msg.header.stamp,now,name)
        if visualization is not None:
            visual_msg=self.bridge.cv2_to_imgmsg(visualization,'bgr8');visual_msg.header=msg.header
            self.range_image_publishers[name].publish(visual_msg)
            if self.get_parameter('show_window').value:
                cv2.imshow('Metric ranges: '+name,visualization);cv2.waitKey(1)

    def flare_by_size(self,cam,bbox,up,plane,label):
        """Relabel a flare detection from its implied height (floor contact + box top):
        > orange_flare_min_height -> orange_flare; an 'orange' box below task_flare_max_height
        -> uncoloured 'flare'. Unchanged when the floor contact is not usable."""
        try:
            base,_,_=floor_object_range(cam,bbox,up,plane,.03,0.,diameter_visible=False)
            height=implied_upright_height(cam,bbox,up,base)
        except (ValueError,np.linalg.LinAlgError):
            return label
        self.flare_heights.append((label,round(height,3)))
        if label!='orange_flare' and height>self.get_parameter('orange_flare_min_height').value:
            self.relabelled['orange']+=1
            return 'orange_flare'
        if label=='orange_flare' and height<self.get_parameter('task_flare_max_height').value:
            self.relabelled['task']+=1
            return 'flare'
        return label

    def publish_pairs(self,pairs,stamp_msg,now,name):
        stamp=seconds(stamp_msg)
        mapping_allowed=self.valid and is_fresh(now,self.valid_time,.4)
        measurements=TargetArray();measurements.header.stamp=stamp_msg;measurements.header.frame_id='base_link'
        for base,_ in pairs:
            if base.label not in UNIQUE_LABELS:continue
            if sum(other.label==base.label for other,_ in pairs)!=1:continue
            key=(name,base.label);old=self.landmark_seen.get(key)
            count=old[1]+1 if old is not None and 0<stamp-old[0]<.8 else 1
            self.landmark_seen[key]=(stamp,count);base.hits=max(base.hits,count)
            measurements.targets.append(target_message(base))
            if base.label=='gate' and base.normal is not None and base.hits>=2 and base.confidence>=.65:
                if name!='sonar' or base.method=='sonar_post_pair':self.gate_visual_time=max(self.gate_visual_time,stamp)
                if self.gate_hint is None or stamp>self.gate_hint.stamp:
                    self.gate_hint=next(mapped for item,mapped in pairs if item is base)
        self.landmark_pub.publish(measurements)
        # Metric camera-relative measurements above need fresh attitude/range,
        # not a trustworthy global XY estimate. Only the global map is gated by
        # the VO tracking flag. This avoids a localization/perception deadlock:
        # relative (base-frame) targets are published either way (visual servoing).
        if not mapping_allowed:
            out=TargetArray();out.header.stamp=stamp_msg;out.header.frame_id='base_link'
            out.targets=[target_message(base) for base,_ in pairs]
            self.relative_pub.publish(out)
            return
        # Replace a generic colour-unknown obstacle once a nearby coloured shape is confirmed.
        for _,obs in pairs:
            generic='drum' if obs.label.endswith('_drum') else ('flare' if obs.label.endswith('_flare') else None)
            for key,track in list(self.tracker.tracks.items()):
                if track.label==generic and np.linalg.norm(track.position-obs.position)<.7:del self.tracker.tracks[key]
        try:
            _,_,pose_cov=self.poses.at(stamp,.2)
            vehicle_var=float(np.linalg.eigvalsh(np.asarray(pose_cov)[:2,:2]).max())
        except ValueError:
            vehicle_var=None
        tracks=self.tracker.update([m for _,m in pairs],now,vehicle_var)
        out=TargetArray();out.header.stamp=stamp_msg;out.header.frame_id='base_link'
        for base,mapped in pairs:
            candidates=[t for t in tracks if t.label==mapped.label]
            if candidates:
                selected=min(candidates,key=lambda t:np.linalg.norm(t.position-mapped.position))
                base.track_id=selected.track_id;base.hits=selected.hits
                if self.gate_hint is mapped:self.gate_hint.track_id=selected.track_id
            out.targets.append(target_message(base))
        self.relative_pub.publish(out)

    def publish_map(self):
        stamp=self.get_clock().now().to_msg();now=seconds(stamp)
        targets=[t for t in self.tracker.snapshot(now) if t.label not in ('flare','drum') or now-t.stamp<1.]
        out=TargetArray();out.header.stamp=stamp;out.header.frame_id='odom';out.targets=[target_message(t) for t in targets]
        self.map_pub.publish(out)
        markers=MarkerArray()
        for t in targets:
            m=Marker();m.header=out.header;m.ns='landmarks';m.id=t.track_id;m.type=Marker.CYLINDER;m.action=Marker.ADD
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,t.position);m.pose.orientation.w=1.
            m.scale.x=m.scale.y=max(.03,2*t.radius);m.scale.z=t.height;m.color.a=.65
            m.color.r=1. if 'red' in t.label or 'orange' in t.label else .1
            m.color.g=.8 if 'yellow' in t.label or t.label=='gate' else .2
            m.color.b=1. if 'blue' in t.label else .1;m.lifetime.sec=1
            markers.markers.append(m)
        self.markers_pub.publish(markers)


def main():
    try:run(MetricLocalizer)
    finally:cv2.destroyAllWindows()
