"""Immutable, uncertainty-bearing anchors from unique static task objects.

Only camera-relative measurements enter this component. A landmark is frozen
while VO is trusted; subsequent observations constrain pose relative to it.
There is no access to the live world-coordinate target map or simulator layout.
"""
from dataclasses import dataclass
import numpy as np


UNIQUE_LABELS=('gate','orange_flare','red_flare','yellow_flare','blue_flare')


@dataclass
class Landmark:
    position: np.ndarray
    variance: float
    z_variance: float
    normal: object
    stamp: float


class LandmarkLocalization:
    def __init__(self, labels=UNIQUE_LABELS, anchor_std=.60, observation_std=.25, yaw_variance=.005):
        self.labels=set(labels);self.anchor_std=anchor_std;self.observation_std=observation_std
        self.yaw_variance=yaw_variance
        self.anchors={};self.initial={};self.pending={};self.reason='waiting for unique static landmark'
        self.last_source='';self.updates=0

    def observation_covariance(self,target,rotation):
        covariance=rotation@target.covariance@rotation.T
        offset=rotation@target.position;jacobian=np.array([-offset[1],offset[0]])
        covariance[:2,:2]+=np.outer(jacobian,jacobian)*self.yaw_variance
        return covariance

    def quality(self,target,rotation):
        if target.label not in self.labels:return False
        if target.confidence<.65 or target.hits<2:
            self.reason='landmark observation not yet stable/confident';return False
        if not .3<np.linalg.norm(target.position)<5.:
            self.reason='landmark range outside working interval';return False
        world_cov=self.observation_covariance(target,rotation)
        if np.linalg.eigvalsh(world_cov[:2,:2]).max()>self.observation_std**2:
            self.reason='landmark range/attitude uncertainty too large';return False
        if target.label=='gate':
            if target.method not in ('gate_structural_keypoints_pnp','gate_sonar_posts') or target.normal is None:
                self.reason='gate lacks validated post geometry';return False
            if abs(float((rotation@target.normal)[2]))>.25:
                self.reason='gate plane is not sufficiently upright';return False
        elif target.method!='known_height_bbox_approx':return False
        return True

    def observe(self,targets,position,rotation,pose_variance,stamp,current_variance,allow_initialization=True):
        proposals=[]
        counts={label:sum(t.label==label for t in targets) for label in self.labels}
        for target in targets:
            if counts.get(target.label)!=1 or not self.quality(target,rotation):continue
            label=target.label;world_point=np.asarray(position)+rotation@target.position
            covariance=self.observation_covariance(target,rotation)
            measurement_variance=float(np.linalg.eigvalsh(covariance[:2,:2]).max())
            normal=None if target.normal is None else rotation@target.normal
            if label not in self.anchors:
                # Retain the complete inherited pose uncertainty. Admission is
                # based on the uncertainty of a future repeat observation,
                # rather than a fixed .4 m cutoff that can expire before the
                # gate becomes observable. This does not correct the pose or
                # reduce covariance during initialization.
                if not allow_initialization or pose_variance+2*measurement_variance>=self.anchor_std**2:
                    self.reason='cannot initialize a landmark from uncertain odometry';continue
                samples=self.initial.setdefault(label,[])
                if samples and (stamp<=samples[-1][0] or stamp-samples[-1][0]>1.):samples.clear()
                samples.append((stamp,world_point.copy(),pose_variance+measurement_variance,normal))
                samples[:]=samples[-3:]
                self.reason='confirming initial landmark '+label
                if len(samples)<3:continue
                points=np.asarray([s[1] for s in samples]);center=np.median(points,axis=0)
                if np.linalg.norm(points[:,:2]-center[:2],axis=1).max()>.18:continue
                self.anchors[label]=Landmark(center.copy(),max(s[2] for s in samples),
                    float(covariance[2,2])+.02**2,normal,float(stamp))
                self.reason='anchored '+label+' with inherited uncertainty'
                continue
            anchor=self.anchors[label]
            if normal is not None and anchor.normal is not None:
                if abs(float(normal@anchor.normal))<.94:
                    self.reason='landmark orientation inconsistent';continue
            if abs(world_point[2]-anchor.position[2])>max(.12,3*np.sqrt(anchor.z_variance+covariance[2,2])):
                self.reason='landmark height inconsistent';continue
            correction=anchor.position[:2]-world_point[:2]
            incremental=max(0.,float(current_variance-pose_variance))
            variance=anchor.variance+measurement_variance+incremental
            if variance>=current_variance:
                self.reason='landmark '+label+' agrees; VO already more certain';continue
            if np.linalg.norm(correction)>max(.18,3*np.sqrt(current_variance+variance)):
                self.reason='landmark innovation too large';continue
            old=self.pending.get(label);self.pending[label]=(stamp,correction.copy())
            if old is None or not .08<=stamp-old[0]<=1.:
                self.reason='confirming landmark correction '+label;continue
            if np.linalg.norm(correction-old[1])>.12:
                self.reason='landmark correction not stable';continue
            proposals.append((variance,correction,label))
        if not proposals:return None
        proposals.sort(key=lambda p:p[0]);best=proposals[0]
        if any(np.linalg.norm(p[1]-best[1])>max(.18,3*np.sqrt(p[0]+best[0])) for p in proposals[1:]):
            self.reason='landmark corrections disagree';return None
        self.pending.clear();self.updates+=1;self.last_source=best[2]
        self.reason='verified landmark correction '+best[2]
        return {'correction':best[1],'variance':float(best[0]),'source':best[2]}

    def rebase_pending(self):
        self.pending.clear();self.initial.clear()
