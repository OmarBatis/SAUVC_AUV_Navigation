"""Local image references for measurement-based VO recovery.

References retain their original pose uncertainty. Matching one measures pose
relative to that reference; it is not an independent absolute position fix.
"""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass
class Reference:
    pixels: np.ndarray
    descriptors: np.ndarray
    rotation: np.ndarray
    plane: tuple
    xy: np.ndarray
    variance: float
    stamp: float
    height: object


class VisualKeyframes:
    def __init__(self, maximum=12, interval=.4):
        self.maximum,self.interval=maximum,interval
        self.orb=cv2.ORB_create(nfeatures=900,fastThreshold=12)
        self.matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
        self.references=[];self.last_attempt=-1e9;self.pending=None
        self.reason='no reference';self.inliers=0

    def features(self,gray):
        points,descriptors=self.orb.detectAndCompute(gray,None)
        return np.asarray([p.pt for p in points],float).reshape(-1,2),descriptors

    def save(self,features,rotation,plane,xy,variance,stamp,height=None):
        pixels,descriptors=features
        if descriptors is None or len(pixels)<60:return False
        if self.references:
            last=self.references[-1]
            if stamp-last.stamp<1.:return False
            angle=np.arccos(np.clip((np.trace(last.rotation.T@rotation)-1)/2,-1,1))
            if np.linalg.norm(xy-last.xy)<.55 and angle<.35:return False
        self.references.append(Reference(pixels.copy(),descriptors.copy(),rotation.copy(),
            (np.array(plane[0]),float(plane[1])),xy.copy(),float(variance),float(stamp),height))
        self.references=self.references[-self.maximum:]
        return True

    def match(self,features,shape,camera,rotation,plane,xy,variance,stamp,translation,height=None,max_speed=1.2):
        pixels,descriptors=features;self.inliers=0
        if descriptors is None or len(pixels)<40:
            self.reason='insufficient distinctive features';return None
        solutions=[];h,w=shape
        refs=sorted(self.references,key=lambda ref:ref.variance+.01*np.linalg.norm(ref.xy-xy))[:4]
        for ref in refs:
            if stamp-ref.stamp<.05:continue
            pairs=self.matcher.knnMatch(ref.descriptors,descriptors,k=2)
            reverse=self.matcher.knnMatch(descriptors,ref.descriptors,k=2)
            reverse_good={p[0].queryIdx:p[0].trainIdx for p in reverse
                          if len(p)==2 and p[0].distance<.7*p[1].distance}
            matches=[p[0] for p in pairs if len(p)==2 and p[0].distance<.7*p[1].distance
                     and reverse_good.get(p[0].trainIdx)==p[0].queryIdx]
            if len(matches)<40:continue
            a=ref.pixels[[m.queryIdx for m in matches]];b=pixels[[m.trainIdx for m in matches]]
            homography,mask=cv2.findHomography(a,b,cv2.RANSAC,2.,maxIters=1500,confidence=.995)
            if homography is None or mask is None:continue
            mask=mask.ravel().astype(bool)
            if mask.sum()<40 or mask.mean()<.7:continue
            a,b=a[mask],b[mask]
            cells=np.floor(b/[w/4,h/3]).astype(int)
            if len(np.unique(cells,axis=0))<6 or np.any(np.ptp(b,axis=0)<[.3*w,.3*h]):continue
            if float((ref.rotation@ref.plane[0])@(rotation@plane[0]))<np.cos(.10):continue
            try:delta,residual,count=translation(a,b,camera,ref.rotation,rotation,ref.plane,plane[:2],minimum=30)
            except ValueError:continue
            if np.linalg.norm(delta)>max_speed*(stamp-ref.stamp)+.05:continue
            if height is not None and ref.height is not None and abs(delta[2]-(height-ref.height))>.05:continue
            point=ref.xy+delta[:2]
            observation_variance=max(.04**2,float(residual))+(.03*np.linalg.norm(delta))**2
            candidate_variance=ref.variance+observation_variance
            if candidate_variance>=variance:continue
            if np.linalg.norm(point-xy)>max(.12,3*np.sqrt(variance+candidate_variance)):continue
            solutions.append((candidate_variance,point,count,ref.stamp))
        if not solutions:
            self.reason='no unambiguous spatially spread planar reference match';self.pending=None;return None
        solutions.sort(key=lambda s:s[0]);best=solutions[0]
        if any(np.linalg.norm(item[1]-best[1])>max(.12,3*np.sqrt(item[0]+best[0])) for item in solutions[1:]):
            self.reason='reference matches disagree';self.pending=None;return None
        self.inliers=int(best[2]);correction=float(np.linalg.norm(best[1]-xy))
        if variance>.3**2 or correction>.08:
            old=self.pending;self.pending=(stamp,best)
            if old is None or not .15<=stamp-old[0]<=1.2 or np.linalg.norm(old[1][1]-best[1])>max(.08,max_speed*(stamp-old[0])):
                self.reason='confirming reference on a second image';return None
        self.pending=None;self.reason='verified local image reference'
        return {'xy':best[1],'variance':best[0],'inliers':int(best[2]),'reference_stamp':best[3],'correction_m':correction}
