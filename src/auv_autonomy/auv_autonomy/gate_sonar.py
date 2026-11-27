"""Match two compact sonar returns to a visually acquired gate's posts.

The prediction is used only for association. Returned geometry is computed
from measured ranges. Walls, unmatched returns and ambiguous pairs remain
obstacles; no scan points are removed from collision checking.
"""
import numpy as np


GATE_SPAN=1.5422535211267607


def match_gate_posts(angles,ranges,center,normal,minimum=.08,maximum=6.,
                     span=GATE_SPAN,post_radius=.025):
    angles=np.asarray(angles,dtype=float);ranges=np.asarray(ranges,dtype=float)
    center=np.asarray(center,dtype=float)[:2];normal=np.asarray(normal,dtype=float)[:2]
    if len(angles)!=len(ranges) or len(angles)<3:raise ValueError('invalid sonar scan')
    if not np.isfinite(center).all() or np.linalg.norm(normal)<.9:raise ValueError('invalid gate prediction')
    normal=normal/np.linalg.norm(normal);tangent=np.array([-normal[1],normal[0]])
    step=float(np.median(np.abs(np.diff(angles))))
    if not 0<step<=np.deg2rad(3.):raise ValueError('sonar angular resolution insufficient')
    points=np.column_stack([np.cos(angles),np.sin(angles)])*ranges[:,None]
    valid=np.isfinite(ranges)&(ranges>minimum)&(ranges<maximum-.05)
    groups=[]
    for index in np.flatnonzero(valid):
        if groups and index==groups[-1][-1]+1 and np.linalg.norm(points[index]-points[groups[-1][-1]])<.12:
            groups[-1].append(index)
        else:groups.append([index])
    if len(groups)>1 and groups[0][0]==0 and groups[-1][-1]==len(ranges)-1 and np.linalg.norm(points[0]-points[-1])<.12:
        groups[0]=groups[-1]+groups[0];groups.pop()
    clusters=[]
    for indices in groups:
        cloud=points[indices]
        if len(indices)>8 or np.linalg.norm(cloud[:,None,:]-cloud[None,:,:],axis=2).max()>.13:continue
        surface=np.median(cloud,axis=0);distance=np.linalg.norm(surface)
        # A ray hits the near surface of a post, not its center. The uncertainty
        # includes a full post radius for off-axis/tangential hits.
        measured=surface*(1+post_radius/max(distance,1e-8))
        variance=.015**2+post_radius**2+(distance*step/2)**2
        clusters.append((measured,variance))
    expected=[center-span/2*tangent,center+span/2*tangent];options=[]
    for i,(left,lv) in enumerate(clusters):
        if np.linalg.norm(left-expected[0])>.35:continue
        for j,(right,rv) in enumerate(clusters):
            if i==j or np.linalg.norm(right-expected[1])>.35:continue
            delta=right-left;length=np.linalg.norm(delta)
            if abs(length-span)>.10:continue
            axis=delta/length;measured_normal=np.array([axis[1],-axis[0]])
            if measured_normal@normal<.96:continue
            measured_center=(left+right)/2
            if np.linalg.norm(measured_center-center)>.30:continue
            score=np.linalg.norm(left-expected[0])+np.linalg.norm(right-expected[1])+2*abs(length-span)
            # Inflate rather than averaging the two post errors away. This also
            # covers the corresponding uncertainty at either end of the span.
            covariance=np.eye(2)*2*max(lv,rv)
            options.append((float(score),measured_center,measured_normal,covariance))
    options.sort(key=lambda item:item[0])
    if not options:raise ValueError('no consistent pair of gate post returns')
    if len(options)>1 and options[1][0]-options[0][0]<.08:raise ValueError('ambiguous gate post returns')
    _,point,direction,covariance=options[0]
    return point,direction,covariance


def compact_clusters(angles, ranges, minimum=.08, maximum=6., max_extent=.13, max_points=8):
    """Compact sonar return clusters (thin posts/rods): list of (surface point, angular step)."""
    angles = np.asarray(angles, dtype=float)
    ranges = np.asarray(ranges, dtype=float)
    points = np.column_stack([np.cos(angles), np.sin(angles)]) * ranges[:, None]
    valid = np.isfinite(ranges) & (ranges > minimum) & (ranges < maximum - .05)
    groups = []
    for index in np.flatnonzero(valid):
        if groups and index == groups[-1][-1] + 1 and np.linalg.norm(points[index] - points[groups[-1][-1]]) < .12:
            groups[-1].append(index)
        else:
            groups.append([index])
    if len(groups) > 1 and groups[0][0] == 0 and groups[-1][-1] == len(ranges) - 1 and np.linalg.norm(points[0] - points[-1]) < .12:
        groups[0] = groups[-1] + groups[0]
        groups.pop()
    out = []
    for indices in groups:
        cloud = points[indices]
        if len(indices) > max_points or np.linalg.norm(cloud[:, None, :] - cloud[None, :, :], axis=2).max() > max_extent:
            continue
        out.append(np.median(cloud, axis=0))
    return out


def find_post_pairs(angles, ranges, span, tolerance=.10, max_bearing=1.25, post_radius=.02):
    """Gate hypotheses from two compact returns separated by the known span, WITHOUT a
    camera prior. Only safe where the posts are the only compact returns (qualification
    profile); in the main arena two flares can mimic a pair, so the default stack
    requires a camera-validated gate first (match_gate_posts)."""
    clusters = compact_clusters(angles, ranges)
    step = float(np.median(np.abs(np.diff(np.asarray(angles, float)))))
    hypotheses = []
    for i in range(len(clusters)):
        for j in range(i + 1, len(clusters)):
            a, b = clusters[i], clusters[j]
            a = a * (1 + post_radius / max(np.linalg.norm(a), 1e-6))
            b = b * (1 + post_radius / max(np.linalg.norm(b), 1e-6))
            length = float(np.linalg.norm(b - a))
            if abs(length - span) > tolerance:
                continue
            centre = (a + b) / 2
            if abs(np.arctan2(centre[1], centre[0])) > max_bearing:
                continue
            axis = (b - a) / length
            normal = np.array([axis[1], -axis[0]])
            if normal @ centre < 0:
                normal = -normal            # point through the opening, away from the vehicle
            distance = float(np.linalg.norm(centre))
            variance = .015 ** 2 + post_radius ** 2 + (distance * step / 2) ** 2
            hypotheses.append((abs(length - span), centre, normal, np.eye(2) * 2 * variance))
    hypotheses.sort(key=lambda h: h[0])
    return hypotheses
