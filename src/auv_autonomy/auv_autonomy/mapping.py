"""Local-frame occupancy mapping and A*; no simulator layout input."""
import heapq
import math
import numpy as np
from scipy.ndimage import binary_dilation


class OccupancyMap:
    def __init__(self, bounds=(-1.,24.,-18.5,31.5), resolution=.2):
        self.bounds=np.asarray(bounds,dtype=float)
        self.resolution=float(resolution)
        xmin,xmax,ymin,ymax=self.bounds
        self.logodds=np.zeros((int(math.ceil((ymax-ymin)/resolution))+1,
                               int(math.ceil((xmax-xmin)/resolution))+1),np.float32)
        self.observed=np.zeros_like(self.logodds,dtype=bool)
        self.version=0

    def cell(self, xy):
        xy=np.asarray(xy)
        return tuple(np.floor((xy-[self.bounds[0],self.bounds[2]])/self.resolution).astype(int)[::-1])

    def xy(self, cell):
        y,x=cell
        return np.array([self.bounds[0]+(x+.5)*self.resolution,self.bounds[2]+(y+.5)*self.resolution])

    def inside(self, cell):
        return 0<=cell[0]<self.logodds.shape[0] and 0<=cell[1]<self.logodds.shape[1]

    def integrate(self, origin, rotation, angles, ranges, minimum=.15, maximum=6.):
        origin=np.asarray(origin)[:2]
        for angle,depth in zip(angles,ranges):
            if not np.isfinite(depth) or depth<minimum:continue
            hit=depth<maximum-.05
            depth=min(float(depth),maximum)
            direction=np.asarray(rotation)[:2,:2]@np.array([np.cos(angle),np.sin(angle)])
            distances=np.arange(0,max(0,depth-self.resolution),self.resolution*.7)
            free=set(self.cell(origin+d*direction) for d in distances)
            for cell in free:
                if self.inside(cell):
                    self.logodds[cell]=max(-4.,self.logodds[cell]-.25)
                    self.observed[cell]=True
            if hit:
                cell=self.cell(origin+depth*direction)
                if self.inside(cell):
                    self.logodds[cell]=min(5.,self.logodds[cell]+.9)
                    self.observed[cell]=True
        self.version+=1

    def blocked(self, inflation=.6, targets=(), explained=()):
        """Inflated obstacle mask.

        targets: (xy, radius) discs of semantic obstacles added to the sonar map.
        explained: (xy, radius) discs of tracked objects lying entirely BELOW the
        vehicle's vertical extent (e.g. a drum under a vehicle at cruise depth).
        A wide vertical sonar beam returns such objects at long range, but the
        vehicle can pass over them; occupied cells inside these discs are
        attributed to that object and removed before inflation. Close-range
        collision checking still uses the raw sonar returns.
        """
        occupied=self.logodds>.8
        result=occupied.copy()
        y,x=np.indices(result.shape)
        for point,radius in explained:
            cell=self.cell(point)
            result&=~(((x-cell[1])**2+(y-cell[0])**2)*self.resolution**2<=radius**2)
        for point,radius in targets:
            cell=self.cell(point)
            if not self.inside(cell):continue
            result|=((x-cell[1])**2+(y-cell[0])**2)*self.resolution**2<=radius**2
        n=max(1,int(math.ceil(inflation/self.resolution)))
        y,x=np.ogrid[-n:n+1,-n:n+1]
        structure=x*x+y*y<=(inflation/self.resolution)**2
        result=binary_dilation(result,structure=structure)
        # Walls are prior arena geometry, not random object coordinates.
        edge=max(1,int(math.ceil(inflation/self.resolution)))
        result[:edge,:]=True;result[-edge:,:]=True
        result[:,:edge]=True;result[:,-edge:]=True
        return result

    def escape_mask(self, blocked, position, radius, core=None):
        """If `position` is inside the inflated mask, return a copy in which the disc of
        `radius` around it uses the `core` mask instead (obstacles with a small
        inflation; all-free if None) so the vehicle can route out. Otherwise the mask
        is returned unchanged."""
        start=self.cell(position)
        if not self.inside(start) or not blocked[start]:
            return blocked
        out=blocked.copy()
        n=int(math.ceil(radius/self.resolution))
        y0,y1=max(0,start[0]-n),min(out.shape[0],start[0]+n+1)
        x0,x1=max(0,start[1]-n),min(out.shape[1],start[1]+n+1)
        yy,xx=np.ogrid[y0:y1,x0:x1]
        disc=((yy-start[0])**2+(xx-start[1])**2)*self.resolution**2<=radius**2
        window=out[y0:y1,x0:x1]
        inner=np.zeros_like(disc) if core is None else core[y0:y1,x0:x1]
        window[disc]=inner[disc]
        out[start]=False
        return out

    def nearest_free(self, goal, blocked, radius=1.2):
        """Nearest unblocked cell within `radius` of a blocked goal, or None."""
        g=self.cell(goal)
        n=int(math.ceil(radius/self.resolution))
        best=None
        for dy in range(-n,n+1):
            for dx in range(-n,n+1):
                c=(g[0]+dy,g[1]+dx)
                d=math.hypot(dx,dy)*self.resolution
                if d>radius or not self.inside(c) or blocked[c]:continue
                if best is None or d<best[0]:best=(d,c)
        return None if best is None else best[1]

    def astar(self, start, goal, blocked, maximum_expansions=40000, goal_tolerance=0.):
        """A* on the inflated mask. A blocked goal is never made traversable; with
        goal_tolerance > 0 the route ends at the nearest free cell within that
        distance (the final approach is then a collision-checked direct move).
        A start inside the mask: see escape_mask()."""
        start,goal=self.cell(start),self.cell(goal)
        if not self.inside(start) or not self.inside(goal):return []
        if blocked[goal]:
            substitute=self.nearest_free(self.xy(goal),blocked,goal_tolerance) if goal_tolerance>0 else None
            if substitute is None:
                return []
            goal=substitute
        blocked=blocked.copy()
        blocked[start]=False
        queue=[(0.,start)];cost={start:0.};parent={};expanded=0
        neighbors=[(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
        while queue and expanded<maximum_expansions:
            _,cell=heapq.heappop(queue)
            expanded+=1
            if cell==goal:
                path=[cell]
                while path[-1]!=start:path.append(parent[path[-1]])
                return [self.xy(c) for c in path[::-1]]
            for dy,dx in neighbors:
                nxt=cell[0]+dy,cell[1]+dx
                if not self.inside(nxt) or blocked[nxt]:continue
                if dx and dy and (blocked[cell[0]+dy,cell[1]] or blocked[cell[0],cell[1]+dx]):continue
                new=cost[cell]+math.hypot(dx,dy)
                if new>=cost.get(nxt,float('inf')):continue
                cost[nxt],parent[nxt]=new,cell
                heuristic=math.hypot(goal[0]-nxt[0],goal[1]-nxt[1])
                heapq.heappush(queue,(new+heuristic,nxt))
        return []


def avoidance_threshold(speed, radius=.15, hull=.37, margin=.2,
                        acceleration=.25, latency=.3, sigma=.10, minimum=1.5):
    if acceleration<=0 or latency<0 or sigma<0:raise ValueError('Invalid braking configuration')
    stopping=abs(speed)*latency+speed*speed/(2*acceleration)
    return max(minimum,hull+radius+margin+stopping+2*sigma)


def avoidance_preference(desired, position, radius, threshold, hull=.37, margin=.12):
    """Begin slowing and sidestepping inside the measured avoidance zone.

    This preference is still passed through complete braking-trajectory checks.
    An obstacle outside the intended motion corridor does not trigger a swerve.
    """
    desired=np.asarray(desired,dtype=float).copy();position=np.asarray(position,dtype=float)[:2]
    speed=np.linalg.norm(desired)
    if speed<.03 or np.linalg.norm(position)>threshold:return desired,False
    direction=desired/speed;perpendicular=np.array([-direction[1],direction[0]])
    along=position@direction;side=position@perpendicular
    if along<0 or abs(side)>radius+hull+margin+.15:return desired,False
    away=-1. if side>=-.03 else 1.
    return desired*.55+perpendicular*away*min(.12,speed*.5),True


def match_red_drum(targets, pinger_xy, covariance, robot_position, bearing=None):
    """Associate acoustic uncertainty with visual red tracks, never a hidden ID."""
    if pinger_xy is None:return None
    options=[]
    for target in targets:
        if target.label!='red_drum' or target.hits<2:continue
        error=target.position[:2]-pinger_xy
        total=np.asarray(covariance)+target.covariance[:2,:2]+np.eye(2)*.02
        score=float(error@np.linalg.solve(total,error))
        if score>9.21 or np.linalg.norm(error)>max(.7,2*np.sqrt(np.linalg.eigvalsh(total).max())):continue
        if bearing is not None:
            direction=target.position[:2]-np.asarray(robot_position)[:2]
            direction/=max(1e-8,np.linalg.norm(direction))
            if direction@np.asarray(bearing)[:2]<math.cos(.16):continue
        options.append((score,target))
    options.sort(key=lambda item:item[0])
    if not options:return None
    # Ambiguous neighboring drums require another bearing/vision observation.
    if len(options)>1 and options[1][0]-options[0][0]<2.:return None
    return options[0][1]
