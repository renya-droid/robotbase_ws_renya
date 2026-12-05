"""Pure coordinate checks for a stationary cabin map handoff."""
from pathlib import Path
import math
import yaml

DOOR_KEYS=('door_left_x','door_left_y','door_right_x','door_right_y','elevator_inside_sign')
GEOMETRY_KEYS=DOOR_KEYS+('use_door_based_elevator','use_elevator_polygon','elevator_polygon_x','elevator_polygon_y','elevator_x_min','elevator_x_max','elevator_y_min','elevator_y_max','elevator_local_x_min','elevator_local_x_max','elevator_local_y_min','elevator_local_y_max','door_front_local_x_min','door_front_local_x_max','door_front_local_y_min','door_front_local_y_max')


def frame(g):
    lx,ly,rx,ry=(float(g[k]) for k in DOOR_KEYS[:4])
    length=math.hypot(rx-lx,ry-ly)
    if not all(math.isfinite(v) for v in [lx,ly,rx,ry]) or length<.1 or g['elevator_inside_sign'] not in (-1.,1.):
        raise ValueError('Invalid arrival doorway')
    return ((lx+rx)/2,(ly+ry)/2,math.atan2(ry-ly,rx-lx))


def load_geometry(path):
    g=yaml.safe_load(Path(path).read_text())['arrival_geometry']
    for k in GEOMETRY_KEYS:
        if k not in g:raise ValueError('Missing arrival geometry: '+k)
    frame(g)
    if g['use_door_based_elevator'] is not True or g['use_elevator_polygon'] is not True:
        raise ValueError('Arrival requires measured door and polygon')
    x,y=g['elevator_polygon_x'],g['elevator_polygon_y']
    if len(x)!=len(y) or len(x)<3 or not all(type(v) in (float,int) and math.isfinite(v) for v in x+y):
        raise ValueError('Invalid arrival polygon')
    points=list(zip(x,y))
    edges=list(zip(points,points[1:]+points[:1]))
    area2=sum(a[0]*b[1]-b[0]*a[1] for a,b in edges)
    if abs(area2)<1e-8 or any(math.dist(a,b)<1e-8 for a,b in edges):
        raise ValueError('Arrival polygon is degenerate')
    for i,(a,b) in enumerate(edges):
        for j,(c,d) in enumerate(edges[i+1:],i+1):
            if j==i+1 or (i==0 and j==len(edges)-1):continue
            if _segments_intersect(a,b,c,d):
                raise ValueError('Arrival polygon must be simple and ordered')
    for key in GEOMETRY_KEYS:
        if key in ('use_door_based_elevator','use_elevator_polygon'):continue
        if key in ('elevator_polygon_x','elevator_polygon_y'):
            g[key]=[float(v) for v in g[key]]
        else:
            if type(g[key]) not in (float,int) or not math.isfinite(g[key]):raise ValueError('Invalid arrival value: '+key)
            g[key]=float(g[key])
    for prefix in ('elevator_x','elevator_y','elevator_local_x','elevator_local_y','door_front_local_x','door_front_local_y'):
        if g[prefix+'_min']>=g[prefix+'_max']:raise ValueError('Invalid arrival bounds: '+prefix)
    p=Path(g['map_yaml_path'])
    if not p.is_absolute():raise ValueError('Arrival map must be absolute')
    m=yaml.safe_load(p.read_text());image=Path(m['image']);image=image if image.is_absolute() else p.parent/image
    if not image.is_file():raise ValueError('Arrival map image is missing')
    return g


def transfer_pose(source,target,pose):
    if source['elevator_inside_sign']!=target['elevator_inside_sign']:
        raise ValueError('Door ordering must use the same inside sign')
    sx,sy,sa=frame(source);tx,ty,ta=frame(target);angle=ta-sa
    x,y,yaw=pose;c,s=math.cos(angle),math.sin(angle)
    result=(tx+c*(x-sx)-s*(y-sy),ty+s*(x-sx)+c*(y-sy),math.atan2(math.sin(yaw+angle),math.cos(yaw+angle)))
    if not all(math.isfinite(v) for v in result):raise ValueError('Invalid stationary pose')
    return result


def _point_segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    length2=dx*dx+dy*dy
    if length2<1e-16:return math.dist(p,a)
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length2))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def _segments_intersect(a,b,c,d):
    def cross(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    ab_c,ab_d,cd_a,cd_b=cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    if ab_c*ab_d<0 and cd_a*cd_b<0:return True
    return any(abs(turn)<1e-10 and _point_segment_distance(p,u,v)<1e-10
               for turn,p,u,v in ((ab_c,c,a,b),(ab_d,d,a,b),(cd_a,a,c,d),(cd_b,b,c,d)))


def inside_polygon(point,polygon,margin=.02):
    """Ray casting with wall clearance, including concave cabin outlines."""
    inside=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if math.dist(a,b)<1e-8 or _point_segment_distance(point,a,b)<margin:return False
        if (a[1]>point[1])!=(b[1]>point[1]):
            intersection=a[0]+(point[1]-a[1])*(b[0]-a[0])/(b[1]-a[1])
            if point[0]<intersection:inside=not inside
    return inside


def footprint_inside(pose,g,dimensions):
    x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw)
    f,r,l,w=dimensions
    points=[(x+c*px-s*py,y+s*px+c*py) for px,py in [(f,l),(f,-w),(-r,-w),(-r,l)]]
    polygon=list(zip(g['elevator_polygon_x'],g['elevator_polygon_y']))
    if not all(inside_polygon(p,polygon) for p in points):return False
    # Corners alone can miss an edge crossing a concave wall recess.
    for a,b in zip(points,points[1:]+points[:1]):
        for c,d in zip(polygon,polygon[1:]+polygon[:1]):
            if _segments_intersect(a,b,c,d):return False
            if min(_point_segment_distance(a,c,d),_point_segment_distance(b,c,d),
                   _point_segment_distance(c,a,b),_point_segment_distance(d,a,b))<.02:return False
    return True


def cabin_initial_pose(source,target,pose):
    """Seed localization at the measured target cabin centre; retain door-relative yaw."""
    _,_,yaw=transfer_pose(source,target,pose)
    # Polygon area centroid, valid for either vertex order.
    points=list(zip(target['elevator_polygon_x'],target['elevator_polygon_y']))
    terms=[(a,b,a[0]*b[1]-b[0]*a[1]) for a,b in zip(points,points[1:]+points[:1])]
    area2=sum(t[2] for t in terms)
    if abs(area2)<1e-8:raise ValueError('Degenerate cabin polygon')
    x=sum((a[0]+b[0])*v for a,b,v in terms)/(3*area2)
    y=sum((a[1]+b[1])*v for a,b,v in terms)/(3*area2)
    return x,y,yaw


def selected_initial_pose(source,target,pose,configured=(),dimensions=None):
    if configured:
        if len(configured)!=3 or not all(type(v) in (int,float) and math.isfinite(v) for v in configured):
            raise ValueError('arrival_initial_pose must be [map x, map y, yaw rad]')
        return tuple(configured)
    seed=cabin_initial_pose(source,target,pose)
    if dimensions is not None and not footprint_inside(seed,target,dimensions):
        # A concave cabin's centroid may be too close to its narrow neck.
        # Retain the observed door-relative position when it fits the target.
        transferred=transfer_pose(source,target,pose)
        if footprint_inside(transferred,target,dimensions):return transferred
    return seed
