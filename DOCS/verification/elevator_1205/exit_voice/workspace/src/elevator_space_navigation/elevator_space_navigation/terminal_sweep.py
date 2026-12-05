"""Common static terminal-turn feasibility, independent of present visibility.

NavFn supplies positions, not an arrival heading guarantee. The disk encloses
all rotations of the same padded rectangle used by the live sweep monitor.
It is only a static-map check; distant route visibility is still deferred.
"""
import math
import numpy as np

BODY_PADDING_M = .05
OBSERVATION_MARGIN_M = .02


def padded_samples(front, rear, left, right):
    return np.array([(x,y) for x in np.linspace(-rear-BODY_PADDING_M,front+BODY_PADDING_M,15)
                     for y in np.linspace(-right-BODY_PADDING_M,left+BODY_PADDING_M,15)])


def terminal_turn_radius(node):
    return math.hypot(max(node.robot_front_length,node.robot_rear_length)+BODY_PADDING_M,
                      max(node.robot_left_width,node.robot_right_width)+BODY_PADDING_M)+OBSERVATION_MARGIN_M


def terminal_turn_blocked(node, x, y):
    # Same lattice, integer truncation, occupied threshold and out-of-map policy
    # as is_wall_like_on_static_map. Vectorize the static disk to avoid hundreds
    # of Python pixel probes per candidate while observation callbacks continue.
    radius=terminal_turn_radius(node)
    if not hasattr(node, 'map_img'):
        return node.is_wall_like_on_static_map(x,y,radius=radius)
    step=max(float(node.resolution),.01)
    key=(radius,step)
    cached=getattr(node,'_terminal_disk_offsets',None)
    if cached is None or cached[0]!=key:
        count=max(1,int(math.ceil(radius/step)))
        offsets=np.array([(i*step,j*step) for i in range(-count,count+1)
                          for j in range(-count,count+1)
                          if math.hypot(i*step,j*step)<=radius+step*.25])
        node._terminal_disk_offsets=(key,offsets)
    offsets=node._terminal_disk_offsets[1]
    px=np.trunc((x+offsets[:,0]-node.origin_x)/node.resolution).astype(int)
    py=node.height-1-np.trunc((y+offsets[:,1]-node.origin_y)/node.resolution).astype(int)
    if ((px<0)|(px>=node.width)|(py<0)|(py>=node.height)).any():return True
    return bool((node.map_img[py,px]<node.map_wall_threshold).any())
