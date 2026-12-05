"""Compare map geometry and occupancy, excluding publication timestamps.

Only opaque, trinary map images are accepted. Unsupported encodings fail before
motion instead of silently relaxing the map identity check.
"""
import hashlib
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def identity(width, height, resolution, x, y, yaw, data):
    return dict(width=int(width), height=int(height), resolution=round(float(resolution), 6),
                origin=[round(float(v), 6) for v in (x, y, yaw)],
                sha256=hashlib.sha256(np.asarray(data, dtype=np.int8).tobytes()).hexdigest())


def grid_identity(msg):
    if msg.header.frame_id != 'map':
        raise ValueError('MAP_FRAME_NOT_MAP')
    p=msg.info.origin;q=p.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if msg.info.width*msg.info.height != len(msg.data) or not msg.data:
        raise ValueError('MAP_GRID_EMPTY_OR_INVALID')
    return identity(msg.info.width,msg.info.height,msg.info.resolution,p.position.x,p.position.y,yaw,msg.data)


def file_identity(path):
    path=Path(path);cfg=yaml.safe_load(path.read_text())
    if cfg.get('mode','trinary') != 'trinary':
        raise ValueError('MAP_VERIFICATION_REQUIRES_TRINARY')
    if (not math.isfinite(float(cfg['resolution'])) or cfg['resolution']<=0
            or len(cfg['origin'])!=3 or not all(math.isfinite(float(v)) for v in cfg['origin'])
            or not 0<=cfg['free_thresh']<cfg['occupied_thresh']<=1
            or cfg.get('negate',0) not in (0,1)):
        raise ValueError('MAP_METADATA_INVALID')
    image=Path(cfg['image']);image=image if image.is_absolute() else path.parent/image
    pixels=cv2.imread(str(image),cv2.IMREAD_UNCHANGED)
    if pixels is None or pixels.dtype != np.uint8:
        raise ValueError('MAP_IMAGE_REQUIRES_8BIT')
    if pixels.ndim==3:
        if pixels.shape[2]==4 and np.any(pixels[:,:,3]!=255):
            raise ValueError('MAP_IMAGE_TRANSPARENCY_UNSUPPORTED')
        pixels=pixels[:,:,:3].mean(axis=2)
    probability=(pixels if cfg.get('negate',0) else 255.-pixels)/255.
    cells=np.full(pixels.shape,-1,dtype=np.int8)
    cells[probability < cfg['free_thresh']]=0
    cells[probability > cfg['occupied_thresh']]=100
    h,w=cells.shape
    return identity(w,h,cfg['resolution'],*cfg['origin'],np.flipud(cells))
