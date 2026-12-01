#!/usr/bin/env python3
"""Plot the recorded map boundary and route headings without modifying map files."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid
import rosbag2_py
import yaml


def crop(ax, grid, origin, resolution, center, route, heading, title):
    x, y = center
    min_x, max_x, min_y, max_y = x-10, x+15, y-12, y+10
    a, b = int((min_x-origin[0])/resolution), int((max_x-origin[0])/resolution)
    c, d = int((min_y-origin[1])/resolution), int((max_y-origin[1])/resolution)
    ax.imshow(grid[c:d, a:b], origin='lower', cmap='gray', vmin=0, vmax=255,
              extent=[origin[0]+a*resolution, origin[0]+b*resolution,
                      origin[1]+c*resolution, origin[1]+d*resolution])
    ax.plot([p['x'] for p in route], [p['y'] for p in route], 'c.-', label='route')
    ax.arrow(x, y, 3*math.cos(heading), 3*math.sin(heading), color='red',
             width=.10, head_width=.6, length_includes_head=True, label='initial/body heading')
    ax.plot(x, y, 'ro')
    ax.set(xlim=(min_x, max_x), ylim=(min_y, max_y), title=title, xlabel='map x [m]', ylabel='map y [m]')
    ax.set_aspect('equal')
    ax.legend(fontsize=8)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    source = yaml.safe_load((root/'maps_waypoints/waypoints/atc1.yaml').read_text())['waypoints']
    dest = yaml.safe_load((root/'maps_waypoints/waypoints/atc4.yaml').read_text())['waypoints']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/map']))
    maps = []
    while reader.has_next() and len(maps) < 2:
        _, data, _ = reader.read_next()
        maps.append(deserialize_message(data, OccupancyGrid))
    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    for ax, msg, center, route, heading, title in [
        (axes[0], maps[0], (source[-1]['x'], source[-1]['y']), source[-6:],
         source[-1]['angle_radians'], 'Recorded atc2: boundary WP253'),
        (axes[1], maps[1], (dest[0]['x'], dest[0]['y']), dest[:9],
         dest[0]['angle_radians'], 'Recorded atc4: WP1 and departure')]:
        a = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        pixels = np.where(a < 0, 205, np.where(a == 0, 254, 0)).astype(np.uint8)
        crop(ax, pixels, (msg.info.origin.position.x, msg.info.origin.position.y),
             msg.info.resolution, center, route, heading, title)
    meta = yaml.safe_load((root/'maps_waypoints/maps/atc4.yaml').read_text())
    image = np.flipud(np.asarray(Image.open(root/'maps_waypoints/maps'/meta['image'])))
    crop(axes[2], image, meta['origin'], meta['resolution'],
         (dest[0]['x'], dest[0]['y']), dest[:9], dest[0]['angle_radians'],
         'Current atc4 file (pre-existing edits retained)')
    fig.tight_layout()
    args.output.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output/'map_boundary.png', dpi=160)
    tangent = math.degrees(math.atan2(dest[1]['y']-dest[0]['y'], dest[1]['x']-dest[0]['x']))
    summary = dict(atc2_boundary=source[-1], atc4_initial=dest[0],
                   atc4_first_segment_heading_deg=tangent,
                   atc4_recorded_origin=[maps[1].info.origin.position.x, maps[1].info.origin.position.y],
                   atc4_current_origin=meta['origin'],
                   decision='No angle correction: local map axes differ. Route tangent is not body pose ground truth. '
                            'Confirm the shared physical boundary and body heading on the real robot.')
    (args.output/'boundary_geometry.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
