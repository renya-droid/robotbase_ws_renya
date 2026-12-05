"""Plot the surveyed cabins, moved waiting point and interrupted scan returns."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
data = json.loads((ROOT/'geometry_check.json').read_text())
bank = yaml.safe_load((ROOT/'workspace/config/profiles/current_2cars/bank.yaml').read_text())
cfg = yaml.safe_load((WORKSPACE/'maps_waypoints/maps/1018.yaml').read_text())
pixels = np.asarray(Image.open(WORKSPACE/'maps_waypoints/maps/1018.pgm'))
h, w = pixels.shape
x0, y0, _ = cfg['origin']
extent = [x0, x0+w*cfg['resolution'], y0, y0+h*cfg['resolution']]
fig, ax = plt.subplots(figsize=(8, 10))
ax.imshow(np.flipud(pixels), origin='lower', cmap='gray', vmin=0, vmax=255, extent=extent)
for elevator in bank['elevators']:
    p = elevator['parameters']
    poly = list(zip(p['elevator_polygon_x'], p['elevator_polygon_y']))
    ax.plot(*np.array(poly+poly[:1]).T, color='#008bbb', linewidth=2)
    ax.plot([p['door_left_x'], p['door_right_x']], [p['door_left_y'], p['door_right_y']], color='orange', linewidth=4)
    gx, gy = elevator['approach'][:2]
    ax.scatter(gx, gy, c='#00953a', s=60, zorder=6)
    ax.text(gx+.1, gy+.1, f"EV{elevator['id']} approach", color='#006f2c')
    ax.text(np.mean(p['elevator_polygon_x']), np.mean(p['elevator_polygon_y']), f"EV{elevator['id']}", color='#006d99')
old, new = data['old_wait'], data['new_wait']
ax.scatter(old['x'], old['y'], c='#777777', s=70, zorder=6)
ax.scatter(new['x'], new['y'], c='#7c2ab5', s=80, zorder=6)
ax.annotate('', xy=(new['x'], new['y']), xytext=(old['x'], old['y']),
            arrowprops=dict(arrowstyle='->', color='#7c2ab5', linewidth=2))
ax.annotate('Old wait', (old['x'], old['y']), xytext=(3.1, 8.6), arrowprops=dict(arrowstyle='-', color='#777777'))
ax.annotate('New wait: 0.50 m back', (new['x'], new['y']), xytext=(3.1, 7.3),
            color='#7c2ab5', arrowprops=dict(arrowstyle='-', color='#7c2ab5'))
pose = data['scan_pose']
target = next(e['approach'] for e in bank['elevators'] if e['id']==3)
ax.plot([pose[0], target[0]], [pose[1], target[1]], '--', color='#00953a', linewidth=2,
        label='Approach centerline at interruption')
points = np.array(data['old_points'])
ax.scatter(points[:, 0], points[:, 1], c='#d52d22', s=18, zorder=7,
           label='10 returns counted by old doorway guard')
ax.set(xlim=(-2.7, 5.2), ylim=(4.8, 13.), xlabel='Map x [m]', ylabel='Map y [m]',
       title='1018: wait point moved back; approach remains outside the door')
ax.set_aspect('equal')
ax.grid(alpha=.2)
ax.legend(loc='upper right', fontsize=8)
fig.tight_layout()
fig.savefig(ROOT/'geometry_overview.png', dpi=160)
