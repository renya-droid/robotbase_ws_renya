"""Apply the two reviewed nakanoshima door-front depth changes."""
import hashlib
import json
from pathlib import Path

artifact = Path(__file__).resolve().parent
target = Path('/home/koko-chan-nuc/kuwa_ws2/config/profiles/nakanoshima')
baseline = json.loads((artifact / 'baseline_sha256.json').read_text())
changes = {}
for name, expected in baseline.items():
    original = (target / name).read_bytes()
    if hashlib.sha256(original).hexdigest() != expected:
        raise SystemExit(f'{name} changed since review; refusing to overwrite')
    updated = (artifact / 'staged/config/profiles/nakanoshima' / name).read_bytes()
    if updated != original.replace(b'door_front_local_y_max: 0.6',
                                   b'door_front_local_y_max: 1.0'):
        raise SystemExit(f'{name}: unexpected staged changes')
    changes[name] = updated
for name, updated in changes.items():
    (target / name).write_bytes(updated)
    print(f'{name}: door_front_local_y_max 0.6 -> 1.0 m')
