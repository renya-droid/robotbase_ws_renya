"""Deploy only reviewed files, refusing to overwrite concurrent edits."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import tempfile


artifact = Path(__file__).resolve().parent
target = Path('/home/koko-chan-nuc/kuwa_ws2')
before = json.loads((artifact / 'baseline_sha256.json').read_text())
after = json.loads((artifact / 'after_sha256.json').read_text())
changes = {}
for name, digest in before.items():
    original = (target / name).read_bytes()
    if hashlib.sha256(original).hexdigest() != digest:
        raise SystemExit(f'{name}: changed since review; refusing to overwrite')
    updated = (artifact / 'workspace' / name).read_bytes()
    if hashlib.sha256(updated).hexdigest() != after[name]:
        raise SystemExit(f'{name}: staged hash mismatch')
    changes[name] = (original, updated)


def replace(path, contents):
    mode = path.stat().st_mode & 0o777
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.' + path.name + '.', delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(contents)
    try:
        temporary.chmod(mode)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


written = []
try:
    for name, (original, updated) in changes.items():
        replace(target / name, updated)
        written.append(name)
except Exception:
    for name in reversed(written):
        replace(target / name, changes[name][0])
    raise
for name, digest in after.items():
    assert hashlib.sha256((target / name).read_bytes()).hexdigest() == digest
(artifact / 'deployment.json').write_text(json.dumps(dict(
    stamp_utc=datetime.now(timezone.utc).isoformat(), target=str(target), sha256=after,
    note='Only source, tests and nakanoshima profile changed; no ROS commands or process restarts.'), indent=2)+'\n')
print('Deployed and verified', len(written), 'files; no processes restarted.')
