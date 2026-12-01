"""Apply reviewed university-base profile and regression tests after checking for concurrent edits."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import tempfile


artifact = Path(__file__).resolve().parent
root = Path('/home/koko-chan-nuc/kuwa_ws2')
before = json.loads((artifact / 'baseline_sha256.json').read_text())
after = json.loads((artifact / 'after_sha256.json').read_text())
reference = json.loads((artifact / 'baseline_config_sha256.json').read_text())
for rel, digest in reference.items():
    if hashlib.sha256((root / rel).read_bytes()).hexdigest() != digest:
        raise SystemExit(f'{rel}: baseline/geometry changed; refusing to deploy')
changes = {}
for rel, digest in before.items():
    target = root / rel
    old = target.read_bytes() if target.exists() else None
    actual = hashlib.sha256(old).hexdigest() if old is not None else None
    if actual != digest:
        raise SystemExit(f'{rel}: changed since review; refusing to overwrite')
    updated = (artifact / 'workspace' / rel).read_bytes()
    if hashlib.sha256(updated).hexdigest() != after[rel]:
        raise SystemExit(f'{rel}: staged hash mismatch')
    changes[rel] = (old, updated)


def replace(path, contents):
    mode = (path.stat().st_mode & 0o777) if path.exists() else 0o644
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
    for rel, (old, updated) in changes.items():
        replace(root / rel, updated)
        written.append(rel)
except Exception:
    for rel in reversed(written):
        old = changes[rel][0]
        if old is None:
            (root / rel).unlink()
        else:
            replace(root / rel, old)
    raise
for rel, digest in after.items():
    assert hashlib.sha256((root / rel).read_bytes()).hexdigest() == digest
(artifact / 'deployment.json').write_text(json.dumps(dict(
    stamp_utc=datetime.now(timezone.utc).isoformat(), target=str(root), sha256=after,
    note='Aligned nakanoshima behavior with current university profile; ATC6 map switch only after whole-body exit and stop. No ROS commands, node launch or process restart.'), indent=2)+'\n')
print('Applied and verified', len(written), 'files. No processes restarted.')
