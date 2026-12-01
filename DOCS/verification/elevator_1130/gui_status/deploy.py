"""Apply reviewed GUI status display files after checking for concurrent edits."""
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
    note='Added live read-only elevator status, Japanese phase/wait reasons, observed-state history and stale-data detection to the GUI. Control and navigation configuration unchanged. No production ROS processes started or restarted.'), indent=2)+'\n')
print('Applied and verified', len(written), 'files. No processes restarted.')
