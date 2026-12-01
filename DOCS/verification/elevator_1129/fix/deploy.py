#!/usr/bin/env python3
"""Apply the reviewed six-file door-plane fix with baseline hash checks."""

import hashlib
import json
from pathlib import Path
import shutil
import tempfile

bundle = Path(__file__).resolve().parent
target = Path('/home/koko-chan-nuc/kuwa_ws2')
before = json.loads((bundle/'baseline_sha256.json').read_text())
after = json.loads((bundle/'after_sha256.json').read_text())

for rel, digest in before.items():
    current = target/rel
    if hashlib.sha256(current.read_bytes()).hexdigest() != digest:
        raise SystemExit('Changed since staging; refusing to overwrite: '+str(current))
for rel, digest in after.items():
    staged = bundle/'after'/rel
    if hashlib.sha256(staged.read_bytes()).hexdigest() != digest:
        raise SystemExit('Staged content changed: '+str(staged))
    if rel not in before and (target/rel).exists():
        raise SystemExit('New target already exists: '+str(target/rel))

for rel in after:
    current = target/rel
    with tempfile.NamedTemporaryFile(dir=current.parent, prefix='.door_fix_', delete=False) as f:
        temporary = Path(f.name)
    shutil.copy2(bundle/'after'/rel, temporary)
    temporary.replace(current)
    print('Updated '+str(current))
(bundle/'deployment.json').write_text(json.dumps(dict(target=str(target), sha256=after), indent=2))
