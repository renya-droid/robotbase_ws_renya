"""Apply only reviewed source/config files, refusing changed originals."""
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile

ROOT = Path(__file__).resolve().parent
TARGET = Path('/home/koko-chan-nuc/kuwa_ws2')


def main():
    originals = json.loads((ROOT/'original_hashes.json').read_text())
    validated = json.loads((ROOT/'validated_hashes.json').read_text())
    prepared = []
    for relative in json.loads((ROOT/'changed_files.json').read_text()):
        path = TARGET/relative
        data = (ROOT/'workspace'/relative).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        if digest != validated[relative]:
            raise RuntimeError('Staged file changed: '+relative)
        if path.suffix == '.py':
            compile(data,str(path),'exec')
        current = hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None
        if current == digest:
            continue
        if current != originals.get(relative):
            raise RuntimeError('Destination changed: '+str(path))
        prepared.append((path,data))
    for path,data in prepared:
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent,prefix='.validated_post_entry_',delete=False) as f:
                temporary=Path(f.name)
                f.write(data);f.flush();os.fsync(f.fileno())
            temporary.chmod(stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644)
            os.replace(temporary,path)
            print('Applied:',path)
        finally:
            if temporary is not None and temporary.exists():temporary.unlink()
    applied = {str(TARGET/relative):hashlib.sha256((TARGET/relative).read_bytes()).hexdigest()
               for relative in validated}
    (ROOT/'applied.json').write_text(json.dumps(applied,indent=2)+'\n')


if __name__=='__main__':main()
