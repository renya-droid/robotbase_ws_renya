"""Apply reviewed controller changes only if original and staged hashes match."""
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile

ROOT = Path(__file__).resolve().parent
DESTINATION = Path('/home/koko-chan-nuc/kuwa_ws2')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    originals = json.loads((ROOT/'original_hashes.json').read_text())
    validated = json.loads((ROOT/'validated_hashes.json').read_text())
    pending = []
    for relative, expected in validated.items():
        path = DESTINATION/relative
        data = (ROOT/'workspace'/relative).read_bytes()
        if digest(data) != expected:
            raise RuntimeError(f'Staged content changed: {relative}')
        if path.suffix == '.py':
            compile(data, str(path), 'exec')
        actual = digest(path.read_bytes()) if path.exists() else None
        if actual == expected:
            continue
        if actual != originals[relative]:
            raise RuntimeError(f'Destination changed: {path}')
        pending.append((path, data))
    for path, data in pending:
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.validated_return_', delete=False) as output:
                temporary = Path(output.name)
                output.write(data)
                output.flush()
                os.fsync(output.fileno())
            temporary.chmod(stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644)
            os.replace(temporary,path)
            print(f'Applied {path}')
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()
    applied = {str(DESTINATION/key): digest((DESTINATION/key).read_bytes()) for key in validated}
    (ROOT/'applied.json').write_text(json.dumps(applied,indent=2)+'\n')


if __name__ == '__main__':
    main()
