"""Install the validated waiting/manual-override files after checking originals."""
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile

ROOT = Path(__file__).resolve().parent
TARGET = Path('/home/koko-chan-nuc/kuwa_ws2')
STAGED = ROOT / 'workspace'
FILES = ('src/elevator_space_navigation/elevator_space_navigation/elevator_bank_ros.py', 'src/elevator_space_navigation/elevator_space_navigation/runtime_preflight.py', 'src/elevator_space_navigation/elevator_space_navigation/stop_route.py', 'src/elevator_space_navigation/test/test_stop_route.py', 'src/elevator_space_navigation/test/test_elevator_bank.py', 'src/elevator_space_navigation/test/test_bank_yield.py', 'src/elevator_space_navigation/test/test_bank_arrivals.py', 'tools/configure.py', 'config/profiles/current_2cars/bank.yaml', 'reference/twist_mux.example.yaml', 'src/elevator_space_navigation/elevator_space_navigation/exiting_yield_ros.py', 'src/elevator_space_navigation/test/test_exiting_yield.py')


def main():
    original = json.loads((ROOT / 'original_hashes.json').read_text())
    prepared = []
    applied = []
    for relative in FILES:
        destination = TARGET / relative
        data = (STAGED / relative).read_bytes()
        if destination.suffix == '.py':
            compile(data, str(destination), 'exec')
        current = hashlib.sha256(destination.read_bytes()).hexdigest()
        expected_new = hashlib.sha256(data).hexdigest()
        if current == expected_new:
            print('Already applied:', destination)
            continue
        if current != original[str(destination)]:
            raise RuntimeError(f'Original changed since validation; refusing to overwrite: {destination}')
        prepared.append((destination, data))
    for destination, data in prepared:
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=destination.parent, prefix='.validated_entry_',
                                             delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.chmod(stat.S_IMODE(destination.stat().st_mode))
            os.replace(temporary, destination)
            applied.append(dict(path=str(destination), sha256=hashlib.sha256(data).hexdigest()))
            print('Applied:', destination)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()
    (ROOT / 'applied.json').write_text(json.dumps(applied, indent=2) + '\n')


if __name__ == '__main__':
    main()
