"""Install the tested source, config, and WAV into the existing symlink overlay."""
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile
import wave

ROOT = Path(__file__).resolve().parent
TARGET = Path('/home/koko-chan-nuc/kuwa_ws2')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    before = json.loads((ROOT/'original_hashes.json').read_text())
    expected = json.loads((ROOT/'validated_hashes.json').read_text())
    pending = []
    for name, sha in expected.items():
        src = ROOT/'workspace'/name
        dst = TARGET/name
        data = src.read_bytes()
        if digest(data) != sha:
            raise RuntimeError(f'Staged file changed: {src}')
        current = digest(dst.read_bytes()) if dst.exists() else None
        if current == sha:
            continue
        if before[name] != current:
            raise RuntimeError(f'Destination changed: {dst}')
        if dst.suffix == '.py':
            compile(data, str(dst), 'exec')
        pending.append((dst, data))
    wav = Path('src/elevator_space_navigation/audio/exit_clear_way.wav')
    with wave.open(str(ROOT/'workspace'/wav)) as stream:
        assert stream.getnchannels() == 1 and stream.getnframes() > stream.getframerate()
    source = TARGET/wav
    build_wav = TARGET/'build/elevator_space_navigation/audio'/wav.name
    installed_wav = TARGET/'install/elevator_space_navigation/share/elevator_space_navigation/audio'/wav.name
    for link in (build_wav, installed_wav):
        if os.path.lexists(link) and (not link.is_symlink() or link.resolve() != source):
            raise RuntimeError(f'Unexpected existing audio path: {link}')
    for path, data in pending:
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.validated_exit_', delete=False) as out:
                temporary = Path(out.name)
                out.write(data)
                out.flush()
                os.fsync(out.fileno())
            temporary.chmod(stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644)
            os.replace(temporary, path)
            print(f'Applied {path}')
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()
    for link, destination in ((build_wav, source), (installed_wav, build_wav)):
        if not os.path.lexists(link):
            link.symlink_to(destination)
    assert digest(installed_wav.read_bytes()) == expected[str(wav)]
    (ROOT/'applied.json').write_text(json.dumps({
        str(TARGET/name):digest((TARGET/name).read_bytes()) for name in expected
    },indent=2)+'\n')
    print(f'Ready {installed_wav}')


if __name__ == '__main__':
    main()
