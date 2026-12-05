"""Check cold listener startup across bag phases and missing input streams."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path

from check_tf import startup_check

ROOT = Path(__file__).resolve().parent


def main():
    starts = [1796376360. + i * .25 for i in range(80)]
    with redirect_stdout(io.StringIO()):
        normal = [startup_check('1204_1', start) for start in starts]
        missing = [startup_check('1204_1', 1796376378., outage=kind)
                   for kind in ('map_tf', 'odom_tf', 'scan')]
    summary = dict(
        normal_windows=len(normal), normal_ready=sum(r['ready'] for r in normal),
        normal_min_sec=min(r['elapsed_sec'] for r in normal),
        normal_max_sec=max(r['elapsed_sec'] for r in normal),
        input_outage_checks=missing, normal_results=normal)
    (ROOT / 'review_checks.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    assert all(r['ready'] and r['stop_released'] for r in normal)
    assert all(not r['ready'] and not r['stop_released'] for r in missing)
    print(f"Cold listener startup: {len(normal)}/{len(normal)} ready; "
          f"{summary['normal_min_sec']:.3f}-{summary['normal_max_sec']:.3f} sec")
    print('Missing map TF / odom TF / scan: all timed out without releasing stop')


if __name__ == '__main__':
    main()
