"""Read 1204_3 offline and distinguish bank approach from cabin entry."""
from collections import Counter
from datetime import datetime
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
BAG = Path('/home/koko-chan-nuc/rosbag2_data/1204_3')


def main():
    spec = importlib.util.spec_from_file_location(
        'day_analysis', WORKSPACE / 'DOCS/verification/elevator_1129/day_review/analyze_day.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    summary, records = module.analyze(BAG)
    events = [r for r in records if r['topic'] == '/elevator_safety_events'
              and r['value']['event'] != 'watchdog_sample']
    began = next(r['value']['stamp_ros'] for r in events
                 if r['value']['event'] == 'bank_yield_requested')
    end = next(r['value']['stamp_ros'] for r in events
               if r['value']['event'] == 'shutdown_requested')
    findings = dict(events=events, yield_wait_sec=end-began,
                    navigation_modes=dict(Counter(r['value'].get('mode') for r in events
                                                  if r['value']['event'] == 'nav_requested')),
                    doors_while_yielding={})
    for index in (2, 3):
        rows = [r for r in records if r['topic'] == f'/elevator_bank/door_ev{index}'
                and began <= datetime.fromisoformat(r['jst']).timestamp() <= end]
        findings['doors_while_yielding'][index] = dict(
            count=len(rows), raw_counts=dict(Counter(r['value'].split(',')[0] for r in rows)),
            confirmed_open=sum('confirmed_open=1' in r['value'] for r in rows),
            invalid_inputs=sum('inputs_valid=0' in r['value'] for r in rows))
    for name, data in (('summary', summary), ('records', records), ('findings', findings)):
        (ROOT / f'{name}.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    print('Navigation modes:', findings['navigation_modes'])
    print('Yield wait seconds:', findings['yield_wait_sec'])
    print('Doors during yield:', findings['doors_while_yielding'])


if __name__ == '__main__':
    main()
