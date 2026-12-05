"""GUI recorder: launcher topics/options plus elevator diagnostics, with save checks."""
import json
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from datetime import datetime
from zoneinfo import ZoneInfo

from configure import ROOT, snapshot
from recording_profile import record_command, recording_profile
from bag_content_check import check_bag_content


def prepare_run(root, profile, manifest):
    records = Path(root) / 'records'
    records.mkdir(parents=True, exist_ok=True)
    prefix = datetime.now(ZoneInfo('Asia/Tokyo')).strftime('%Y%m%d_%H%M%S_')
    run = Path(tempfile.mkdtemp(prefix=prefix, dir=records))
    storage = run / 'rosbag_mcap.yaml'
    qos = run / 'record_qos.yaml'
    shutil.copyfile(profile['launcher']['storage_config'], storage)
    shutil.copyfile(profile['qos_config'], qos)
    command = record_command(profile, run / 'bag', storage, qos)
    manifest = dict(manifest, recording=dict(profile, command=command))
    (run / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    (run / 'recording_topics.txt').write_text('\n'.join(profile['topics']) + '\n')
    return run, command


def record_and_finalize(run, command, finalizer):
    """Forward one save request and wait for the writer and finalizer to exit."""
    run = Path(run)
    child = None
    stop_requested = False
    forwarded = False

    def request_save(_signum, _frame):
        nonlocal stop_requested, forwarded
        stop_requested = True
        if child is not None and not forwarded and child.poll() is None:
            forwarded = True
            try:
                child.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass

    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    previous = {s: signal.signal(s, request_save) for s in signals}
    recorder_code = None
    finalizer_code = None
    content_check = None
    error = None
    log_path = run / 'recording.log'
    try:
        with log_path.open('a') as log:
            try:
                # Separate the writer from GUI/terminal signals; only the owner
                # sends SIGINT. Saving has no automatic SIGKILL deadline.
                child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
                if stop_requested:
                    request_save(None, None)
                recorder_code = child.wait()
                child = None
                finalizer_code = subprocess.run(
                    [sys.executable, str(finalizer), str(run / 'bag')],
                    stdout=log, stderr=subprocess.STDOUT, check=False).returncode
                if finalizer_code == 0:
                    try:
                        content_check = check_bag_content(run / 'bag')
                    except Exception as exc:
                        content_check = dict(complete=False, error=str(exc))
                    log.write('収録内容の確認: ' + json.dumps(content_check, ensure_ascii=False) + '\n')
            except OSError as exc:
                error = str(exc)
                log.write(error + '\n')
    finally:
        for s, handler in previous.items():
            signal.signal(s, handler)
    saved = finalizer_code == 0
    content_verified = bool(content_check and content_check['complete'])
    result = dict(recorder_exit_code=recorder_code, finalizer_exit_code=finalizer_code,
                  save_verified=saved, content_verified=content_verified, content_check=content_check,
                  stop_requested=stop_requested, error=error)
    (run / 'record_result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    if recorder_code == 0 and saved and content_verified:
        print('保存が完了しました（マーカー・割合の収録確認済み）: ' + str(run / 'bag'), flush=True)
        return 0
    if recorder_code == 0 and saved:
        if content_check.get('error'):
            print('ファイル保存済み・内容確認失敗: ' + str(run / 'record_result.json'), flush=True)
            return 4
        missing = content_check['missing_topics'] + content_check['no_usable_data_topics']
        print('ファイル保存済み・収録不足: ' + ', '.join(missing)
              + '\n収録件数: ' + str(run / 'record_result.json'), flush=True)
        return 3
    print('記録または保存確認に失敗しました。ログを確認してください: ' + str(log_path),
          file=sys.stderr, flush=True)
    return 1


def main():
    try:
        profile = recording_profile(ROOT)
        run, command = prepare_run(ROOT, profile, snapshot(ROOT))
        print(f'記録先: {run / "bag"}\nランチャーと共通: {len(profile["launcher"]["topics"])} topics / '
              f'追加: {len(profile["elevator_additional_topics"])} topics\n'
              f'記録設定: {run / "manifest.json"}\n記録ログ: {run / "recording.log"}', flush=True)
        return record_and_finalize(run, command, profile['launcher']['finalizer'])
    except (ValueError, KeyError, OSError, TypeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
