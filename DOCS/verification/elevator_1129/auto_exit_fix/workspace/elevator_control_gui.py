#!/usr/bin/env python3
"""kuwa_ws2 desktop controls. ROS operations use the bundle's existing commands."""
import json
import hashlib
import shlex
import sys
import os
from datetime import datetime
from zoneinfo import ZoneInfo
import yaml
from pathlib import Path
from PySide6.QtCore import QProcess, QTimer
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QGroupBox, QPushButton, QLabel, QPlainTextEdit, QMessageBox,
    QScrollArea, QSizePolicy, QComboBox, QInputDialog, QFileDialog)
from elevator_gui_style import STYLE

ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
from configure import profile_paths
from new_profile import create as create_profile


class ElevatorControl(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('エレベータ実機ツール — kuwa_ws2')
        self.setStyleSheet(STYLE)
        self.resize(1100, 790)
        config = yaml.safe_load(profile_paths()['entry.local.yaml'].read_text())
        self.auto_exit = config['elevator_entry_map_diff']['ros__parameters'].get('lift_auto_exit_after_stop_open', False)
        self.exit_mode=config['elevator_entry_map_diff']['ros__parameters'].get('arrival_exit_mode','auto')
        self.mock_mode=yaml.safe_load(profile_paths()['site.yaml'].read_text()).get('stationary_mock_elevator',False)
        self.processes = {}
        self.tools = []
        self.live_state = None
        self.last_update = '未受信'
        self.process_results = {}
        panel = QWidget(objectName='page')
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        self.setCentralWidget(scroll)
        layout = QVBoxLayout(panel)
        layout.addWidget(QLabel('エレベータ操作 · kuwa_ws2', objectName='heading'))
        self.environment_label=QLabel('環境設定を選んで確認してください',objectName='subtitle')
        layout.addWidget(self.environment_label)
        overview = QGroupBox('起動状況')
        overview_box = QVBoxLayout(overview)
        row = QHBoxLayout()
        self.runtime_labels = {}
        for key in ('control', 'record', 'sensors'):
            label = QLabel()
            label.setWordWrap(True)
            label.setMinimumWidth(220)
            row.addWidget(label, 1)
            self.runtime_labels[key] = label
        overview_box.addLayout(row)
        self.update_status = QLabel('状態確認：未受信（5秒ごとに自動更新）')
        overview_box.addWidget(self.update_status)
        overview_box.addWidget(QLabel('記録の起動状況は、この画面から開始したrosbagが対象です。周辺ツールは別ウィンドウで開きます。'))
        layout.addWidget(overview)
        columns = QHBoxLayout()
        layout.addLayout(columns)
        left, right = QVBoxLayout(), QVBoxLayout()
        columns.addLayout(left, 4)
        columns.addLayout(right, 6)
        settings = QGroupBox('1  設定を確認')
        box = QVBoxLayout(settings)
        self.profile_selector=QComboBox()
        self.profile_selector.addItems(['current']+sorted(p.name for p in (ROOT/'config/profiles').glob('*') if p.is_dir()))
        saved_rviz_profile = ROOT/'records/rviz_profile.txt'
        saved_name = saved_rviz_profile.read_text().strip() if saved_rviz_profile.is_file() else 'current'
        initial_name = os.environ.get('ELEVATOR_PROFILE', saved_name)
        if self.profile_selector.findText(initial_name) < 0:
            initial_name = 'current'
        self.profile_selector.setCurrentText(initial_name)
        self.save_rviz_profile(self.profile_selector.currentText())
        self.profile_selector.currentTextChanged.connect(self.select_profile)
        box.addWidget(QLabel('環境設定（制御・記録の起動前に選択）'))
        box.addWidget(self.profile_selector)
        self.create_profile_button=self.button(box, '模擬エレベータ用の環境設定を作成', self.create_mock_profile)
        self.choose_map_button=self.button(box, '到着地図YAMLを選ぶ', self.choose_arrival_map)
        self.map_status=QLabel()
        self.map_status.setWordWrap(True)
        box.addWidget(self.map_status)
        self.config_status = QLabel()
        self.config_status.setWordWrap(True)
        box.addWidget(self.config_status)
        self.button(box, '設定をチェック', self.check)
        self.button(box, '地図・かご・ドア設定を開く', lambda: self.open_file(profile_paths()['entry.local.yaml']))
        self.bank_config_button=self.button(box, '複数基の座標・到着経路対応を開く', self.open_bank_config)
        self.button(box, '到着側の地図・かご設定を開く', lambda: self.open_file(profile_paths()['arrival.local.yaml']))
        self.button(box, 'IMU設定を開く', lambda: self.open_file(profile_paths()['imu.local.yaml']))
        left.addWidget(settings)
        tools = QGroupBox('2  周辺ツールを開く')
        box = QVBoxLayout(tools)
        self.button(box, 'ココちゃんランチャー2', self.launcher)
        self.button(box, 'RViz：ドア・かご・候補を表示', self.rviz)
        self.button(box, '音声テスト：ドア検出中を再生',
            lambda: self.launch('voice_test', 'aplay -D default '+shlex.quote(str(ROOT/'src/elevator_space_navigation/audio/door_detecting.wav'))))
        self.observer_start = self.button(box, '複数基のドア観測ノードを起動（走行なし）',
            lambda: self.launch('observe', 'exec bash bash/observe_bank.sh'))
        self.observer_end = self.button(box, 'ドア観測ノードを終了',
            lambda: self.interrupt('observe'))
        self.observer_status = QLabel()
        box.addWidget(self.observer_status)
        self.button(box, 'IMU波形を見る・rosbagを記録', lambda: self.detached('/bin/bash', [str(ROOT/'bash/imu_viewer.sh')]))
        self.record_start = self.button(box, 'ROS bag記録を開始', lambda: self.launch('record', 'exec bash bash/record.sh'))
        self.record_start.setToolTip('ココちゃんランチャーと同じ記録内容＋エレベーターの状態・マーカー・領域割合をMCAPに保存')
        self.record_end = self.button(box, '記録を停止して保存', lambda: self.interrupt('record'))
        self.button(box, '使い方を開く', lambda: self.open_file('LOCAL_SETUP.md'))
        left.addWidget(tools)
        left.addStretch()
        operations = QGroupBox('3  入室・退室を操作')
        box = QVBoxLayout(operations)
        note = QLabel('①制御起動後、選択環境のwaypointまたは②で開始します。\nIMUは階を識別しません。現地では③で目的階を確認してください。\n入退室の走行中はドア再判定だけでは停止しません。')
        note.setWordWrap(True)
        note.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        box.addWidget(note)
        self.status = QLabel('制御ノード：未起動 / 状態未受信', objectName='status')
        self.status.setWordWrap(True)
        box.addWidget(self.status)
        self.control_start = self.button(box, '① 制御ノードを起動（waypoint待機）', self.start, 'primary')
        self.button(box, '② 手動で入室開始', lambda: self.terminal('start'))
        self.confirm_floor_button=self.button(box, '③ 目的階への到着を確認', lambda: self.terminal('confirm-floor'))
        self.release_exit_button=self.button(box, '④ 地図・退出目標を確認して退出を許可', lambda: self.terminal('release-exit'))
        self.button(box, '停止要求', self.stop, 'stop')
        self.button(box, '停止後にキー操作へ切替', lambda: self.terminal('takeover'))
        self.button(box, '状態を更新', self.poll)
        self.control_end = self.button(box, '制御ノードを終了', lambda: self.interrupt('control'))
        right.addWidget(operations)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1500)
        right.addWidget(self.log, 1)
        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self.poll)
        self.poll_timer.start(5000)
        self.refresh_runtime()
        self.check()
        QTimer.singleShot(0, self.poll)

    @staticmethod
    def save_rviz_profile(name):
        selection = ROOT/'records/rviz_profile.txt'
        selection.parent.mkdir(parents=True, exist_ok=True)
        temporary = selection.with_suffix('.tmp')
        temporary.write_text(name + '\n')
        temporary.replace(selection)

    def select_profile(self,name):
        os.environ['ELEVATOR_PROFILE']=name
        self.save_rviz_profile(name)
        self.live_state=None
        self.config_ready=False
        self.observer_ready=False
        config=yaml.safe_load(profile_paths()['entry.local.yaml'].read_text())
        self.auto_exit=config['elevator_entry_map_diff']['ros__parameters'].get('lift_auto_exit_after_stop_open',False)
        self.exit_mode=config['elevator_entry_map_diff']['ros__parameters'].get('arrival_exit_mode','auto')
        self.mock_mode=yaml.safe_load(profile_paths()['site.yaml'].read_text()).get('stationary_mock_elevator',False)
        self.show_maps()
        self.refresh_runtime()
        self.check()

    def show_maps(self):
        entry=yaml.safe_load(profile_paths()['entry.local.yaml'].read_text())['elevator_entry_map_diff']['ros__parameters']
        arrival=profile_paths()['arrival.local.yaml']
        geometry=yaml.safe_load(arrival.read_text()).get('arrival_geometry',{}) if arrival.is_file() else {}
        target=(geometry.get('map_yaml_path') if entry.get('switch_map_before_exit') else
                entry.get('exit_map_yaml_path') if entry.get('switch_map_after_exit') else None)
        self.map_status.setText('使用地図: '+str(entry.get('map_yaml_path') or '未設定')+
            ('\n切替先地図: '+str(target or '未設定') if target is not None else '\n地図切替なし'))

    def create_mock_profile(self):
        name,ok=QInputDialog.getText(self,'模擬エレベータ用設定','新しい環境名（英数字・_・-）:',text='mock_elevator')
        if not ok:return
        try:
            folder=create_profile(name.strip(),source=self.profile_selector.currentText())
            arrival_file=folder/'arrival.local.yaml'
            arrival=yaml.safe_load(arrival_file.read_text())
            arrival['arrival_geometry']['map_yaml_path']=None
            arrival_file.write_text(yaml.safe_dump(arrival,allow_unicode=True,sort_keys=False))
            site_file=folder/'site.yaml'
            site=yaml.safe_load(site_file.read_text())
            site['measurements_reviewed']=False
            site_file.write_text(yaml.safe_dump(site,allow_unicode=True,sort_keys=False))
        except (ValueError,OSError,KeyError) as exc:
            QMessageBox.warning(self,'作成できません',str(exc));return
        self.profile_selector.addItem(name.strip())
        self.profile_selector.setCurrentText(name.strip())
        QMessageBox.information(self,'設定を作成しました',
            f'{folder}\n到着地図とドア・かご座標を設定してください。設定チェックに通るまで制御は起動できません。')

    def choose_arrival_map(self):
        initial=str(Path('/home/koko-chan-nuc/robotbase_ws_renya/maps_waypoints/maps'))
        path,_=QFileDialog.getOpenFileName(self,'到着地図を選択',initial,'地図YAML (*.yaml *.yml)')
        if not path:return
        try:
            from configure import map_file
            map_file(path)
            arrival_file=profile_paths()['arrival.local.yaml']
            arrival=yaml.safe_load(arrival_file.read_text())
            arrival['arrival_geometry']['map_yaml_path']=path
            arrival_file.write_text(yaml.safe_dump(arrival,allow_unicode=True,sort_keys=False))
            entry_file=profile_paths()['entry.local.yaml']
            cfg=yaml.safe_load(entry_file.read_text())
            entry=cfg['elevator_entry_map_diff']['ros__parameters']
            site_file=profile_paths()['site.yaml']
            site=yaml.safe_load(site_file.read_text())
            if site.get('stationary_mock_elevator'):
                entry['map_yaml_path']=path
                site['mock_geometry_reviewed']=False
            else:
                entry['exit_map_yaml_path']=path
            entry_file.write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
            site['measurements_reviewed']=False
            site_file.write_text(yaml.safe_dump(site,allow_unicode=True,sort_keys=False))
            self.config_ready=False
            self.refresh_runtime()
            self.show_maps()
            self.check()
        except (ValueError,OSError,KeyError) as exc:
            QMessageBox.warning(self,'地図を選択できません',str(exc))

    def button(self, box, label, callback, style=None):
        button = QPushButton(label)
        if style:
            button.setObjectName(style)
        button.clicked.connect(callback)
        box.addWidget(button)
        return button

    def refresh_runtime(self):
        def running(key):
            process = self.processes.get(key)
            return bool(process and process.state() != QProcess.NotRunning)
        control, record, observe = running('control'), running('record'), running('observe')
        live = self.live_state is not None
        control_problem = False
        if live:
            active_profile = self.running_profile(self.live_state)
            source = 'この画面から起動' if control else '別画面で起動済み'
            control_text = f'起動済み（{source}） / 環境: {active_profile or "不明"}'
            if active_profile and active_profile != self.profile_selector.currentText():
                control_text += '\n選択環境と異なります'
                control_problem = True
            elif self.bank_config_changed(self.live_state):
                control_text += '\n複数基設定の変更後です。再起動が必要'
                control_problem = True
        else:
            control_text = 'プロセス起動中・状態未確認' if control else self.process_results.get('control', '未起動／状態未受信')
        self.set_runtime('control', '制御ノード', control_text,
                         'waiting' if control_problem else 'ok' if live else 'waiting' if control else 'idle')
        self.set_runtime('record', 'ROS bag記録', '記録プロセス起動中' if record else self.process_results.get('record', '停止中'), 'ok' if record else 'idle')
        if live:
            state = self.live_state
            health = (state.get('safety') or {}).get('inputs') or {}
            checks = (state.get('startup') or {}).get('checks') or {}
            parts = []
            for title, key in (('LiDAR', 'scan'), ('自己位置', 'pose')):
                parts.append(title + '：' + ('受信正常' if health.get(key, {}).get('valid') is True else '未確認／古い'))
            for title, key in (('IMU', 'imu'), ('Nav2', 'nav_server')):
                if key=='imu' and self.mock_mode:
                    parts.append('IMU：地上模擬かごでは使用しません')
                    continue
                parts.append(title + '：' + ('準備OK' if checks.get(key) is True else '準備未確認'))
            self.set_runtime('sensors', 'センサー・Nav2', '\n'.join(parts), 'ok' if all(health.get(k, {}).get('valid') is True for k in ('scan','pose')) and all(checks.get(k) is True for k in (('nav_server',) if self.mock_mode else ('imu','nav_server'))) else 'waiting')
        else:
            self.set_runtime('sensors', 'センサー・Nav2', '状態未受信のため稼働未確認', 'idle')
        self.control_start.setEnabled(not control and not live and not observe and getattr(self,'config_ready',False))
        self.control_end.setEnabled(control)
        bank_mode = yaml.safe_load(profile_paths()['site.yaml'].read_text()).get('elevator_mode') == 'bank'
        trial_mode = yaml.safe_load(profile_paths()['site.yaml'].read_text()).get('allow_unreviewed_trial') is True
        self.control_start.setText('① 制御ノードを起動（複数基試験・waypoint待機）'
                                   if bank_mode and trial_mode else '① 制御ノードを起動（waypoint待機）')
        self.observer_start.setVisible(bank_mode)
        self.observer_end.setVisible(bank_mode)
        self.observer_status.setVisible(bank_mode)
        self.observer_start.setEnabled(bank_mode and getattr(self,'observer_ready',False)
                                       and not observe and not control and not live)
        self.observer_end.setEnabled(observe)
        self.observer_status.setText('ドア観測: 起動中' if observe else
            self.process_results.get('observe', 'ドア観測: 停止中'))
        self.record_start.setEnabled(not record)
        self.record_end.setEnabled(record)
        self.profile_selector.setEnabled(not control and not record and not observe and not live)
        self.create_profile_button.setEnabled(not control and not record and not observe and not live)
        self.choose_map_button.setEnabled(not control and not record and not observe and not live and self.profile_selector.currentText()!='current')
        self.bank_config_button.setVisible(bank_mode)
        self.confirm_floor_button.setEnabled(not self.auto_exit and live and self.live_state.get('phase')=='WAIT_DESTINATION')
        self.release_exit_button.setEnabled(self.exit_mode=='manual' and live and self.live_state.get('phase')=='ARRIVAL_HOLD')
        self.update_status.setText('最終受信：' + self.last_update + ' ／ 5秒ごとに自動確認')

    @staticmethod
    def running_profile(state):
        manifest_path = state.get('run_manifest_path')
        if manifest_path:
            try:
                return json.loads(Path(manifest_path).read_text()).get('profile')
            except (OSError, ValueError, TypeError):
                pass
        return None

    @staticmethod
    def bank_config_changed(state):
        manifest_path = state.get('run_manifest_path')
        if not manifest_path:
            return False
        try:
            manifest = json.loads(Path(manifest_path).read_text())
            bank_file = manifest.get('effective_entry', {}).get('elevator_bank_config')
            if not bank_file:
                return False
            recorded = manifest['files'][str(Path(bank_file).resolve())]['sha256']
            return hashlib.sha256(Path(bank_file).read_bytes()).hexdigest() != recorded
        except (OSError, ValueError, KeyError, TypeError):
            return False

    def set_runtime(self, key, title, text, level):
        label = self.runtime_labels[key]
        label.setText(title + '\n' + text)
        label.setProperty('runtime', level)
        label.style().unpolish(label)
        label.style().polish(label)

    def command(self, command):
        return ('cd '+shlex.quote(str(ROOT))+' && export ELEVATOR_PROFILE='+shlex.quote(self.profile_selector.currentText())
                +' && source bash/env.sh && '+command)

    def launch(self, key, command):
        old = self.processes.get(key)
        if old and old.state() != QProcess.NotRunning:
            return
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.log.appendPlainText(bytes(process.readAllStandardOutput()).decode(errors='replace').rstrip()))
        def finished(code, _):
            if key == 'record':
                self.process_results[key] = {0: '保存完了（必要データ確認済み）',
                    3: '保存済み・マーカー／割合の収録不足',
                    4: '保存済み・収録内容の確認失敗'}.get(code, f'記録・保存失敗（コード {code}）')
            else:
                self.process_results[key] = '終了' if code == 0 else f'終了（コード {code}）'
            self.log.appendPlainText(f'{key}: 終了コード {code}')
            self.refresh_runtime()
        process.finished.connect(finished)
        process.stateChanged.connect(lambda _: self.refresh_runtime())
        def failed(error):
            self.process_results[key] = '起動失敗' if error == QProcess.FailedToStart else 'プロセスエラー'
            self.log.appendPlainText(f'{key}: {process.errorString()}')
            self.refresh_runtime()
        process.errorOccurred.connect(failed)
        self.processes[key] = process
        process.start('/bin/bash', ['-c', self.command(command)])

    def detached(self, program, args):
        process = QProcess(self)
        if not process.startDetached(program, args)[0]:
            QMessageBox.warning(self, '起動失敗', program)

    def open_file(self, name):
        self.detached('/usr/bin/xdg-open', [str(ROOT/name)])

    def open_bank_config(self):
        source=profile_paths()['entry.local.yaml']
        entry=yaml.safe_load(source.read_text())['elevator_entry_map_diff']['ros__parameters']
        bank=entry.get('elevator_bank_config')
        if bank:
            path=Path(bank).expanduser()
            self.open_file(path if path.is_absolute() else source.parent/path)

    def launcher(self):
        site=yaml.safe_load(profile_paths()['site.yaml'].read_text())
        script=Path(site['robot_workspace']).expanduser()/'bash/start_launcher2.sh'
        self.detached('/usr/bin/env', [
            'ELEVATOR_PROFILE='+self.profile_selector.currentText(),
            '/bin/bash', str(script)])

    def rviz(self):
        self.save_rviz_profile(self.profile_selector.currentText())
        self.detached('/bin/bash', ['-c', self.command('exec bash bash/rviz_elevator.sh')])

    def start(self):
        prompt = '選択環境: '+self.profile_selector.currentText()+'\nセンサー・駆動・AMCL・Nav2を起動済みですか？\nwaypointから開始要求が来ると走行します。\n従来のkuwa_wsの制御ノードは終了してください。'
        site=yaml.safe_load(profile_paths()['site.yaml'].read_text())
        if site.get('allow_unreviewed_trial') is True:
            prompt += '\n未実測の複数基座標・到着地図を使う試験です。現地のドア位置・退避先・停止手段を確認してください。'
        if self.mock_mode:
            prompt += '\n1119eleをNav2に読み込み、模擬かごの位置・ドア開閉を確認してください。IMU昇降判定なしで再開扉後に退室します。'
        if self.auto_exit:
            prompt += '\nIMU停止と停止後の開扉を確認すると、承認操作なしで自動退出します。'
        if QMessageBox.question(self, '制御を起動', prompt) == QMessageBox.Yes:
            self.launch('control', 'exec bash bash/start.sh')

    def terminal(self, action):
        # Existing command validates live state and asks START/EXIT on a real terminal.
        command = self.command('bash bash/operate.sh '+shlex.quote(action))
        command += '; result=$?; printf "\\n終了コード: %s\\n" "$result"; read -r -p "Enterで閉じる" answer'
        self.detached('/usr/bin/gnome-terminal', ['--', '/bin/bash', '-c', command])

    def stop(self):
        self.launch('stop', 'exec bash bash/operate.sh stop')

    def interrupt(self, key):
        process = self.processes.get(key)
        if process and process.state() != QProcess.NotRunning:
            if key == 'control' and QMessageBox.question(self, '終了確認', '車体の停止を確認しましたか？\n必要なら先に停止要求を送信してください。') != QMessageBox.Yes:
                return
            import os, signal
            pid = process.processId()
            if pid > 0:
                try:
                    os.kill(pid, signal.SIGINT)
                    self.process_results[key] = '終了要求中'
                    self.log.appendPlainText(f'{key}: 終了要求を送信しました')
                except ProcessLookupError:
                    pass

    def check(self):
        self.check_sequence=getattr(self,'check_sequence',0)+1
        sequence=self.check_sequence
        site=yaml.safe_load(profile_paths()['site.yaml'].read_text())
        self.observer_ready=False
        draft=(site.get('measurements_reviewed') is not True
               and not site.get('stationary_mock_elevator',False)
               and not site.get('allow_unreviewed_trial',False))
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        def finish(code, _):
            if sequence!=self.check_sequence:
                process.deleteLater()
                return
            text = bytes(process.readAllStandardOutput()).decode(errors='replace').strip()
            if code == 0 and site.get('elevator_mode') == 'bank':
                source = profile_paths()['entry.local.yaml']
                entry = yaml.safe_load(source.read_text())['elevator_entry_map_diff']['ros__parameters']
                bank_path = Path(entry['elevator_bank_config']).expanduser()
                if not bank_path.is_absolute():
                    bank_path = source.parent / bank_path
                count = len(yaml.safe_load(bank_path.read_text())['elevators'])
                text = f'{count}基のドア観測設定: ' + text
            self.config_status.setText(text if text else f'設定チェック終了: {code}')
            self.config_ready=code==0 and not draft
            self.observer_ready=code==0 and site.get('elevator_mode')=='bank'
            cfg=yaml.safe_load(profile_paths()['entry.local.yaml'].read_text())['elevator_entry_map_diff']['ros__parameters']
            self.show_maps()
            self.environment_label.setText('環境: '+self.profile_selector.currentText()+' / 退出: '+cfg.get('arrival_exit_mode','auto')+' / '+('IMU停止＋開扉で自動許可（階識別なし）' if cfg.get('lift_auto_exit_after_stop_open') else '目的階は人が確認'))
            self.refresh_runtime()
            process.deleteLater()
        process.finished.connect(finish)
        process.start('/usr/bin/python3', [str(ROOT/'tools/configure.py'), 'draft-check' if draft else 'check'])

    def poll(self):
        if getattr(self, 'poll_process', None) and self.poll_process.state() != QProcess.NotRunning:
            return
        process = QProcess(self)
        selected=self.profile_selector.currentText()
        self.poll_process = process
        process.setProcessChannelMode(QProcess.MergedChannels)
        def finish(code, _):
            if selected!=self.profile_selector.currentText():
                process.deleteLater();self.poll_process=None
                return
            text = bytes(process.readAllStandardOutput()).decode(errors='replace').strip()
            try:
                state = json.loads(text)
                if code != 0 or not isinstance(state, dict) or not state.get('phase'):
                    raise ValueError('制御状態を確認できません')
                active_profile = self.running_profile(state)
                own_control = self.processes.get('control')
                if (active_profile and (own_control is None or own_control.state() == QProcess.NotRunning)
                        and self.profile_selector.findText(active_profile) >= 0
                        and self.profile_selector.currentText() != active_profile):
                    self.profile_selector.setCurrentText(active_profile)
                self.live_state = state
                self.last_update = datetime.now(ZoneInfo('Asia/Tokyo')).strftime('%H:%M:%S')
                cycle = state.get('lift_cycle') or {}
                safety = state.get('safety') or {}
                label = f"状態: {state.get('phase', '?')}\nドア領域: {safety.get('doorway_region', '?')} / 停止保持: {safety.get('stop_latched', '?')}\nIMU: {cycle.get('packet_state', '?')}"
                if state.get('arrival_map_stage'):
                    label += f"\n到着側地図・初期位置: {state['arrival_map_stage']}"
                if state.get('map_switch_stage'):
                    label += f"\n退出後の地図切替: {state['map_switch_stage']}"
                if state.get('exit_map_wait_reasons'):
                    label += '\n退出後切替の待機理由: '+', '.join(state['exit_map_wait_reasons'])
                if state.get('arrival_wait_reasons'):
                    label += '\n待機理由: '+', '.join(state['arrival_wait_reasons'])
                if state.get('arrival_exit_preview'):
                    label += '\n退出目標（未送信の表示を含む）: '+json.dumps(state['arrival_exit_preview'],ensure_ascii=False)
                if state.get('status'):
                    label += '\n' + str(state['status'])
                if safety.get('reason'):
                    label += '\n停止理由: ' + str(safety['reason'])
                if cycle.get('phase') in ('WAIT_LIFT_START', 'WAIT_LIFT_STOP') and cycle.get('exit_door_after_stop'):
                    label += '\nIMU昇降・停止確認中（退出側のドア判定は待機）'
                if cycle.get('phase') == 'WAIT_DESTINATION':
                    label += ('\n停止確認後の新しい開扉を待機：条件成立で自動退出'
                              if cycle.get('auto_exit_after_stop_open') else '\n退出承認待ち：③から EXIT と入力')
                self.status.setText(label)
            except (ValueError, AttributeError):
                self.live_state = None
                self.status.setText('状態未受信：制御ノードとDomainを確認\n'+text[-200:])
            self.refresh_runtime()
            process.deleteLater()
            self.poll_process = None
        process.finished.connect(finish)
        process.start('/bin/bash', ['-c', self.command('exec bash bash/operate.sh status')])

    def closeEvent(self, event):
        active = [key for key, process in self.processes.items() if process.state() != QProcess.NotRunning]
        if active:
            QMessageBox.information(self, '起動中', '先に停止を確認して、制御ノードと記録を終了してください。\n起動中: '+', '.join(active))
            event.ignore()
            return
        self.poll_timer.stop()
        if getattr(self, 'poll_process', None) and self.poll_process.state() != QProcess.NotRunning:
            self.poll_process.kill()
            self.poll_process.waitForFinished(1000)
        event.accept()


if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = ElevatorControl()
    window.show()
    sys.exit(app.exec())
