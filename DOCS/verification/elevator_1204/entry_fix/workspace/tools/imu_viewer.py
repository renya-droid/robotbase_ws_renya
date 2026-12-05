#!/usr/bin/env python3
"""Read-only live IMU plots; optional standalone monitor and dedicated recorder."""
from collections import deque
from pathlib import Path
import json
import math
import os
import signal
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from PySide6.QtCore import Qt, QTimer, QProcess
from PySide6.QtGui import QPainter, QColor, QPen
from PySide6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QPlainTextEdit, QMessageBox, QGroupBox, QScrollArea)
from elevator_imu_monitor.detector import vertical_acceleration

ROOT = Path(__file__).resolve().parents[1]
COLORS = ['#d63c4a', '#298845', '#216fca']


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


class Plot(QWidget):
    def __init__(self, title, names, thresholds=()):
        super().__init__()
        self.title, self.names, self.thresholds = title, names, thresholds
        self.samples = deque(maxlen=6000)
        self.setMinimumHeight(180)

    def add(self, timestamp, values):
        self.samples.append((timestamp, values))

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor('#ffffff'))
        p.setPen(QColor('#243449'))
        p.drawText(10, 20, self.title+' [m/s²]   '+', '.join(self.names)+'   直近60秒')
        now = time.monotonic()
        samples = [(t, v) for t, v in self.samples if now-60 <= t <= now]
        values = [v for _, row in samples for v in row if finite(v)] + list(self.thresholds)
        lo, hi = (min(values), max(values)) if values else (-1., 1.)
        span = max(hi-lo, .2)
        lo, hi = lo-span*.15, hi+span*.15
        x0, y0, width, height = 62., 34., max(1., self.width()-80.), max(1., self.height()-58.)
        def xy(t, value):
            return x0+(t-now+60)/60*width, y0+(hi-value)/(hi-lo)*height
        p.setPen(QColor('#c6cfda'))
        p.drawRect(int(x0), int(y0), int(width), int(height))
        p.drawText(2, int(y0+12), f'{hi:.2f}')
        p.drawText(2, int(y0+height), f'{lo:.2f}')
        for threshold in self.thresholds:
            _, y = xy(now, threshold)
            p.setPen(QPen(QColor('#8995a5'), 1, Qt.DashLine))
            p.drawLine(int(x0), int(y), int(x0+width), int(y))
        for index, name in enumerate(self.names):
            p.setPen(QPen(QColor(COLORS[index % len(COLORS)]), 1.5))
            previous = None
            for t, row in samples:
                value = row[index]
                if not finite(value):
                    previous = None
                    continue
                x, y = xy(t, value)
                if previous and t-previous[2] <= 1.:
                    p.drawLine(int(previous[0]), int(previous[1]), int(x), int(y))
                previous = (x, y, t)
            p.drawText(int(x0+index*160), self.height()-5, name)
        p.end()


class Observer(Node):
    def __init__(self, window, config):
        super().__init__('imu_waveform_viewer_'+str(os.getpid()))
        self.window = window
        self.use_orientation = config.get('use_orientation', True)
        self.axis, self.sign = config.get('vertical_axis', 'z'), config.get('vertical_sign', 1.)
        self.raw_received = self.state_received = None
        self.last_plot = 0.
        self.baseline = None
        self.state = {}
        self.sub_raw = self.create_subscription(Imu, config['imu_topic'], self.on_raw, qos_profile_sensor_data)
        self.sub_state = self.create_subscription(String, '/elevator_imu_monitor/state', self.on_state, 10)

    def on_raw(self, msg):
        now = time.monotonic()
        self.raw_received = now
        a, q = msg.linear_acceleration, msg.orientation
        raw = (a.x, a.y, a.z)
        try:
            if msg.linear_acceleration_covariance[0] < 0 or (self.use_orientation and msg.orientation_covariance[0] < 0):
                raise ValueError('加速度または姿勢がありません')
            v = vertical_acceleration(raw, (q.x,q.y,q.z,q.w) if self.use_orientation else None, self.axis, self.sign)
        except ValueError:
            v = None
        self.window.raw_text.setText('生加速度  X={:.3f}  Y={:.3f}  Z={:.3f} m/s²\n鉛直（重力込み）={} / frame={}'.format(*raw, f'{v:.3f}' if finite(v) else '無効', msg.header.frame_id))
        if now-self.last_plot >= .05:
            self.window.raw_plot.add(now, raw)
            residual = v-self.baseline if finite(v) and finite(self.baseline) else None
            self.window.vertical_plot.add(now, (residual, None))
            self.last_plot = now

    def on_state(self, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict):
                return
        except ValueError:
            return
        now = time.monotonic()
        self.state_received, self.state = now, state
        self.baseline = state.get('baseline_mps2') if state.get('calibrated') else None
        self.window.filtered_plot.add(now, (state.get('vertical_acceleration_mps2'),))
        label = state.get('state', '?')
        if label != getattr(self, 'last_state', None):
            self.window.log.appendPlainText(time.strftime('%H:%M:%S')+' '+label+' / '+str(state.get('reason', '')))
        self.last_state = label


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('IMU昇降確認 — kuwa_ws2（走行指令なし）')
        self.resize(1050, 950)
        from configure import profile_paths
        config = yaml.safe_load(profile_paths()['imu.local.yaml'].read_text())['elevator_imu_monitor']['ros__parameters']
        self.jobs = {}
        self.record_path = None
        self.record_started = None
        self.output_tail = {}
        outer = QVBoxLayout(self)
        scroll = QScrollArea();scroll.setWidgetResizable(True);outer.addWidget(scroll)
        content = QWidget();scroll.setWidget(content)
        layout = QVBoxLayout(content)
        layout.addWidget(QLabel('IMUの生加速度・基準差分・昇降判定を単独確認。実際に停止した状態で基準計測してください。'))
        layout.addWidget(QLabel('入力: '+config['imu_topic']+' / 判定: /elevator_imu_monitor/state'))
        row = QHBoxLayout();layout.addLayout(row)
        for label, callback in [('① IMU監視を起動', lambda: self.start_job('monitor','start_imu_monitor.sh')),
                                ('IMU監視を終了', lambda: self.stop_job('monitor'))]:
            b=QPushButton(label);b.clicked.connect(callback);row.addWidget(b)
        recording = QGroupBox('② 実験を記録する（IMU専用rosbag）')
        recording.setStyleSheet('QGroupBox { font-size: 16px; font-weight: bold; }')
        box = QVBoxLayout(recording)
        box.addWidget(QLabel('波形と判定が表示されたら「記録開始」。実験終了後に「停止して保存」を押してください。'))
        record_row = QHBoxLayout();box.addLayout(record_row)
        self.record_button = QPushButton('● 記録開始')
        self.record_button.setMinimumHeight(48)
        self.record_button.setStyleSheet('QPushButton { background: #b52d3b; color: white; font-size: 20px; font-weight: bold; padding: 8px; } QPushButton:disabled { background: #a5adb7; }')
        self.record_button.clicked.connect(lambda: self.start_job('record','record_imu.sh'))
        self.save_button = QPushButton('■ 停止して保存')
        self.save_button.setMinimumHeight(48);self.save_button.setEnabled(False)
        self.save_button.clicked.connect(lambda: self.stop_job('record'))
        record_row.addWidget(self.record_button);record_row.addWidget(self.save_button)
        self.record_status = QLabel('未記録 — 赤い「記録開始」ボタンを押してください')
        self.record_status.setWordWrap(True);box.addWidget(self.record_status)
        self.path_label = QLabel('保存先：記録開始後に表示します')
        self.path_label.setWordWrap(True);self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        box.addWidget(self.path_label)
        open_folder = QPushButton('保存フォルダーを開く')
        open_folder.clicked.connect(self.open_record_folder);box.addWidget(open_folder)
        layout.addWidget(recording)
        self.state_text = QLabel('判定待ち');self.state_text.setWordWrap(True);layout.addWidget(self.state_text)
        self.raw_text = QLabel('IMU受信待ち');layout.addWidget(self.raw_text)
        threshold = config.get('acceleration_threshold', .25)
        self.raw_plot = Plot('生加速度（重力込み）', ['X','Y','Z'])
        self.vertical_plot = Plot('鉛直加速度 − 静止基準（未平滑化）', ['鉛直基準差分'], [-threshold,0.,threshold])
        self.filtered_plot = Plot('監視ノードの判定入力（平滑化済み）', ['平滑化鉛直加速度'], [-threshold,0.,threshold])
        for plot in [self.raw_plot,self.vertical_plot,self.filtered_plot]:layout.addWidget(plot)
        self.log = QPlainTextEdit();self.log.setReadOnly(True);self.log.setMaximumBlockCount(600);self.log.setMaximumHeight(120);layout.addWidget(self.log)
        self.node = Observer(self,config)
        self.timer = QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(50)

    def refresh(self):
        for _ in range(8):rclpy.spin_once(self.node, timeout_sec=0.)
        now=time.monotonic();d=self.node.state
        raw_age=now-self.node.raw_received if self.node.raw_received is not None else float('inf')
        state_age=now-self.node.state_received if self.node.state_received is not None else float('inf')
        if state_age>1.5:
            self.node.baseline = None
            text='判定未受信・古い：監視ノードとDomainを確認してください。'
        else:
            text=f"{d.get('label','?')} [{d.get('state','?')}]\n{d.get('reason','')}\n校正済み={d.get('calibrated')} / 基準={d.get('baseline_mps2')} / 判定値={d.get('vertical_acceleration_mps2')}"
        self.state_text.setText(text+f'\n生IMU受信から {raw_age:.2f}秒 / 判定受信から {state_age:.2f}秒')
        self.raw_text.setStyleSheet('color:#bc2538' if raw_age>1. else '')
        for p in [self.raw_plot,self.vertical_plot,self.filtered_plot]:p.update()
        if self.record_started is not None and self.save_button.isEnabled():
            elapsed = int(now-self.record_started)
            self.record_status.setText(f'● 記録処理が動作中  {elapsed//60:02d}:{elapsed%60:02d}  — 終了時は「停止して保存」')

    def start_job(self,key,script):
        if key in self.jobs and self.jobs[key].state()!=QProcess.NotRunning:return
        if key=='monitor':
            if QMessageBox.question(self,'静止確認','実際にエレベーターとロボットが停止していますか？\n起動時に静止基準を計測します。制御側で監視が起動済みなら、それを利用します。')!=QMessageBox.Yes:return
        p=QProcess(self);p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(lambda:self.read_output(key,p))
        p.finished.connect(lambda code,_:self.job_finished(key,code))
        if key=='record':
            self.record_path = None
            self.output_tail[key] = ''
            self.record_button.setEnabled(False);self.save_button.setEnabled(False)
            self.record_status.setText('記録を起動しています…')
            self.path_label.setText('保存先：準備中')
            p.started.connect(self.record_running)
            p.errorOccurred.connect(lambda _:self.job_finished(key,-1))
        self.jobs[key]=p;p.start('/bin/bash',[str(ROOT/'bash'/script)])

    def stop_job(self,key):
        p=self.jobs.get(key)
        if p and p.state()!=QProcess.NotRunning:
            if key=='record':
                self.save_button.setEnabled(False)
                self.record_status.setText('停止・保存処理中…  この画面を閉じずにお待ちください')
            os.kill(p.processId(),signal.SIGINT)

    def record_running(self):
        self.record_started = time.monotonic()
        self.save_button.setEnabled(True)

    def read_output(self,key,process):
        text = bytes(process.readAllStandardOutput()).decode(errors='replace')
        self.log.appendPlainText(text.rstrip())
        if key=='record':
            text = self.output_tail.get(key,'')+text
            lines = text.split('\n')
            self.output_tail[key] = lines.pop()
            for line in lines:
                if line.startswith('IMU専用記録: '):
                    self.record_path = Path(line[len('IMU専用記録: '):].strip())
                    self.path_label.setText('保存先：'+str(self.record_path))

    def job_finished(self,key,code):
        self.log.appendPlainText(f'{key}: 終了 {code}')
        if key=='record':
            self.record_started = None
            self.record_button.setEnabled(True);self.save_button.setEnabled(False)
            saved = self.record_path is not None and (self.record_path/'metadata.yaml').is_file()
            if saved:
                self.record_status.setText('保存されたbagがあります — 「保存フォルダーを開く」で確認できます')
            else:
                self.record_status.setText(f'記録処理が終了しました（コード {code}）。保存完了は未確認です。下のログを確認してください。')

    def open_record_folder(self):
        folder = self.record_path.parent if self.record_path is not None else ROOT/'records'
        if not folder.is_dir():
            QMessageBox.information(self,'保存先','まだ保存フォルダーがありません。記録開始後に開けます。')
            return
        QProcess.startDetached('/usr/bin/xdg-open',[str(folder)])

    def closeEvent(self,event):
        if any(p.state()!=QProcess.NotRunning for p in self.jobs.values()):
            QMessageBox.information(self,'終了前の確認','先にこの画面で起動した監視ノード・bag記録を終了してください。');event.ignore();return
        self.timer.stop();self.node.destroy_node();event.accept()


def main():
    rclpy.init();app=QApplication([]);w=Window();w.show()
    try:app.exec()
    finally:
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
