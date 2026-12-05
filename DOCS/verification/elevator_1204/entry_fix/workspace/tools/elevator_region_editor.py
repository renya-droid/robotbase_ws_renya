#!/usr/bin/env python3
"""Draw elevator cabins on a map, without starting ROS or commanding motion."""
import argparse
from copy import deepcopy
import math
from pathlib import Path
import sys

from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QFileDialog, QGraphicsScene,
    QGraphicsView, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPushButton, QVBoxLayout,
)

from elevator_regions import (
    ROOT, MapTransform, RegionProject, _point_segment_distance, marks_from_geometry, read_map,
    geometry_from_marks, door_front_from_marks, door_front_polygon, DOOR_FRONT_KEYS,
)


class RegionCanvas(QGraphicsView):
    changed = Signal()
    hint = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setScene(QGraphicsScene(self))
        self.setRenderHint(QPainter.Antialiasing)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setMinimumSize(640, 400)
        self.image = QImage()
        self.polygon, self.door, self.pending, self.history = [], [], [], []
        self.mode = 'rectangle'
        self.map_transform = None
        self.background = None
        self.overlays = []
        self.panning = False
        self.base_geometry = {}
        self.geometry_changed = False
        self.front_bounds = None

    def load_map(self, path, geometry=None):
        image_path, resolution, origin = read_map(path)
        image = QImage(str(image_path))
        if image.isNull():
            raise ValueError(f'地図画像を読み込めません: {image_path}')
        transform = MapTransform(resolution, origin, image.height())
        polygon, door = marks_from_geometry(geometry) if geometry else ([], [])
        self.image, self.map_transform = image, transform
        self.base_geometry = deepcopy(geometry or {})
        self.geometry_changed = geometry is None
        self.front_bounds = None
        self.polygon = [transform.world_to_pixel(p) for p in polygon]
        self.door = [transform.world_to_pixel(p) for p in door]
        self.pending, self.history = [], []
        self.scene().clear()
        self.overlays = []
        self.background = self.scene().addPixmap(QPixmap.fromImage(image))
        self.scene().setSceneRect(0, 0, image.width(), image.height())
        self.redraw()
        self.fit_map()

    def fit_map(self):
        if not self.image.isNull():
            self.fitInView(self.sceneRect(), Qt.KeepAspectRatio)

    def fit_region(self):
        if self.polygon:
            rect = QPolygonF([QPointF(*p) for p in self.polygon]).boundingRect()
            padding = max(rect.width(), rect.height(), 20) * .6
            self.fitInView(rect.adjusted(-padding, -padding, padding, padding), Qt.KeepAspectRatio)

    def set_mode(self, mode):
        self.mode, self.pending = mode, []
        self.setDragMode(QGraphicsView.ScrollHandDrag if mode == 'pan' else QGraphicsView.NoDrag)
        self.redraw()

    def remember(self):
        self.history.append(deepcopy((self.polygon, self.door, self.geometry_changed, self.front_bounds)))

    def undo(self):
        if self.pending:
            self.pending.pop()
        elif self.history:
            self.polygon, self.door, self.geometry_changed, self.front_bounds = self.history.pop()
        else:
            return
        self.redraw()
        self.changed.emit()

    def redraw(self):
        for item in self.overlays:
            self.scene().removeItem(item)
        self.overlays = []
        def pen(color, width=2):
            p = QPen(QColor(color), width)
            p.setCosmetic(True)
            return p
        def line(a, b, color, width=2):
            self.overlays.append(self.scene().addLine(*a, *b, pen(color, width)))
        if self.polygon:
            item = self.scene().addPolygon(QPolygonF([QPointF(*p) for p in self.polygon]),
                pen('#ec7a12'), QColor(255, 150, 40, 75))
            self.overlays.append(item)
        try:
            geometry = self.current_geometry()
            front = door_front_polygon(geometry)
            if front and geometry.get('use_door_front_forbidden', True):
                item = self.scene().addPolygon(QPolygonF([
                    QPointF(*self.map_transform.world_to_pixel(p)) for p in front]),
                    pen('#d62f4b'), QColor(220, 40, 70, 95))
                self.overlays.append(item)
        except (ValueError, KeyError):
            pass
        if len(self.door) == 2:
            a, b = self.door
            line(a, b, '#008bdb', 5)
            if self.map_transform and self.polygon:
                world_door = [self.map_transform.pixel_to_world(p) for p in self.door]
                wa, wb = world_door
                width = math.dist(wa, wb)
                if width:
                    nx, ny = -(wb[1]-wa[1])/width, (wb[0]-wa[0])/width
                    center = ((wa[0]+wb[0])/2, (wa[1]+wb[1])/2)
                    depths = [((q[0]-center[0])*nx+(q[1]-center[1])*ny)
                              for q in (self.map_transform.pixel_to_world(p) for p in self.polygon)]
                    if sum(depths) < 0:
                        nx, ny = -nx, -ny
                    tip = (center[0]+nx*.5, center[1]+ny*.5)
                    line(self.map_transform.world_to_pixel(center),
                         self.map_transform.world_to_pixel(tip), '#008bdb', 3)
                    for side in (-1, 1):
                        wing = (tip[0]-nx*.12+side*ny*.08, tip[1]-ny*.12-side*nx*.08)
                        line(self.map_transform.world_to_pixel(tip),
                             self.map_transform.world_to_pixel(wing), '#008bdb', 3)
        for a, b in zip(self.pending, self.pending[1:]):
            line(a, b, '#e53057')
        for point in self.pending:
            item = self.scene().addEllipse(-3, -3, 6, 6, pen('#e53057'), QColor('#e53057'))
            item.setPos(*point)
            item.setFlag(item.GraphicsItemFlag.ItemIgnoresTransformations)
            self.overlays.append(item)

    def click_point(self, point):
        """Handle a scene coordinate; also used by offscreen interaction tests."""
        if self.image.isNull() or self.mode == 'pan':
            return
        x, y = point
        if not (0 <= x <= self.image.width() and 0 <= y <= self.image.height()):
            return
        point = (float(x), float(y))
        if self.mode == 'front':
            try:
                geometry = self.current_geometry()
                # Require a doorway before accepting even the first point.
                from elevator_regions import door_frame
                door_frame(geometry)
                if not self.pending:
                    self.pending.append(point)
                else:
                    marks = [self.map_transform.pixel_to_world(p) for p in (self.pending[0], point)]
                    bounds = door_front_from_marks(marks, geometry)
                    self.remember()
                    self.front_bounds, self.pending = bounds, []
                    self.hint.emit('赤い長方形がドア前の停止禁止領域です。ドアの向きに沿って幅・奥行きを設定しました')
            except (ValueError, KeyError) as exc:
                self.hint.emit(str(exc))
                return
        elif self.mode == 'edge':
            if len(self.polygon) < 3:
                self.hint.emit('先にかご範囲を囲んでください')
                return
            edges = list(zip(self.polygon, self.polygon[1:]+self.polygon[:1]))
            edge = min(edges, key=lambda e: _point_segment_distance(point, *e))
            if _point_segment_distance(point, *edge) * self.transform().m11() > 16:
                self.hint.emit('入口にする辺の近くをクリックしてください')
                return
            self.remember()
            self.door = list(edge)
            self.geometry_changed = True
        else:
            self.pending.append(point)
            if self.mode == 'rectangle' and len(self.pending) == 2:
                a, b = self.pending
                self.remember()
                self.polygon = [a, (b[0], a[1]), b, (a[0], b[1])]
                self.door, self.pending = [], []
                self.geometry_changed = True
                self.hint.emit('範囲を囲みました。②で入口の辺をクリックしてください')
            elif self.mode == 'door' and len(self.pending) == 2:
                self.remember()
                self.door, self.pending = list(self.pending), []
                self.geometry_changed = True
        self.redraw()
        self.changed.emit()

    def finish_polygon(self):
        if self.mode == 'polygon' and len(self.pending) >= 3:
            self.remember()
            self.polygon, self.door, self.pending = list(self.pending), [], []
            self.geometry_changed = True
            self.redraw()
            self.changed.emit()
            self.hint.emit('範囲を囲みました。②で入口の辺をクリックしてください')

    def mousePressEvent(self, event):
        if self.mode == 'pan':
            super().mousePressEvent(event)
            return
        if event.button() == Qt.MiddleButton:
            self.panning = True
            self.pan_position = event.position()
            self.setCursor(Qt.ClosedHandCursor)
        elif event.button() == Qt.RightButton:
            self.finish_polygon()
        elif event.button() == Qt.LeftButton:
            p = self.mapToScene(event.position().toPoint())
            self.click_point((p.x(), p.y()))
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.panning:
            delta = event.position() - self.pan_position
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - round(delta.x()))
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - round(delta.y()))
            self.pan_position = event.position()
        else:
            super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton and self.panning:
            self.panning = False
            self.unsetCursor()
        else:
            super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        scale = self.transform().m11()
        factor = 1.2 if event.angleDelta().y() > 0 else 1/1.2
        if .01 <= scale * factor <= 200:
            self.scale(factor, factor)

    def world_marks(self):
        if self.pending:
            raise ValueError('作図途中です。多角形は右クリックで確定してください（取消もできます）')
        if self.map_transform is None:
            raise ValueError('地図を開いてください')
        return ([self.map_transform.pixel_to_world(p) for p in self.polygon],
                [self.map_transform.pixel_to_world(p) for p in self.door])

    def current_geometry(self):
        if self.map_transform is None:
            raise ValueError('地図を開いてください')
        if self.geometry_changed:
            g = geometry_from_marks(
                [self.map_transform.pixel_to_world(p) for p in self.polygon],
                [self.map_transform.pixel_to_world(p) for p in self.door],
                self.base_geometry, self.map_transform.resolution * 1.5)
        else:
            g = deepcopy(self.base_geometry)
        if self.front_bounds is not None:
            g.update(self.front_bounds)
            g['use_door_front_forbidden'] = True
        return g


class ElevatorRegionEditor(QDialog):
    saved = Signal(str)

    def __init__(self, source='current', parent=None, root=ROOT):
        super().__init__(parent, Qt.Window)
        self.project = RegionProject(source, root)
        self.setWindowTitle(f'エレベータ領域をマーク — 元の環境: {source}')
        self.resize(1120, 820)
        self.current_index, self.current_map, self.dirty = 0, None, False
        self.unsaved = False
        layout = QVBoxLayout(self)
        label = QLabel('① かご範囲 → ② 入口 → ③ ドア前禁止領域 → ④ 別名で保存')
        label.setStyleSheet('font-size: 18px; font-weight: bold;')
        layout.addWidget(label)
        row = QHBoxLayout()
        layout.addLayout(row)
        row.addWidget(QLabel('編集する場所'))
        self.target_selector = QComboBox()
        for target in self.project.targets:
            self.target_selector.addItem(target.label, target.key)
        row.addWidget(self.target_selector, 1)
        self.add_button(row, '地図YAMLを選ぶ', self.choose_map)
        self.map_label = QLabel()
        self.map_label.setWordWrap(True)
        self.map_label.setTextFormat(Qt.PlainText)
        layout.addWidget(self.map_label)
        toolbar = QHBoxLayout()
        layout.addLayout(toolbar)
        self.mode_selector = QComboBox()
        for label, mode in (('① 長方形（対角2点）', 'rectangle'),
                            ('① 多角形（右クリックで確定）', 'polygon'),
                            ('② 入口の辺をクリック', 'edge'),
                            ('② ドア両端を指定（2点）', 'door'),
                            ('③ ドア前禁止領域（対角2点）', 'front'), ('地図を移動', 'pan')):
            self.mode_selector.addItem(label, mode)
        toolbar.addWidget(self.mode_selector)
        self.canvas = RegionCanvas()
        self.add_button(toolbar, '取り消し', self.canvas.undo)
        self.add_button(toolbar, 'この場所を元に戻す', self.reset_current)
        self.add_button(toolbar, '範囲を拡大', self.canvas.fit_region)
        self.add_button(toolbar, '地図全体', self.canvas.fit_map)
        layout.addWidget(self.canvas, 1)
        self.hint_label = QLabel('ホイールで拡大縮小、中ボタンドラッグで移動。オレンジがかご、青がドア、赤がドア前禁止領域です。')
        self.hint_label.setWordWrap(True)
        self.hint_label.setTextFormat(Qt.PlainText)
        layout.addWidget(self.hint_label)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.summary.setTextFormat(Qt.PlainText)
        layout.addWidget(self.summary)
        row = QHBoxLayout()
        layout.addLayout(row)
        row.addWidget(QLabel('④ 新しい環境名'))
        self.profile_name = QLineEdit(source + '_regions')
        row.addWidget(self.profile_name)
        self.add_button(row, '別名の環境として保存', self.save)
        self.reviewed = QCheckBox('出発・到着の地図、ドア、かご・ドア前禁止領域、接近点・経路を現地と照合した')
        layout.addWidget(self.reviewed)
        note = QLabel('元の環境と地図は保持します。未確認でも下書きを保存できます。'
                      '確認欄を付けた環境は、従来の設定チェックを通してから起動します。'
                      '制御・退出方式とwaypoint経路は元の設定を引き継ぎます。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.canvas.changed.connect(self.mark_dirty)
        self.canvas.hint.connect(self.hint_label.setText)
        self.mode_selector.currentIndexChanged.connect(lambda _: self.canvas.set_mode(self.mode_selector.currentData()))
        self.target_selector.currentIndexChanged.connect(self.change_target)
        self.reviewed.toggled.connect(self.mark_unsaved)
        self.load_current()

    @staticmethod
    def add_button(layout, label, callback):
        button = QPushButton(label)
        button.clicked.connect(callback)
        layout.addWidget(button)
        return button

    def mark_unsaved(self, *args):
        self.unsaved = True

    def mark_dirty(self):
        self.dirty, self.unsaved = True, True
        self.reviewed.setChecked(False)
        try:
            points, door = self.canvas.world_marks()
            geometry = self.canvas.current_geometry()
            width = math.dist(door[0], door[1])
            front = ''
            if all(k in geometry for k in DOOR_FRONT_KEYS):
                front_width = geometry['door_front_local_x_max'] - geometry['door_front_local_x_min']
                front_depth = geometry['door_front_local_y_max'] - geometry['door_front_local_y_min']
                front = f' / ドア前禁止領域: 幅 {front_width:.2f} m × 奥行 {front_depth:.2f} m'
            self.summary.setText(f'かご外周: {len(points)}点 / ドア幅: {width:.2f} m' + front)
        except ValueError as exc:
            self.summary.setText(str(exc))

    def current_target(self):
        return self.project.targets[self.current_index]

    def load_current(self):
        target = self.current_target()
        try:
            if target.map_path is None:
                raise ValueError('地図が未設定です')
            self.canvas.load_map(target.map_path, target.geometry)
            self.current_map = target.map_path
            self.canvas.fit_region()
            self.map_label.setText(str(target.map_path))
            self.summary.setText('読み込んだ設定を表示中。③でドア前禁止領域だけを描き直すこともできます。')
        except (ValueError, OSError, KeyError) as exc:
            self.canvas.scene().clear()
            self.canvas.overlays = []
            self.canvas.image = QImage()
            self.canvas.polygon, self.canvas.door, self.canvas.pending = [], [], []
            self.canvas.map_transform = None
            self.canvas.front_bounds = None
            self.current_map = None
            self.map_label.setText(f'{target.map_path}\n{exc} — 「地図YAMLを選ぶ」で指定してください')
        self.dirty = False

    def apply_current(self):
        if self.dirty:
            points, door = self.canvas.world_marks()
            self.project.update(self.current_target().key, points, door, self.current_map,
                                self.canvas.map_transform.resolution * 1.5,
                                front_bounds=self.canvas.front_bounds,
                                geometry_changed=self.canvas.geometry_changed)
            self.dirty = False

    def change_target(self, index):
        try:
            self.apply_current()
        except (ValueError, OSError, KeyError) as exc:
            self.target_selector.blockSignals(True)
            self.target_selector.setCurrentIndex(self.current_index)
            self.target_selector.blockSignals(False)
            QMessageBox.warning(self, '編集中の範囲を確認', str(exc))
            return
        self.current_index = index
        self.load_current()

    def choose_map(self):
        initial = str(self.current_map.parent if self.current_map else self.project.directory)
        filename, _ = QFileDialog.getOpenFileName(self, '地図YAMLを選択', initial, '地図YAML (*.yaml *.yml)')
        if not filename:
            return
        try:
            self.canvas.load_map(filename)
        except (ValueError, OSError, KeyError) as exc:
            QMessageBox.warning(self, '地図を開けません', str(exc))
            return
        self.current_map = Path(filename).resolve()
        self.map_label.setText(str(self.current_map))
        self.mark_dirty()
        self.hint_label.setText('地図を読み込みました。①でかご範囲を囲んでください')

    def reset_current(self):
        # Reload the source target, including any edit committed by switching tabs.
        if QMessageBox.question(self, 'この場所を元に戻す', 'この場所の編集を元の環境の設定に戻しますか？') != QMessageBox.Yes:
            return
        source = RegionProject(self.project.source, self.project.root)
        self.project.targets[self.current_index] = deepcopy(source.target(self.current_target().key))
        self.project.changed.discard(self.current_target().key)
        self.project.front_changed.discard(self.current_target().key)
        self.project.geometry_changed.discard(self.current_target().key)
        self.reviewed.setChecked(False)
        self.unsaved = True
        self.load_current()

    def save(self):
        try:
            self.apply_current()
            folder = self.project.save_as(self.profile_name.text().strip(), self.reviewed.isChecked())
        except (ValueError, OSError, KeyError) as exc:
            QMessageBox.warning(self, '保存できません', str(exc))
            return
        self.unsaved = False
        self.saved.emit(folder.name)
        QMessageBox.information(self, '環境を保存しました',
            f'{folder}\nエレベータGUIの環境設定から選択できます。'
            + ('\n未確認の下書きです。現地照合後に確認欄を付け、別名で保存してください。'
               if not self.reviewed.isChecked() else '\n「設定をチェック」で確認してから使用してください。'))

    def closeEvent(self, event):
        if self.unsaved and QMessageBox.question(self, '未保存の編集', '未保存の編集を破棄して閉じますか？') != QMessageBox.Yes:
            event.ignore()
            return
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    import os
    parser.add_argument('--profile', default=os.environ.get('ELEVATOR_PROFILE', 'current'))
    args = parser.parse_args()
    app = QApplication.instance() or QApplication(sys.argv)
    try:
        window = ElevatorRegionEditor(args.profile)
    except (ValueError, OSError, KeyError) as exc:
        QMessageBox.critical(None, '設定を開けません', str(exc))
        return 1
    window.show()
    return app.exec()


if __name__ == '__main__':
    sys.exit(main())
