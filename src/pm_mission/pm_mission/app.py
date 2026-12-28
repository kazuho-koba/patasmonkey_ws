"""独立起動可能なQtミッション編集window。ROS通信・地図・documentを分離する。"""
import argparse
import copy
import hashlib
import json
import math
import os
import signal
import sys
import time
import uuid

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QTimer, Qt
from pm_ui_common.fonts import configure_japanese_font
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPushButton, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
from .backend import Events, MissionBackend
from .map_view import MissionMap
from .model import ATTRIBUTES, LABELS, MAX_POINTS, load_document, new_mission, save_document, validate


class MissionWindow(QMainWindow):
    """編集documentはQt threadだけが所有し、送信時に独立snapshotを作る。"""
    def __init__(self, config, backend, events):
        super().__init__()
        self.config = config
        self.backend = backend
        self.document = new_mission()
        self.path = None
        self.dirty = False
        self.selected = -1
        self.pending = None
        self.last_fingerprint = self.last_request_id = None
        self._uploaded_fingerprint = None
        self._document_fingerprint = None
        self._submission_error = ''
        self._first_fix = True
        self._refreshing = False
        self.resize(1250, 820)
        self.setStyleSheet(
            'QMainWindow, QWidget { background:#101820; color:#f0f3bd; }'
            'QPushButton { background:#1d2b36; padding:6px 10px; border:1px solid #91a6b2; }'
            'QPushButton:disabled { color:#91a6b2; }'
            'QLineEdit,QTableWidget,QDoubleSpinBox,QComboBox { background:#1d2b36; }'
            'QHeaderView::section { background:#344b5b; padding:4px; }')
        central = QWidget()
        root = QVBoxLayout(central)
        self.setCentralWidget(central)
        title = QLabel('PATASMONKEY / MISSION PLANNER')
        title.setStyleSheet('font-size:18px; font-weight:bold; color:#f4d35e;')
        root.addWidget(title)
        controls = QHBoxLayout()
        for label, callback in [('新規経路', self.new), ('経路をロード', self.load),
                                ('経路を保存', self.save), ('名前を付けて保存', lambda: self.save(True))]:
            button = QPushButton(label)
            button.clicked.connect(lambda checked=False, fn=callback: fn())
            controls.addWidget(button)
        self.name = QLineEdit(self.document['name'])
        self.name.setMaxLength(200)
        self.name.textEdited.connect(self.rename)
        controls.addWidget(self.name, 1)
        self.send_button = QPushButton('UGVへ読み込み（送付）')
        self.send_button.clicked.connect(self.send)
        controls.addWidget(self.send_button)
        root.addLayout(controls)
        self.connection = QLabel('受信nodeを検索中')
        root.addWidget(self.connection)
        self.file_info = QLabel()
        self.file_info.setWordWrap(True)
        root.addWidget(self.file_info)
        self.upload_state = QLabel('UGV未送付')
        self.upload_state.setWordWrap(True)
        root.addWidget(self.upload_state)
        self.map = MissionMap(config['map'])
        self.map.add_point.connect(self.add)
        self.map.goal_selected.connect(self.create_direct_route)
        self.direct = QPushButton('現在地からゴールを指定')
        self.direct.setCheckable(True)
        self.direct.setStyleSheet('QPushButton:checked {background:#f4d35e;color:#101820;}')
        self.direct.toggled.connect(self.pick_goal)
        controls.insertWidget(1, self.direct)
        self.map.move_point.connect(self.move)
        self.map.selection_changed.connect(self.select)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(['番号', '緯度', '経度', '属性', '待機秒', '備考'])
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(5, QHeaderView.Stretch)
        self.table.cellChanged.connect(self.edit_cell)
        self.table.itemSelectionChanged.connect(self.table_selection)
        split = QSplitter(Qt.Vertical)
        split.addWidget(self.map)
        split.addWidget(self.table)
        split.setSizes([520, 200])
        split.setChildrenCollapsible(False)
        root.addWidget(split, 1)
        map_controls = QHBoxLayout()
        self.edit = QCheckBox('クリック追加／点drag移動')
        self.edit.setChecked(True)
        self.edit.toggled.connect(lambda enabled: setattr(self.map, 'edit_mode', enabled))
        map_controls.addWidget(self.edit)
        for label, callback in [('＋', lambda: self.map.set_zoom(self.map.zoom+1)),
                                ('−', lambda: self.map.set_zoom(self.map.zoom-1)),
                                ('UGV位置へ', self.center_vehicle),
                                ('選択点へ', self.center_selected)]:
            button = QPushButton(label)
            button.clicked.connect(lambda checked=False, fn=callback: fn())
            map_controls.addWidget(button)
        self.latitude = QDoubleSpinBox()
        self.longitude = QDoubleSpinBox()
        for spin, limit in ((self.latitude, 85.05112878), (self.longitude, 180)):
            spin.setDecimals(7)
            spin.setRange(-limit, limit)
            spin.setValue(self.map.center[0 if spin is self.latitude else 1])
            map_controls.addWidget(spin)
        center = QPushButton('指定座標へ')
        center.clicked.connect(lambda: self.map.set_center(self.latitude.value(), self.longitude.value()))
        map_controls.addWidget(center)
        root.addLayout(map_controls)
        edit_controls = QHBoxLayout()
        for label, callback in [('選択点を削除', self.delete), ('上へ', lambda: self.reorder(-1)),
                                ('下へ', lambda: self.reorder(1))]:
            button = QPushButton(label)
            button.clicked.connect(lambda checked=False, fn=callback: fn())
            edit_controls.addWidget(button)
        self.reverse_button = QPushButton('経路を反転')
        self.reverse_button.setToolTip('全経路点を逆順にし、スタートとゴールを入れ替えます。もう一度押すと元の順に戻ります。')
        self.reverse_button.clicked.connect(self.reverse_route)
        edit_controls.addWidget(self.reverse_button)
        edit_controls.addWidget(QLabel('属性で「大まかな通過点」と「必ず寄る点」を選択。GOALは必須・停止。'))
        root.addLayout(edit_controls)
        self.status = QLabel('経路をロード、または地図上で新規作成 → 編集・保存 → UGVへ読み込み。走行は開始しません。')
        self.status.setWordWrap(True)
        root.addWidget(self.status)
        events.position.connect(self.position)
        events.receipt.connect(self.receipt)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(500)
        self.refresh()

    def changed(self):
        self.document['revision'] += 1
        self.dirty = True
        self.refresh()

    def refresh(self):
        """table再構築中のsignalを抑止し、選択点とdocument変更を分離する。"""
        self._refreshing = True
        self.table.blockSignals(True)
        points = self.document['waypoints']
        self.reverse_button.setEnabled(len(points) >= 2)
        self.table.setRowCount(len(points))
        for row, point in enumerate(points):
            values = [str(row+1), '{:.8f}'.format(point['latitude']),
                      '{:.8f}'.format(point['longitude']), '', str(point['pause_sec']), point['note']]
            for column, value in enumerate(values):
                if column == 3:
                    combo = QComboBox()
                    combo.addItems(LABELS)
                    combo.setToolTip("大まかな通過点：経路帯内で前進すれば通過。必ず寄る点：到達半径内への接近が必要。GOALはさらに停止が必要。")
                    combo.setCurrentIndex(ATTRIBUTES.index(point['attribute']))
                    combo.currentIndexChanged.connect(lambda index, r=row: self.attribute(r, index))
                    self.table.setCellWidget(row, column, combo)
                else:
                    item = QTableWidgetItem(value)
                    if column == 0:
                        item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                        item.setToolTip(point['waypoint_id'])
                    self.table.setItem(row, column, item)
        if 0 <= self.selected < len(points):
            self.table.selectRow(self.selected)
        self.table.blockSignals(False)
        self._refreshing = False
        self.map.set_route(points, self.selected)
        self.setWindowTitle(('＊ ' if self.dirty else '')+self.document['name']+' / Mission Planner')
        self._document_updated()

    def reverse_route(self):
        """編集中の経路を逆順にし、同じ地点を選択したまま地図と一覧を更新する。"""
        points = self.document['waypoints']
        if len(points) < 2:
            return
        points.reverse()
        # 端点を強制的に上書きすると、編集中の一時停止や確認の指定が失われる。
        # 方向に依存する属性だけを交換し、送付可否は通常の検証で判定する。
        for point in points:
            if point['attribute'] == 'start':
                point['attribute'] = 'goal'
            elif point['attribute'] == 'goal':
                point['attribute'] = 'start'
        if self.selected >= 0:
            self.selected = len(points) - 1 - self.selected
        self.changed()
        self._status('経路を反転しました。保存やUGVへの送付は行っていません。')

    def rename(self, name):
        self.document['name'] = name
        self.document['revision'] += 1
        self.dirty = True
        self.setWindowTitle('＊ '+name+' / Mission Planner')
        self._document_updated()

    @staticmethod
    def _fingerprint(document):
        """受領した版と編集中の版を区別し、別経路を受領済みと表示しない。"""
        return hashlib.sha256(json.dumps(document, sort_keys=True).encode()).hexdigest()

    def _document_updated(self):
        """経路の変更時だけ検証/hashを更新し、定期pollで大量の点を再検証しない。"""
        self._document_fingerprint = self._fingerprint(self.document)
        try:
            document = validate(self.document, for_submission=True)
            # 緯度等の整数/小数表記は検証時に正規化されるため、送付snapshotと揃える。
            self._document_fingerprint = self._fingerprint(document)
            self._submission_error = ''
        except (ValueError, TypeError, KeyError) as error:
            self._submission_error = str(error)
        self.poll()

    def _route_info(self):
        path = self.path or '新規経路（未保存）'
        self.file_info.setText('編集ファイル: '+path+(' / 未保存の変更あり' if self.dirty else ''))
        same_pending = self.pending and self.pending['fingerprint'] == self._document_fingerprint
        if same_pending:
            text, color = 'この経路をUGVへ送付中 / 受領確認待ち', '#f4d35e'
        elif self._uploaded_fingerprint == self._document_fingerprint:
            text, color = 'この経路はUGV受領済み（保存完了・走行未開始）', '#7ac943'
        else:
            text, color = ('この編集内容はUGV未送付', '#91a6b2')
            if self.pending:
                text += ' / 以前の編集内容を送付中'
        self.upload_state.setText(text)
        self.upload_state.setStyleSheet('color:'+color)

    def _status(self, text):
        """ロード/保存の表示へ、過去の送付成功・失敗の色を持ち越さない。"""
        self.status.setText(text)
        self.status.setStyleSheet('color:#f0f3bd')

    def pick_goal(self, enabled):
        """次の左クリックだけをゴール指定に使い、通常の経路編集と区別する。"""
        self.map.pick_goal = enabled
        self.edit.setEnabled(not enabled)
        self.direct.setText('ゴール指定をキャンセル' if enabled else '現在地からゴールを指定')
        self._status('地図を左クリックしてゴールを指定してください。ドラッグで地図を移動できます。'
                     if enabled else 'ゴール指定を解除しました。')
        self.poll()

    def create_direct_route(self, latitude, longitude):
        """クリック時の測位を始点として、新しい2点経路を作る。送信は別操作。"""
        if not self.direct.isChecked() or self.pending:
            return
        fix = self.backend.latest_fix
        timeout = float(self.config.get('direct_fix_timeout_sec', 2.0))
        if fix is None or not (0 <= time.monotonic()-fix[0] <= timeout):
            self.fail('新しいGNSS測位を受信してから、もう一度ゴールを指定してください。')
            return
        _, lat, lon = fix
        # 短い経路の表示用に球面距離を概算する。走行可否はUGV側で判定する。
        half_lat = math.radians(latitude-lat) / 2
        half_lon = math.radians(longitude-lon) / 2
        h = (math.sin(half_lat)**2 + math.cos(math.radians(lat))
             * math.cos(math.radians(latitude)) * math.sin(half_lon)**2)
        distance = 2 * 6371000 * math.asin(min(1., math.sqrt(h)))
        if distance < 0.01:
            self.fail('現在地と異なる地点を指定してください。')
            return
        route = new_mission()
        route['name'] = '現在地からゴールまで'
        for kind, x, y in [('start', lat, lon), ('goal', latitude, longitude)]:
            route['waypoints'].append(dict(waypoint_id=str(uuid.uuid4()), latitude=x,
                                           longitude=y, attribute=kind, pause_sec=0., note=''))
        # 既存ファイルへの上書きを避ける。キャンセル時は選択点も含めて維持する。
        self.direct.setChecked(False)
        if not self.discard_or_save():
            return
        self.document = route
        self.path = None
        self.selected = 1
        self.name.setText(route['name'])
        self.changed()
        self.map.show_endpoints()
        self._status(f'直線距離は約{distance:.1f} mです。始点とゴールを確認し、UGVへ送付してください。')

    def add(self, latitude, longitude):
        points = self.document['waypoints']
        if len(points) >= MAX_POINTS:
            self.fail('経路点数の上限です')
            return
        # 末尾追加時だけ旧GOALを通過へ変更し、新しい末尾をGOALにする。
        # 属性を手動変更した点や途中挿入の属性は勝手に変更しない。
        insert = self.selected+1 if self.selected >= 0 else len(points)
        attribute = 'start' if not points else 'goal' if insert == len(points) else 'pass'
        if insert == len(points) and points and points[-1]['attribute'] == 'goal':
            points[-1]['attribute'] = 'pass'
        points.insert(insert, {'waypoint_id': str(uuid.uuid4()), 'latitude': latitude,
                               'longitude': longitude, 'attribute': attribute,
                               'pause_sec': 0.0, 'note': ''})
        self.selected = insert
        self.changed()

    def move(self, index, latitude, longitude):
        self.document['waypoints'][index].update(latitude=latitude, longitude=longitude)
        self.selected = index
        self.changed()

    def select(self, index):
        self.selected = index
        self.table.selectRow(index)
        self.map.set_route(self.document['waypoints'], index)

    def table_selection(self):
        if self._refreshing:
            return
        self.selected = self.table.currentRow()
        self.map.set_route(self.document['waypoints'], self.selected)

    def attribute(self, row, index):
        if not self._refreshing:
            self.document['waypoints'][row]['attribute'] = ATTRIBUTES[index]
            self.changed()

    def edit_cell(self, row, column):
        if self._refreshing or column not in (1, 2, 4, 5):
            return
        candidate = copy.deepcopy(self.document)
        key = {1: 'latitude', 2: 'longitude', 4: 'pause_sec', 5: 'note'}[column]
        value = self.table.item(row, column).text()
        try:
            candidate['waypoints'][row][key] = value if key == 'note' else float(value)
            self.document = validate(candidate)
            self.changed()
        except (ValueError, TypeError, KeyError) as error:
            self.fail(str(error))
            self.refresh()

    def delete(self):
        if 0 <= self.selected < len(self.document['waypoints']):
            del self.document['waypoints'][self.selected]
            self.selected = min(self.selected, len(self.document['waypoints'])-1)
            self.changed()

    def reorder(self, direction):
        points = self.document['waypoints']
        index, target = self.selected, self.selected+direction
        if 0 <= index < len(points) and 0 <= target < len(points):
            points[index], points[target] = points[target], points[index]
            self.selected = target
            self.changed()

    def center_selected(self):
        if 0 <= self.selected < len(self.document['waypoints']):
            point = self.document['waypoints'][self.selected]
            self.map.set_center(point['latitude'], point['longitude'])

    def center_vehicle(self):
        if self.map.vehicle:
            self.map.set_center(*self.map.vehicle)
        else:
            self.fail('有効なGNSS位置がまだ届いていません')

    def position(self, latitude, longitude):
        self.map.vehicle = (latitude, longitude)
        if (self._first_fix and not self.document['waypoints']
                and self.config['map'].get('center_on_first_fix', True)):
            self.map.set_center(latitude, longitude)
            self.map.apply_startup_scale(self.config['map'].get('vehicle_zoom', 17))
        self._first_fix = False
        self.map.update()

    def discard_or_save(self):
        if not self.dirty:
            return True
        response = QMessageBox.question(self, '未保存の変更', '変更を保存しますか？',
                                         QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel,
                                         QMessageBox.Save)
        if response == QMessageBox.Cancel:
            return False
        return self.save() if response == QMessageBox.Save else True

    def new(self):
        self.direct.setChecked(False)
        if self.discard_or_save():
            self.document = new_mission()
            self.path = None
            self.dirty = False
            self.selected = -1
            self.name.setText(self.document['name'])
            self.refresh()
            self._status('新規経路を作成しました。地図クリックで経路点を追加できます。')

    def load(self):
        self.direct.setChecked(False)
        if not self.discard_or_save():
            return
        path, _ = QFileDialog.getOpenFileName(self, 'ミッション読み込み',
                                             os.path.expanduser(self.config['mission_directory']),
                                             'Mission YAML (*.yaml *.yml)')
        if not path:
            return
        try:
            document = load_document(path)
            self.document, self.path, self.dirty, self.selected = document, path, False, -1
            self.name.setText(document['name'])
            self.refresh()
            if document['waypoints']:
                point = document['waypoints'][0]
                self.map.set_center(point['latitude'], point['longitude'])
                self.map.set_zoom(int(self.config['map'].get('vehicle_zoom', 17)))
            self._status('経路をロード: '+path)
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            self.fail(str(error))

    def save(self, save_as=False):
        path = self.path
        if path is None or save_as:
            default = os.path.join(os.path.expanduser(self.config['mission_directory']), 'mission.yaml')
            path, _ = QFileDialog.getSaveFileName(self, 'ミッション保存', path or default,
                                                 'Mission YAML (*.yaml)')
        if not path:
            return False
        if not path.endswith(('.yaml', '.yml')):
            path += '.yaml'
        try:
            save_document(path, self.document)
            self.path, self.dirty = path, False
            self.refresh()
            self._status('経路を保存: '+path)
            return True
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.fail(str(error))
            return False

    def send(self):
        if self.pending or self.direct.isChecked():
            return
        try:
            document = validate(self.document, True)
            fingerprint = self._fingerprint(document)
            if fingerprint != self.last_fingerprint:
                self.last_request_id = str(uuid.uuid4())
                self.last_fingerprint = fingerprint
            # 送付snapshotの識別情報を保持し、送付中に編集/別fileを開いても混同しない。
            self.pending = {'request_id': self.last_request_id, 'started': time.monotonic(),
                            'revision': document['revision'], 'name': document['name'],
                            'fingerprint': fingerprint}
            self.backend.submit(document, self.last_request_id)
            self._status('UGVへ読み込み中。受領・保存完了を待っています…')
        except (ValueError, TypeError, KeyError, RuntimeError) as error:
            self.pending = None
            self.fail(str(error))
        self.poll()

    def receipt(self, request_id, accepted, detail):
        if self.pending is None or request_id != self.pending['request_id']:
            return
        revision, mission_name = self.pending['revision'], self.pending['name']
        if accepted:
            self._uploaded_fingerprint = self.pending['fingerprint']
        self.pending = None
        self.status.setText(('受領済み: ' if accepted else '受領失敗: ')+mission_name
                            +' / revision '+str(revision)+'\n'+detail)
        self.status.setStyleSheet('color:'+('#7ac943' if accepted else '#ee6352'))
        self.poll()

    def poll(self):
        ready = self.backend.client.service_is_ready()
        # WindowはUI設定全体、backendはros節だけを持つ。階層を取り違えると
        # 起動直後の定期pollでKeyErrorになり、送付操作へ進めなくなる。
        service = self.config['ros']['upload_service']
        self.connection.setText(('UGV経路受信node接続済み' if ready else 'UGV経路受信node未接続')+' / '+service)
        if self.pending and time.monotonic()-self.pending['started'] > float(self.config['upload_timeout_sec']):
            self.pending = None
            self.status.setText('受領確認timeout。UGV側で保存済みの可能性があります。同じ経路は安全に再送できます。')
            self.status.setStyleSheet('color:#ff9f1c')
        reason = (self._submission_error or ('UGVの受信nodeが未接続です' if not ready else '')
                  or ('別の送付の受領確認待ちです' if self.pending else ''))
        self.direct.setEnabled(self.pending is None)
        self.send_button.setEnabled(ready and self.pending is None and not self._submission_error
                                    and not self.direct.isChecked())
        if self.direct.isChecked():
            reason = 'ゴールを指定するか、指定をキャンセルしてください。'
        self.send_button.setToolTip(reason or 'UGVへ経路を保存し、受領完了を確認します。走行は開始しません。')
        self._route_info()

    def fail(self, message):
        self.status.setText(message)
        self.status.setStyleSheet('color:#ee6352')

    def closeEvent(self, event):
        if self.discard_or_save():
            event.accept()
        else:
            event.ignore()


def main(args=None):
    """CLI/launchから起動し、QtとROS executorの終了を順序立てて行う。"""
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=os.path.join(
        get_package_share_directory('pm_mission'), 'config', 'mission.yaml'))
    parsed, ros_args = parser.parse_known_args(args)
    with open(os.path.expanduser(parsed.config), encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    application = QApplication(sys.argv[:1])
    configure_japanese_font(application)
    rclpy.init(args=ros_args)
    events = Events()
    backend = MissionBackend(config['ros'], events)
    window = MissionWindow(config, backend, events)
    signal.signal(signal.SIGINT, lambda *_: application.quit())
    signal.signal(signal.SIGTERM, lambda *_: application.quit())
    timer = QTimer()
    timer.timeout.connect(lambda: None)
    timer.start(200)
    window.show()
    try:
        return application.exec_()
    finally:
        backend.close()
