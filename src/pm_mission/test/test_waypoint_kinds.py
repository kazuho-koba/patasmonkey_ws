"""必須到達属性の保存・ROS往復・Qt編集を検証する。"""
import copy
from pathlib import Path
from types import SimpleNamespace
import pytest
from pm_mission.model import load_document,save_document,validate,to_message,from_message,ATTRIBUTES,LABELS


def test_visit_yaml_and_ros_roundtrip(tmp_path):
    mission=load_document(Path(__file__).resolve().parents[1]/'missions/home.yaml')
    mission['waypoints'][1]['attribute']='visit'
    save_document(tmp_path/'mission.yaml',mission)
    saved=load_document(tmp_path/'mission.yaml')
    assert from_message(to_message(saved))==saved
    assert ATTRIBUTES.index('confirm')==4 and ATTRIBUTES.index('visit')==5
    assert to_message(saved).waypoints[1].attribute==5
    broken=copy.deepcopy(saved);broken['waypoints'][-1]['attribute']='visit'
    with pytest.raises(ValueError):validate(broken,True)


def test_qt_editor_can_select_required_visit(tmp_path):
    from PyQt5.QtWidgets import QApplication
    import yaml
    from pm_mission.app import MissionWindow
    from pm_mission.backend import Events
    app=QApplication.instance() or QApplication([])
    config=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/mission.yaml').read_text())
    config['map'].update(online_tiles_enabled=False,tile_cache_dir=str(tmp_path/'tiles'))
    # 実機・ROS serviceへ接続せず属性comboのdocument更新だけを検証する。
    window=MissionWindow(config,SimpleNamespace(client=SimpleNamespace(service_is_ready=lambda:False)),Events());window.timer.stop()
    window.document=load_document(Path(__file__).resolve().parents[1]/'missions/home.yaml');window.refresh()
    combo=window.table.cellWidget(1,3)
    assert '必ず寄る点' in [combo.itemText(i) for i in range(combo.count())]
    combo.setCurrentIndex(ATTRIBUTES.index('visit'))
    assert window.document['waypoints'][1]['attribute']=='visit'
    assert '必須' in LABELS[ATTRIBUTES.index('goal')]
    window.dirty=False;window.close();app.processEvents()


def test_reverse_route(tmp_path, monkeypatch):
    """新規経路と周回経路の反転で、地点の属性や保存済みファイルが変わらないことを確認する。"""
    from PyQt5.QtWidgets import QApplication, QFileDialog
    import yaml
    from pm_mission.app import MissionWindow
    from pm_mission.backend import Events

    app = QApplication.instance() or QApplication([])
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'config/mission.yaml').read_text())
    config['map'].update(online_tiles_enabled=False, tile_cache_dir=str(tmp_path / 'tiles'))
    backend = SimpleNamespace(client=SimpleNamespace(service_is_ready=lambda: False))
    window = MissionWindow(config, backend, Events())
    window.timer.stop()
    try:
        assert not window.reverse_button.isEnabled()
        window.add(35., 139.)
        assert not window.reverse_button.isEnabled()
        window.add(35.001, 139.001)
        window.reverse_button.click()
        assert window.document['waypoints'][0]['latitude'] == 35.001
        validate(window.document, for_submission=True)

        mission = load_document(root / 'missions/home.yaml')
        points = mission['waypoints']
        for axis in ('latitude', 'longitude'):
            points[-1][axis] = points[0][axis]
        points[1].update(attribute='pause', pause_sec=12., note='交差点')
        points[2]['attribute'] = 'visit'
        points[3]['attribute'] = 'confirm'
        path = tmp_path / 'loop.yaml'
        save_document(path, mission)
        monkeypatch.setattr(QFileDialog, 'getOpenFileName', lambda *args: (str(path), ''))
        window.dirty = False
        window.load()
        window.table.selectRow(1)
        window._uploaded_fingerprint = window._document_fingerprint
        window.reverse_button.click()
        result = validate(window.document, for_submission=True)
        assert result['waypoints'][1:-1] == points[-2:0:-1]
        assert window.table.currentRow() == len(points) - 2
        assert window.dirty and result['revision'] == mission['revision'] + 1
        assert window._uploaded_fingerprint != window._document_fingerprint
        assert load_document(path) == mission
        assert from_message(to_message(result)) == result
        window.reverse_button.click()
        assert window.document['waypoints'] == points
        assert window.selected == 1
    finally:
        window.dirty = False
        window.close()
        app.processEvents()


def test_direct_goal_click_and_upload(tmp_path, monkeypatch):
    """実機に接続せず、測位と地図操作から送付要求までを確認する。"""
    import time
    import yaml
    from PyQt5.QtCore import QPoint, Qt
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QApplication
    from pm_mission.app import MissionWindow
    from pm_mission.backend import Events, MissionBackend
    app = QApplication.instance() or QApplication([])
    config = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/mission.yaml').read_text())
    config['map'].update(online_tiles_enabled=False, tile_cache_dir=str(tmp_path/'tiles'))
    sent, errors = [], []
    events = Events()
    backend = SimpleNamespace(client=SimpleNamespace(service_is_ready=lambda: True),
                              latest_fix=None, events=events,
                              submit=lambda doc, rid: sent.append(to_message(doc)))
    window = MissionWindow(config, backend, events)
    window.timer.stop()
    monkeypatch.setattr(window, 'fail', errors.append)
    window.show()
    app.processEvents()
    canvas = window.map
    target = canvas.rect().center()+QPoint(50, -30)
    window.direct.click()
    QTest.mouseClick(canvas, Qt.LeftButton, pos=target)
    assert errors and not window.document['waypoints']
    fix = SimpleNamespace(status=SimpleNamespace(status=0), latitude=35., longitude=139.)
    MissionBackend.fix(backend, fix)
    fix.status.status = -1
    MissionBackend.fix(backend, fix)
    assert backend.latest_fix is None
    backend.latest_fix = (time.monotonic()-3, 35., 139.)
    QTest.mouseClick(canvas, Qt.LeftButton, pos=target)
    assert len(errors) == 2 and window.direct.isChecked()
    fix.status.status = 0
    MissionBackend.fix(backend, fix)
    QTest.mousePress(canvas, Qt.LeftButton, pos=target)
    QTest.mouseRelease(canvas, Qt.LeftButton, pos=target+QPoint(30, 0))
    QTest.mouseClick(canvas, Qt.RightButton, pos=target)
    assert not window.document['waypoints']
    goal = canvas.coordinate(target)
    QTest.mouseClick(canvas, Qt.LeftButton, pos=target)
    points = window.document['waypoints']
    assert [p['attribute'] for p in points] == ['start', 'goal']
    assert [(p['latitude'], p['longitude']) for p in points] == [(35., 139.), goal]
    assert not window.direct.isChecked() and not sent
    # 車両が画面外にある場合も始点と終点の両方を見渡せる。
    canvas.set_center(35.01, 139.01)
    canvas.set_zoom(22)
    canvas.show_endpoints()
    for point in points:
        assert canvas.rect().contains(canvas.pixel(point["latitude"], point["longitude"]).toPoint())
    original = copy.deepcopy(window.document)
    window.direct.click()
    monkeypatch.setattr(window, 'discard_or_save', lambda: False)
    QTest.mouseClick(canvas, Qt.LeftButton, pos=target)
    assert window.document == original and not sent
    window.send_button.click()
    assert len(sent) == 1 and from_message(sent[0]) == validate(original, True)
    assert not window.direct.isEnabled()
    window.pending = None
    window.dirty = False
    monkeypatch.setattr(window, 'discard_or_save', lambda: True)
    window.close()
    app.processEvents()
