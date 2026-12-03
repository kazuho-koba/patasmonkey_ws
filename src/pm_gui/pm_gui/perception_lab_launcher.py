"""既存の環境認識ツールをオンラインまたはbag再生で起動する。"""
import os
from pathlib import Path
import signal
import sys

from PyQt5.QtCore import QProcess, QTimer
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QFileDialog, QFormLayout, QHBoxLayout, QLabel,
    QLineEdit, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget,
)


class LabLauncher(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('環境認識ツールの起動')
        self.resize(720, 400)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.stateChanged.connect(self.refresh)
        self.process.started.connect(self.on_started)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.process_error)
        self.closing = False
        self.stopping = False

        layout = QVBoxLayout(self)
        form = QFormLayout()
        layout.addLayout(form)
        self.source = QComboBox()
        self.source.addItem('オフライン（bag再生）', 'offline')
        self.source.addItem('オンライン（手押し）', 'online')
        self.source.currentIndexChanged.connect(self.refresh)
        form.addRow('入力', self.source)
        self.bag_path = QLineEdit()
        self.browse = QPushButton('bagフォルダを選択')
        self.browse.clicked.connect(self.choose_bag)
        bag_row = QHBoxLayout()
        bag_row.addWidget(self.bag_path)
        bag_row.addWidget(self.browse)
        form.addRow('bag', bag_row)
        self.mode = QComboBox()
        self.mode.addItem('障害物のみ', 'obstacle_only')
        self.mode.addItem('フル路面評価', 'full_terrain')
        form.addRow('初期表示', self.mode)

        buttons = QHBoxLayout()
        self.start_button = QPushButton('起動')
        self.stop_button = QPushButton('停止')
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.stop)
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.stop_button)
        layout.addLayout(buttons)
        self.status = QLabel('起動待ち')
        layout.addWidget(self.status)
        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setMaximumBlockCount(500)
        layout.addWidget(self.output)
        self.refresh()

    def refresh(self):
        idle = self.process.state() == QProcess.NotRunning
        offline = self.source.currentData() == 'offline'
        self.source.setEnabled(idle)
        self.mode.setEnabled(idle)
        self.bag_path.setEnabled(idle and offline)
        self.browse.setEnabled(idle and offline)
        self.start_button.setEnabled(idle)
        self.stop_button.setEnabled(self.process.state() == QProcess.Running and not self.stopping)

    def choose_bag(self):
        folder = QFileDialog.getExistingDirectory(self, 'metadata.yamlのあるbagフォルダを選択',
                                                  self.bag_path.text() or str(Path.cwd()))
        if folder:
            self.bag_path.setText(folder)

    def start(self):
        """選択を既存launch引数へ渡し、別の入力系へ切り替える前に停止を待つ。"""
        if self.process.state() != QProcess.NotRunning:
            return
        mode = 'mode:=' + self.mode.currentData()
        if self.source.currentData() == 'offline':
            bag = Path(self.bag_path.text().strip()).expanduser()
            if bag.is_file() and bag.suffix in ('.yaml', '.mcap', '.db3'):
                bag = bag.parent
            if not self.bag_path.text().strip() or not (bag / 'metadata.yaml').is_file():
                self.status.setText('metadata.yamlのあるbagフォルダを指定してください')
                return
            args = ['perception_bag_lab.launch.py', 'bag:=' + str(bag.resolve()), mode]
        else:
            # GUIからのオンライン起動は既存の手押し構成を使う。
            args = ['perception_lab.launch.py', 'drive:=false', mode]
        self.output.clear()
        self.status.setText('起動中')
        self.process.start('ros2', ['launch', 'pm_bringup', *args])

    def stop(self):
        """launchへSIGINTを送り、子ノードの終了を待ってから次回起動を許す。"""
        pid = self.process.processId()
        if pid and not self.stopping:
            self.stopping = True
            self.status.setText('終了待ち')
            self.refresh()
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def read_output(self):
        self.output.appendPlainText(bytes(self.process.readAllStandardOutput()).decode('utf-8', errors='replace'))

    def on_started(self):
        if self.closing:
            self.stop()
        else:
            self.status.setText("実行中")

    def process_error(self, error):
        self.status.setText(self.process.errorString())
        if self.closing and error == QProcess.FailedToStart:
            QTimer.singleShot(0, self.close)

    def finished(self, exit_code, exit_status):
        self.read_output()
        self.stopping = False
        self.status.setText(f'終了（コード {exit_code}）')
        self.refresh()
        if self.closing:
            QTimer.singleShot(0, self.close)

    def closeEvent(self, event):
        if self.process.state() == QProcess.NotRunning:
            event.accept()
        else:
            self.closing = True
            self.stop()
            event.ignore()


def main():
    app = QApplication(sys.argv)
    window = LabLauncher()
    window.show()
    return app.exec_()
