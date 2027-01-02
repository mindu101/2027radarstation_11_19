#!/usr/bin/python3
"""ET3 host-side launcher. Opening this window never starts the sensor pipeline."""
from collections import deque
from datetime import datetime
import os
import re
import shlex
import signal
import sys
import time

import yaml
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from control_actions import (ROOT, CONFIG, LOGS, ACTIONS, CONFIRM, FILES, STREAMS,
                             PAGES, command, terminal_command)
from control_metrics import Metrics
from control_view import HEADING, MUTED, STYLE, MapBanner, button, icon, label, layout, point_cloud

ANSI = re.compile(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07]*\x07)')
NAV = ['系统总览', *PAGES, '耗时统计', '配置与文件']


class LogTail:
    """Read bounded chunks, including when the writer rotates or truncates a log."""
    def __init__(self, path, history=False):
        self.path = path
        self.offset = None
        self.inode = None
        self.pending = b''
        self.history = history

    def poll(self, timing_only=False):
        try:
            with self.path.open('rb') as handle:
                stat = os.fstat(handle.fileno())
                if self.offset is None:
                    self.offset = max(0, stat.st_size - 65536) if self.history else stat.st_size
                elif self.inode != stat.st_ino or stat.st_size < self.offset:
                    self.offset, self.pending = 0, b''
                self.inode = stat.st_ino
                if stat.st_size - self.offset > 65536:
                    self.offset, self.pending = stat.st_size - 65536, b''
                handle.seek(self.offset)
                data = self.pending + handle.read(65536)
                self.offset = handle.tell()
        except OSError:
            self.offset = 0
            self.pending = b''
            return []
        lines = data.split(b'\n')
        self.pending = lines.pop()[-65536:]
        if timing_only:
            lines = [line for line in lines if b' ms' in line]
        return [ANSI.sub('', line.decode('utf-8', 'replace')).strip() for line in lines[-120:]]


class Console(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('ET3  ·  雷达站控制台')
        self.setWindowIcon(icon('radar', '#0eaa93', 48))
        self.setMinimumSize(980, 660)
        self.resize(1320, 858)
        self.setStyleSheet(STYLE)
        self.process = None
        self.buttons = []
        self.mode = None
        self.lines = deque(maxlen=1600)
        self.tail = None
        self.streams = {name: LogTail(LOGS / path) for name, path in STREAMS.items()}
        for source in self.streams.values():
            source.poll()
        self.session = LOGS / 'control' / datetime.now().strftime('%Y%m%d-%H%M%S-%f.log')
        self.session.parent.mkdir(parents=True, exist_ok=True)
        base = W.QWidget(objectName='base')
        self.setCentralWidget(base)
        outer = layout(base, gap=0)
        outer.addWidget(self.navigation())
        body = layout(None, True, (26, 18, 26, 20), 16)
        outer.addLayout(body, 1)
        header = layout(None)
        self.title = label('', 'font-size:25px; font-weight:bold;')
        header.addWidget(self.title)
        header.addStretch()
        self.clock = label('', MUTED)
        header.addWidget(self.clock)
        header.addSpacing(8)
        capture = button('  保存截图', self.capture, '', 'camera')
        capture.setToolTip('保存当前控制台画面 · F12')
        header.addWidget(capture)
        body.addLayout(header)
        self.stack = W.QStackedWidget()
        self.stack.addWidget(self.overview())
        for groups in PAGES.values():
            self.stack.addWidget(self.tools(groups))
        logs = self.log_panel()
        self.metrics = Metrics(self.source)
        self.stack.addWidget(self.metrics)
        self.stack.addWidget(self.files())
        view = W.QScrollArea()
        view.setWidgetResizable(True)
        view.setWidget(self.stack)
        view.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff)
        body.addWidget(view, 11)
        body.addWidget(logs, 9)
        self.switch(0)
        self.note('控制台', '已就绪，尚未执行启动命令。')
        self.reload_config()
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(400)
        self.tick()
        W.QShortcut(G.QKeySequence('F12'), self, activated=self.capture)
        W.QShortcut(G.QKeySequence('F11'), self, activated=self.fullscreen)

    def navigation(self):
        rail = W.QWidget(objectName='rail')
        rail.setFixedWidth(199)
        col = layout(rail, True, (14, 26, 14, 21), 6)
        brand = layout(None, pad=(8, 0, 0, 0))
        logo = label('')
        logo.setPixmap(icon('radar', '#50ebcb', 45).pixmap(45))
        brand.addWidget(logo)
        words = layout(None, True, gap=0)
        words.addWidget(label('ET3', 'color:white; font:bold 25px "DejaVu Sans"; letter-spacing:2px;'))
        words.addWidget(label('RADAR STATION', 'color:#98b5cb; font:bold 10px "DejaVu Sans"; letter-spacing:1px;'))
        brand.addLayout(words, 1)
        col.addLayout(brand)
        col.addSpacing(32)
        col.addWidget(label('   工作区', 'color:#819bb3; font-size:12px;'))
        col.addSpacing(4)
        self.nav = []
        for i, (name, glyph) in enumerate(zip(NAV, ['home', 'camera', 'map', 'target', 'check', 'pulse', 'folder'])):
            item = button('   '+name, lambda n=i: self.switch(n), 'nav', glyph, '#b1c8dc')
            item.setCheckable(True)
            item.glyph = glyph
            self.nav.append(item)
            col.addWidget(item)
        col.addStretch()
        col.addWidget(button('   操作手册', lambda: self.open_file('操作手册'), 'nav', 'book', '#b1c8dc'))
        col.addWidget(label('    ET3  /  CA016     ·    2027', 'color:#7995b0; font-size:12px;'))
        return rail

    def switch(self, index):
        self.title.setText(NAV[index])
        self.stack.setCurrentIndex(index)
        if self.stack.currentWidget() is self.metrics:
            self.source.setCurrentText(self.metrics.choice.currentText())
            self.metrics.refresh()
        elif self.source.currentText() in ('仿真 · 点云', '仿真 · GICP', '仿真 · 融合'):
            self.source.setCurrentIndex(0)
        for i, item in enumerate(self.nav):
            item.setChecked(i == index)
            item.setIcon(icon(item.glyph, '#62ecd0' if i == index else '#b1c8dc'))

    def action(self, name, kind='', glyph='', color='#335168'):
        item = button(('  ' if glyph else '') + name, lambda: self.run(name), kind, glyph, color)
        item.setToolTip(shlex.join(ACTIONS[name]))
        self.buttons.append(item)
        return item

    def overview(self):
        page = W.QWidget()
        col = layout(page, True, gap=12)
        self.banner = MapBanner()
        self.banner.setMinimumHeight(204)
        hero = layout(self.banner, True, (25, 19, 20, 22), 9)
        self.subtitle = label('', 'color:#75dfd1; font-size:13px; font-weight:bold;')
        self.headline = label('', 'color:white; font-size:28px; font-weight:bold;')
        hero.addStretch()
        hero.addWidget(self.subtitle)
        hero.addWidget(self.headline)
        row = layout(None, gap=19)
        self.flags = [W.QCheckBox(text) for text in ('跳过编译', '无窗口运行', '不启动相机')]
        for item in self.flags:
            row.addWidget(item)
        row.addStretch()
        hero.addLayout(row)
        hero.addSpacing(8)
        row = layout(None, gap=10)
        for name, kind, glyph, color in [('一键启动', 'go', 'play', '#0b3a39'),
                                         ('重启', 'glass', 'restart', '#edf9ff'),
                                         ('停止链路', 'halt', 'stop', '#ffb7b9')]:
            row.addWidget(self.action(name, kind, glyph, color))
        row.addStretch()
        hero.addLayout(row)
        hero.addStretch()
        col.addWidget(self.banner, 1)
        col.addWidget(label('常用操作', HEADING))
        quick = layout(None, gap=12)
        for name, glyph in [('系统状态', 'pulse'), ('打开监控', 'screen'),
                            ('打开建图', 'map'), ('标定状态', 'target'), ('模型校验', 'check')]:
            item = self.action(name, 'quick', glyph, '#018a7b')
            item.setIconSize(C.QSize(22, 22))
            quick.addWidget(item, 1)
        col.addLayout(quick)
        return page

    def tools(self, groups):
        page = W.QWidget()
        col = layout(page, True, gap=10)
        for title, detail, actions in groups:
            panel = W.QFrame(objectName='tools')
            section = layout(panel, True, (18, 10, 18, 10), 8)
            row = layout(None, gap=16)
            row.addWidget(label(title, HEADING))
            hint = label(detail, MUTED)
            hint.setWordWrap(True)
            row.addWidget(hint, 1)
            section.addLayout(row)
            row = layout(None, gap=8)
            for index, (name, _) in enumerate(actions):
                kind = 'stop' if name.startswith(('停止', '关闭')) else ('main' if index == 0 else '')
                row.addWidget(self.action(name, kind))
            row.addStretch()
            section.addLayout(row)
            col.addWidget(panel, 1)
        return page

    def files(self):
        page = W.QWidget()
        col = layout(page, True, gap=10)
        for title, names in [('配置文件', ['全局配置', '相机配置', '标定配置']),
                             ('运行产物', ['地图目录', '标定结果', '手眼数据', '日志目录', '截图目录']),
                             ('环境与帮助', ['操作手册', '恢复雷达网络', '启动雷达驱动', '更新授权', '清除授权'])]:
            panel = W.QFrame(objectName='tools')
            group = layout(panel, True, (18, 10, 18, 10))
            group.addWidget(label(title, HEADING))
            row = layout(None)
            for name in names:
                if name in FILES:
                    item = button('  '+name, lambda key=name: self.open_file(key), '', 'arrow')
                    item.setToolTip(str(FILES[name]))
                else:
                    item = self.action(name)
                row.addWidget(item)
            row.addStretch()
            group.addLayout(row)
            col.addWidget(panel, 1)
        return page

    def log_panel(self):
        panel = W.QFrame(objectName='panel')
        panel.setMinimumHeight(205)
        col = layout(panel, True, 15, 10)
        top = layout(None, gap=8)
        top.addWidget(label('运行日志', HEADING))
        top.addSpacing(5)
        self.source = W.QComboBox()
        self.source.addItems(['本次会话', *STREAMS])
        self.source.currentIndexChanged.connect(self.change_source)
        top.addWidget(self.source)
        top.addStretch()
        self.task = label('待命', MUTED)
        top.addWidget(self.task)
        self.cancel = button('中断任务', self.interrupt, 'small')
        self.cancel.hide()
        top.addWidget(self.cancel)
        self.pause = button('暂停显示', self.toggle_pause, 'small')
        self.pause.setCheckable(True)
        top.addWidget(self.pause)
        top.addWidget(button('清屏', self.clear_log, 'small'))
        top.addWidget(button('  日志目录', lambda: self.open_file('日志目录'), 'small', 'folder'))
        col.addLayout(top)
        self.text = W.QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(1600)
        col.addWidget(self.text, 1)
        return panel

    def reload_config(self):
        self.mode = None
        self.live_preview = False
        self.preview_stamp = 0
        try:
            cfg = yaml.safe_load(CONFIG.read_text())
            mode = cfg['fusion'].get('input_mode', 'camera_lidar')
            title = {'camera_lidar': '相机 + 激光雷达', 'camera_radio': '相机 + 无线电'}[mode]
            loc = cfg['localization']
            self.headline.setText(title)
            self.mode = mode
            lidar = mode == 'camera_lidar'
            self.flags[2].setEnabled(lidar)
            if not lidar:
                self.flags[2].setChecked(False)
            self.subtitle.setText('启动配置    /    '+(str(loc.get('mode', '')).upper()+' 定位' if lidar else '无线电优先'))
            self.note('配置', f'{title}   ·   {mode}   ·   et3.yaml')
            self.live_preview = lidar and cfg.get('dashboard', {}).get('minimap', {}).get('source') == 'live_cloud'
            if self.live_preview:
                self.banner.pixmap = None
                self.refresh_preview()
                return
            path = CONFIG.parent.parent / loc.get('gicp_map_pcd', 'config/RM2026.pcd')
            self.banner.pixmap, count = point_cloud(path)
            self.banner.caption = f'静态地图   /   {path.name}    ·    {count:,} 点'
            self.note('地图', f'{path.name}   ·   已读取 {count:,} 个有效点')
        except (OSError, KeyError, ValueError, TypeError, AttributeError, IndexError, yaml.YAMLError) as exc:
            if self.mode is None:
                self.headline.setText('启动配置异常')
                self.subtitle.setText('请检查 et3.yaml')
            self.banner.pixmap = None
            self.banner.caption = '地图预览不可用'
            self.note('警告', str(exc))
        self.banner.update()

    def note(self, tag, message):
        timestamp = datetime.now().strftime('%H:%M:%S')
        rows = [f'{timestamp}   [{tag}]  {line}' for line in message.splitlines() if line.strip()]
        if not rows:
            return
        self.lines.extend(rows)
        try:
            with self.session.open('a', encoding='utf-8') as out:
                out.write('\n'.join(rows)+'\n')
        except OSError as exc:
            self.task.setText(f'日志写入失败 {exc.errno}')
        if not self.source.currentIndex() and not self.pause.isChecked():
            self.append(rows)

    def append(self, rows):
        if not rows:
            return
        cursor = self.text.textCursor()
        cursor.movePosition(G.QTextCursor.End)
        cursor.beginEditBlock()
        for line in rows:
            if not self.text.document().isEmpty():
                cursor.insertBlock()
            tone = '#d5e3ef'
            if re.search(r'失败|错误|ERROR|FAIL|超时|警告|WARN', line, re.I):
                tone = '#ffaf86'
            elif re.search(r'完成|PASS|成功|: OK|已就绪', line):
                tone = '#58e3bf'
            elif ' ms' in line:
                tone = '#c9b6ff'
            ros = re.match(r'^\[INFO\] \[(\d{10}\.\d+)\]: (\[[^]]+\]) (.*)', line)
            if ros:
                stamp = datetime.fromtimestamp(float(ros[1])).strftime('%H:%M:%S')
                line = f'{stamp}   {ros[2]}  {ros[3]}'
            prefix = re.match(r'^\d\d:\d\d:\d\d   \[.*?\]  ', line)
            fmt = G.QTextCharFormat()
            if prefix:
                fmt.setForeground(G.QColor('#7fc5eb'))
                cursor.insertText(prefix.group(), fmt)
                line = line[prefix.end():]
            fmt.setForeground(G.QColor(tone))
            cursor.insertText(line, fmt)
        cursor.endEditBlock()
        self.text.setTextCursor(cursor)
        self.text.ensureCursorVisible()

    def change_source(self):
        self.pause.setChecked(False)
        self.pause.setText('暂停显示')
        self.text.clear()
        self.tail = None
        if self.source.currentIndex():
            self.tail = LogTail(LOGS / STREAMS[self.source.currentText()], history=True)
            self.append(['文件末尾 · 含历史记录   /   '+os.path.relpath(self.tail.path, ROOT)])
            if not self.tail.path.exists():
                self.append(['等待生成日志文件…'])
            self.append_tail()
        else:
            self.append(self.lines)

    def append_tail(self):
        self.append(self.tail.poll(timing_only=self.source.currentText() == '仿真 · 点云'))

    def toggle_pause(self):
        self.pause.setText('继续显示' if self.pause.isChecked() else '暂停显示')
        if not self.pause.isChecked():
            if self.tail:
                self.append_tail()
            else:
                self.change_source()

    def clear_log(self):
        if not self.tail:
            self.lines.clear()
        self.text.clear()

    def refresh_preview(self):
        path = LOGS / 'live/et3_preview.npy'
        try:
            stamp = path.stat().st_mtime
            if abs(time.time() - stamp) > 1.0:
                raise ValueError('stale')
            if stamp == self.preview_stamp:
                return
            self.banner.pixmap, count = point_cloud(path)
            self.banner.caption = f'ET3 实时点云    ·    抽样 {count:,} 点'
            self.preview_stamp = stamp
        except (OSError, ValueError, EOFError, IndexError):
            self.banner.pixmap = None
            self.banner.caption = '等待 ET3 实时点云    ·    请启动链路和融合监控'
        self.banner.update()

    def tick(self):
        if self.live_preview and self.stack.currentIndex() == 0:
            self.refresh_preview()
        self.clock.setText(datetime.now().strftime('%Y.%m.%d    %H:%M:%S'))
        if self.process:
            self.task.setText(f'{self.current}   {time.monotonic()-self.started:.1f} s')
        if self.tail and not self.pause.isChecked():
            self.append_tail()
        for name, stream in self.streams.items():
            rows = stream.poll()
            if rows:
                self.note(name, '\n'.join(rows))

    def run(self, name):
        if self.process:
            return
        self.source.setCurrentIndex(0)
        if self.pause.isChecked():
            self.pause.click()
        if name in ('一键启动', '重启'):
            previous = self.mode
            self.reload_config()
            if previous != self.mode:
                self.note('配置', '运行模式发生变化，请检查新配置并再次点击启动。')
                return
        try:
            argv = command(name, self.mode, *(box.isChecked() for box in self.flags))
        except ValueError as exc:
            self.note('错误', str(exc))
            return
        if argv[0].endswith('station_config.py'):
            path, _ = W.QFileDialog.getOpenFileName(self, '选择雷达站位', str(LOGS/'live'), '*.json')
            if not path:
                return
            argv += ['--pose-file', path]
        if name in CONFIRM:
            prompt = CONFIRM[name] + '\n\n' + shlex.join(argv) + '\n\n继续执行？'
            if W.QMessageBox.question(self, name, prompt, W.QMessageBox.Yes | W.QMessageBox.No,
                                      W.QMessageBox.No) != W.QMessageBox.Yes:
                return
        self.note('执行', shlex.join(argv))
        if name in ('更新授权', '容器终端'):
            terminal = terminal_command(argv)
            ok, _ = C.QProcess.startDetached(terminal[0], terminal[1:], str(ROOT))
            self.note('终端', '请在独立终端中操作。' if ok else '终端启动失败，请检查 x-terminal-emulator。')
            return
        self.execute(name, argv)

    def execute(self, name, argv):
        self.current = name
        self.started = time.monotonic()
        self.buffer = b''
        self.cancelled = False
        proc = self.process = C.QProcess(self)
        proc.setWorkingDirectory(str(ROOT))
        env = C.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        env.insert('ET3_CONTROL_PANEL', '1')
        proc.setProcessEnvironment(env)
        proc.setProcessChannelMode(C.QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(self.read_output)
        proc.finished.connect(self.finish)
        proc.errorOccurred.connect(self.on_error)
        for item in self.buttons:
            item.setEnabled(False)
        self.cancel.show()
        self.task.setText(name+'   0.0 s')
        proc.start('setsid', argv)

    def read_output(self):
        self.buffer += bytes(self.process.readAllStandardOutput())
        rows = self.buffer.split(b'\n')
        self.buffer = rows.pop()
        self.note('输出', ANSI.sub('', b'\n'.join(rows).decode('utf-8', 'replace')))

    def on_error(self, error):
        if error == C.QProcess.FailedToStart:
            self.note('错误', self.process.errorString())
            self.finish(-1, C.QProcess.CrashExit)

    def finish(self, code, status):
        self.read_output()
        if self.buffer:
            self.note('输出', ANSI.sub('', self.buffer.decode('utf-8', 'replace')))
        elapsed = time.monotonic() - self.started
        success = code == 0 and status == C.QProcess.NormalExit
        result = '已中断' if self.cancelled else ('完成' if success else f'失败 · 退出码 {code}')
        summary = f'{self.current} · {result} · {elapsed:.2f} s'
        self.note('任务', summary)
        if not success and any('sudo:' in row for row in list(self.lines)[-12:]):
            self.note('提示', '请在“配置与文件”点击“更新授权”，或清除授权后手动输入。')
        self.task.setText(summary)
        self.process.deleteLater()
        self.process = None
        self.cancel.hide()
        for item in self.buttons:
            item.setEnabled(True)

    def interrupt(self):
        proc = self.process
        if not proc:
            return
        if W.QMessageBox.question(self, '中断任务', '仅中断当前脚本，已启动的后台服务可能仍在运行。继续？',
                                  W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
            return
        if self.process is proc:
            self.cancelled = True
            self.signal_task(proc, signal.SIGTERM)
            C.QTimer.singleShot(4000, lambda: self.signal_task(proc, signal.SIGKILL))

    def signal_task(self, proc, sig):
        if self.process is not proc:
            return
        pid = int(proc.processId())
        if pid > 1:
            try:
                if os.getpgid(pid) == pid:
                    os.killpg(pid, sig)
                else:
                    os.kill(pid, sig)
            except ProcessLookupError:
                pass

    def capture(self):
        folder = FILES['截图目录']
        path = folder / (datetime.now().strftime('%Y%m%d-%H%M%S-%f-')+self.title.text()+'.png')
        try:
            folder.mkdir(exist_ok=True, parents=True)
            if not self.grab().save(str(path)):
                raise OSError('无法保存 PNG')
            self.note('截图', f'已保存  {os.path.relpath(path, ROOT)}')
            if not self.process:
                self.task.setText('截图已保存')
        except OSError as exc:
            W.QMessageBox.warning(self, '截图失败', str(exc))

    def open_file(self, key):
        path = FILES[key]
        try:
            if path == FILES['截图目录']:
                path.mkdir(exist_ok=True, parents=True)
            if not path.exists() or not G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(path))):
                raise OSError(f'请检查文件是否已生成及默认打开方式。\n{path}')
        except OSError as exc:
            W.QMessageBox.warning(self, '无法打开', str(exc))

    def fullscreen(self):
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def closeEvent(self, event):
        if self.process:
            W.QMessageBox.information(self, '任务运行中', '请等待当前脚本结束，或点击“中断任务”后退出。')
            event.ignore()
        else:
            event.accept()


if __name__ == '__main__':
    W.QApplication.setAttribute(C.Qt.AA_EnableHighDpiScaling)
    app = W.QApplication(sys.argv)
    translator = C.QTranslator(app)
    if translator.load('qtbase_zh_CN', C.QLibraryInfo.location(C.QLibraryInfo.TranslationsPath)):
        app.installTranslator(translator)
    window = Console()
    window.show()
    sys.exit(app.exec_())
