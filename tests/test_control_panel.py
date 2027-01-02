#!/usr/bin/python3
"""Offscreen launcher checks. No devices, Docker, or production services are started."""
import os
import subprocess
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import control_panel as panel
from control_metrics import summarize
from control_actions import ACTIONS, FILES, STREAMS, command
from PyQt5 import QtWidgets as W


class ControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication([])

    def setUp(self):
        work = tempfile.TemporaryDirectory(dir=ROOT)
        self.addCleanup(work.cleanup)
        self.work = Path(work.name)
        for change in [patch.object(panel, 'LOGS', self.work),
                       patch.dict(FILES, {'截图目录': self.work / 'screenshots'})]:
            change.start()
            self.addCleanup(change.stop)
        self.ui = panel.Console()
        self.ui.show()
        self.app.processEvents()
        self.addCleanup(self.ui.close)

    def wait_done(self):
        deadline = time.monotonic() + 5
        while self.ui.process and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(.01)
        self.assertIsNone(self.ui.process)

    def test_auth_isolation(self):
        helper = ROOT / 'scripts/radar_auth.py'
        response = subprocess.run([helper, 'prompt'], capture_output=True)
        self.assertNotEqual(response.returncode, 0)
        self.assertEqual(response.stdout, b'')
        driver = self.work / 'radar.sh'
        driver.write_text('#!/bin/bash\nprintf "%s %s" "$1" "${SUDO_ASKPASS:-unset}"\n')
        driver.chmod(0o700)
        env = dict(os.environ, ET3_RADAR_DOCKER=str(self.work), ET3_CONTROL_PANEL='1', DISPLAY='')
        env.pop('SUDO_ASKPASS', None)
        wrapper = ROOT / 'scripts/radar-driver.sh'
        result = subprocess.run([wrapper, 'up'], env=env, stdin=subprocess.DEVNULL, capture_output=True)
        self.assertEqual(result.stdout, b'up unset')
        self.assertNotEqual(subprocess.run([wrapper, 'shell'], env=env, capture_output=True).returncode, 0)

    def test_live_banner_expires(self):
        import numpy as np
        path = self.work / 'live/et3_preview.npy'
        path.parent.mkdir(exist_ok=True)
        np.save(path, np.array([[1., 0., 2.], [2., 3., 0.]], dtype=np.float32))
        self.ui.refresh_preview()
        self.assertFalse(self.ui.banner.pixmap.isNull())
        self.assertIn('ET3 实时点云', self.ui.banner.caption)
        old = time.time() - 3
        os.utime(path, (old, old))
        self.ui.refresh_preview()
        self.assertIsNone(self.ui.banner.pixmap)

    def test_timing_samples(self):
        rows = [f'[TRACK] buffer=120.0 ms update={i}.0 ms' for i in range(1, 71)]
        rows += ['[VISION] predict=1.80 ms track+armor=0.45 ms projection=0.20 ms',
                 '[CLUSTER/low] points=2 clusters=0 detections=0 process=0.10 ms']
        stats = {name: values for name, *values in summarize(rows)}
        self.assertEqual(stats['轨迹更新'], [60, 70, 40.5, 67, 70])
        self.assertEqual(stats['跟踪与装甲识别'][1], 0.45)
        self.assertEqual(stats['低频聚类'][1], 0.1)
        self.assertNotIn('高频聚类', stats)

    def test_buttons_and_flags(self):
        names = {item.text().strip() for item in self.ui.buttons}
        self.assertEqual(names, set(ACTIONS))
        for name in names:
            arg = Path(ACTIONS[name][0])
            if not arg.is_absolute():
                self.assertTrue(os.access(ROOT / arg, os.X_OK), name)
        self.assertEqual(command('重启', 'camera_lidar', True, True, True),
                         ['./start.sh', 'restart', '--no-build', '--headless', '--no-camera'])
        self.assertEqual(command('一键启动', 'camera_radio', True, True, True),
                         ['./start.sh', 'start', '--no-build', '--headless'])
        self.assertEqual(command('停止链路', 'camera_radio', True, True, True), ['./start.sh', 'stop'])
        for index, item in enumerate(self.ui.nav):
            item.click()
            self.assertEqual(self.ui.stack.currentIndex(), index)
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.No), \
                patch.object(self.ui, 'execute') as execute:
            self.ui.run('停止建图')
            execute.assert_not_called()

    def test_job_and_capture(self):
        fake = ['/usr/bin/python3', '-c', "print('实测内容');print('second line')"]
        with patch.dict(ACTIONS, {'模型校验': fake}):
            next(item for item in self.ui.buttons if item.text().strip() == '模型校验').click()
            self.assertTrue(all(not item.isEnabled() for item in self.ui.buttons))
            self.wait_done()
        self.assertIn('实测内容', self.ui.text.toPlainText())
        self.assertIn('模型校验 · 完成', self.ui.task.text())
        self.assertTrue(all(item.isEnabled() for item in self.ui.buttons))
        self.ui.execute('故障测试', ['/usr/bin/python3', '-c', 'raise SystemExit(7)'])
        self.wait_done()
        self.assertIn('退出码 7', self.ui.task.text())
        self.ui.capture()
        path = next(FILES['截图目录'].glob('*.png'))
        self.assertEqual(panel.G.QImage(str(path)).size(), self.ui.size())
        self.ui.clear_log()
        self.assertIn('实测内容', self.ui.session.read_text())

    def test_invalid_config_prevents_start(self):
        bad = self.work / 'bad.yaml'
        bad.write_text('fusion: [')
        with patch.object(panel, 'CONFIG', bad), patch.object(self.ui, 'execute') as execute:
            self.ui.run('一键启动')
            self.ui.run('一键启动')
            execute.assert_not_called()
            self.assertIsNone(self.ui.mode)

    def test_stream(self):
        log = self.work / STREAMS['视觉检测']
        log.parent.mkdir()
        log.write_bytes(b'initial\npartial')
        self.ui.tick()
        self.assertNotIn('partial', self.ui.text.toPlainText())
        self.ui.pause.click()
        with log.open('ab') as out:
            out.write(b'-done\n')
        self.ui.tick()
        self.assertNotIn('partial-done', self.ui.text.toPlainText())
        self.ui.pause.click()
        self.assertIn('partial-done', self.ui.text.toPlainText())
        self.ui.source.setCurrentText('视觉检测')
        self.assertIn('含历史记录', self.ui.text.toPlainText())
        log.write_text('short\n')
        self.ui.tick()
        self.assertIn('short', self.ui.text.toPlainText())
        log.rename(log.with_suffix('.old'))
        log.write_text('rotated log\n')
        self.ui.tick()
        self.assertIn('rotated log', self.ui.text.toPlainText())

    def test_interrupt(self):
        self.ui.execute('测试', ['/usr/bin/sleep', '30'])
        self.assertTrue(self.ui.process.waitForStarted())
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            self.ui.interrupt()
        self.wait_done()
        self.assertIn('已中断', self.ui.task.text())


if __name__ == '__main__':
    unittest.main()
