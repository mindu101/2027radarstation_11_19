"""Summarize the actual sampled timings in ET3 node logs, without adding parallel stages."""
from collections import defaultdict
import math
import re
from statistics import mean

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from control_actions import LOGS, STREAMS
from control_view import HEADING, MUTED, button, label, layout

SOURCES = ['雷达与融合', '视觉检测', '相机与无线电', '仿真 · 点云', '仿真 · GICP', '仿真 · 融合']
METRICS = [
    ('GICP 配准', 'GICP', 'align'), ('前景提取', 'LiDAR', 'filter'),
    ('高频聚类', 'CLUSTER/high', 'process'), ('低频聚类', 'CLUSTER/low', 'process'),
    ('轨迹更新', 'TRACK', 'update'), ('融合状态估计', 'FUSION', 'estimate'),
    ('车辆推理', 'VISION', 'predict'), ('跟踪与装甲识别', 'VISION', 'track+armor'),
    ('地图投影', 'VISION', 'projection'),
]
PATTERNS = [(title, re.compile(r'\['+re.escape(tag)+r'\].*?\s'+re.escape(field)+r'=([0-9.]+) ms'))
            for title, tag, field in METRICS]


def summarize(lines):
    samples = defaultdict(list)
    for line in lines:
        for name, pattern in PATTERNS:
            match = pattern.search(line)
            if match:
                try:
                    value = float(match.group(1))
                except ValueError:
                    continue
                if math.isfinite(value):
                    samples[name].append(value)
    for name, _ in PATTERNS:
        if samples[name]:
            values = samples[name][-60:]
            count = len(values)
            yield name, count, values[-1], mean(values), sorted(values)[math.ceil(count*.95)-1], max(values)


class Metrics(W.QFrame):
    def __init__(self, source):
        super().__init__(objectName='tools')
        col = layout(self, True, 16, 10)
        row = layout(None)
        row.addWidget(label('分阶段耗时  /  ms', HEADING))
        row.addStretch()
        self.choice = W.QComboBox()
        self.choice.addItems(SOURCES)
        row.addWidget(self.choice)
        row.addWidget(button('刷新统计', self.refresh, 'small', 'restart'))
        col.addLayout(row)
        self.info = label('', MUTED)
        col.addWidget(self.info)
        self.table = W.QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(['计算阶段', '样本数', '最近值', '平均值', 'P95', '最大值'])
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.horizontalHeader().setDefaultAlignment(C.Qt.AlignCenter)
        self.table.verticalHeader().setDefaultSectionSize(40)
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(W.QAbstractItemView.NoSelection)
        self.table.setShowGrid(False)
        self.table.setAlternatingRowColors(True)
        self.table.setStyleSheet('QTableWidget {border:0; background:white; alternate-background-color:#f3f8fa;}'
                                 'QHeaderView::section {background:#e7eff4; color:#455c72; border:0; padding:7px;}')
        col.addWidget(self.table, 1)
        self.choice.currentTextChanged.connect(source.setCurrentText)
        self.choice.currentTextChanged.connect(self.refresh)

    def refresh(self):
        path = LOGS / STREAMS[self.choice.currentText()]
        try:
            with path.open('rb') as stream:
                stream.seek(max(0, path.stat().st_size-256*1024))
                stats = list(summarize(stream.read(256*1024).decode('utf-8', 'replace').splitlines()))
        except OSError:
            stats = []
        self.table.setRowCount(len(stats))
        self.info.setText('日志快照（含历史）  ·  每阶段最多 60 条采样，按最近一次刷新统计'
                          if stats else '暂无计时样本。运行对应链路或全链路测试后，点击刷新统计。')
        for row, values in enumerate(stats):
            for col, value in enumerate(values):
                item = W.QTableWidgetItem(str(value) if col < 2 else f'{value:.3f}')
                item.setTextAlignment(C.Qt.AlignCenter)
                if col == 3:
                    item.setForeground(G.QColor('#007c6b'))
                    font = item.font()
                    font.setBold(True)
                    item.setFont(font)
                self.table.setItem(row, col, item)
