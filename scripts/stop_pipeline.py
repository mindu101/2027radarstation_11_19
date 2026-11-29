#!/usr/bin/env python3
# 来源：按本工程命名空间、启动文件和 Master 端口识别需要停止的 roslaunch。
"""只停止当前容器内默认 radar 命名空间的本工程 roslaunch，不关闭其他工程。"""
import os
import signal
import time
from pathlib import Path


def find_pipeline_process_ids():
    process_ids = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            arguments = path.read_bytes().decode().rstrip('\0').split('\0')
            is_roslaunch = any(Path(argument).name == 'roslaunch' for argument in arguments)
            launches_radar_package = (
                ('et3_localization' in arguments and 'radar.launch' in arguments)
                or ('et3_camera_bridge' in arguments and 'camera_radio.launch' in arguments)
            )
            has_other_namespace = any(
                argument.startswith('namespace:=') and argument != 'namespace:=radar'
                for argument in arguments
            )
            has_other_port = any(
                argument.startswith('--port=') and argument != '--port=11321'
                for argument in arguments
            )
            # 独立 master 上的集成测试与其他命名空间中的链路不参与这次停止。
            if is_roslaunch and launches_radar_package and not has_other_namespace and not has_other_port:
                process_ids.append(int(path.parent.name))
        except (OSError, UnicodeError):
            pass
    return process_ids


pipeline_process_ids = find_pipeline_process_ids()
for process_id in pipeline_process_ids:
    print('停止本工程旧处理链路 PID %d（重新采集背景）。' % process_id, flush=True)
    try:
        os.kill(process_id, signal.SIGINT)
    except ProcessLookupError:
        pass
original_process_ids = set(pipeline_process_ids)
deadline = time.monotonic() + 25
while time.monotonic() < deadline and original_process_ids.intersection(find_pipeline_process_ids()):
    time.sleep(.2)
if original_process_ids.intersection(find_pipeline_process_ids()):
    raise SystemExit('旧处理链路未能正常退出，停止启动流程以免产生重复节点。')
