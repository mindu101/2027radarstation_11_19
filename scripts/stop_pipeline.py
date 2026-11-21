#!/usr/bin/env python3
"""只停止当前容器内默认 radar 命名空间的本工程 roslaunch，不关闭其他工程。"""
import os
import signal
import time
from pathlib import Path


def launches():
    result = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().decode().rstrip('\0').split('\0')
            is_launch = any(Path(a).name == 'roslaunch' for a in args)
            other_namespace = any(a.startswith('namespace:=') and a != 'namespace:=radar' for a in args)
            if is_launch and 'et3_localization' in args and 'radar.launch' in args and not other_namespace:
                result.append(int(path.parent.name))
        except (OSError, UnicodeError):
            pass
    return result


pids = launches()
for pid in pids:
    print('停止本工程旧处理链路 PID %d（重新采集背景）。' % pid, flush=True)
    try:
        os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        pass
end = time.monotonic()+25
while time.monotonic() < end and set(pids).intersection(launches()):
    time.sleep(.2)
if set(pids).intersection(launches()):
    raise SystemExit('旧处理链路未能正常退出，停止启动流程以免产生重复节点。')
