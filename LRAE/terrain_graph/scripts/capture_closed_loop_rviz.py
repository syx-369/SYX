#!/usr/bin/env python3
"""截取 Greedy closed-loop RViz 窗口，避免采集整块桌面。"""

import re
import subprocess
import time
from pathlib import Path

from PyQt5.QtWidgets import QApplication


subprocess.run(
    ['xdotool', 'search', '--name', 'ROS 1 End-of-Life', 'key', 'Return'],
    check=False)
tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
line = next(item for item in tree.splitlines()
            if '"greedy_closed_loop.rviz - RViz"' in item)
window_id = int(re.search(r'0x[0-9a-f]+', line).group(), 16)
subprocess.run(['xdotool', 'windowactivate', '--sync', str(window_id)], check=True)
time.sleep(1)
app = QApplication([])
pixmap = app.primaryScreen().grabWindow(window_id)
output = (Path(__file__).resolve().parents[1] / 'artifacts' / 'closed_loop' /
          'greedy_closed_loop_rviz.png')
output.parent.mkdir(parents=True, exist_ok=True)
if not pixmap.save(str(output)):
    raise RuntimeError('无法保存 Greedy closed-loop RViz 截图')
print(output, pixmap.width(), pixmap.height())
