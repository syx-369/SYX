#!/usr/bin/env python3
"""只截取 informative_graph RViz 窗口。"""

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
            if '"informative_graph.rviz - RViz"' in item)
window_id = int(re.search(r'0x[0-9a-f]+', line).group(), 16)
subprocess.run(['xdotool', 'windowactivate', '--sync', str(window_id)], check=True)
time.sleep(1)
app = QApplication([])
pixmap = app.primaryScreen().grabWindow(window_id)
output = (Path(__file__).resolve().parents[1] / 'artifacts' / 'informative' /
          'informative_graph_rviz.png')
output.parent.mkdir(parents=True, exist_ok=True)
if not pixmap.save(str(output)):
    raise RuntimeError('无法保存 informative graph RViz 截图')
print(output, pixmap.width(), pixmap.height())
