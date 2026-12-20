#!/usr/bin/env python3
"""只截取 Gazebo 和核验用 RViz 窗口，最多两个输出文件。"""
import re
import subprocess
import time
from pathlib import Path
from PyQt5.QtWidgets import QApplication
app=QApplication([])
tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
out=Path(__file__).parent/'artifacts';out.mkdir(exist_ok=True)
for title,filename in [('Gazebo','gazebo_scene1.png'),('terrain.rviz','rviz_terrain.png')]:
    for line in tree.splitlines():
        if ('"'+title) in line:
            wid=int(re.search(r'0x[0-9a-f]+',line).group(),16)
            subprocess.run(['xdotool','windowactivate','--sync',str(wid)],check=True)
            time.sleep(1)
            pix=app.primaryScreen().grabWindow(wid)
            if not pix.save(str(out/filename)): raise RuntimeError(filename)
            print(filename,wid,pix.width(),pix.height());break
