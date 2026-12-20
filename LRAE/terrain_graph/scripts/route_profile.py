"""RViz replay camera and ground profile for recorded runs. No planner imports."""
import numpy as np
from PyQt5 import QtCore, QtGui


class Profile:
    def __init__(self, scene, samples):
        self.t = samples[:, 0]
        self.d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(samples[:, 1:3], axis=0), axis=1))]
        self.z = scene.interp(samples[:, 1:3])
        self.lo = np.floor(min(-0.15, self.z.min()) * 2) / 2
        self.hi = np.ceil(max(0.35, self.z.max()) * 2) / 2
        self.x = 311 + 899 * self.d / max(self.d[-1], 1e-6)
        self.y = 609 - 80 * (self.z - self.lo) / (self.hi - self.lo)
        self.poly = QtGui.QPolygonF([QtCore.QPointF(x, y) for x, y in zip(self.x, self.y)])

    def draw(self, p, box, text, t):
        j = min(len(self.t) - 1, np.searchsorted(self.t, t))
        x, y = self.x[j], self.y[j]
        box(24, 508, 1232, 119)
        text(44, 537, "沿途地面高程", 16, "#bcd2de", True)
        text(44, 574, "%.2f m" % self.z[j], 29, "#68ebdc", True)
        text(44, 605, "全程高差  %.2f m" % np.ptp(self.z), 15)
        for h in np.linspace(self.lo, self.hi, 3):
            yp = 609 - 80 * (h - self.lo) / (self.hi - self.lo)
            text(228, round(yp) + 4, "%+.2f m" % h, 12, "#a1bbcb")
            p.setPen(QtGui.QPen(QtGui.QColor("#425464"), 1, QtCore.Qt.DashLine))
            p.drawLine(QtCore.QPointF(311, yp), QtCore.QPointF(1210, yp))
        p.setPen(QtGui.QPen(QtGui.QColor("#9cacba"), 2))
        p.drawPolyline(self.poly)
        p.save()
        p.setClipRect(QtCore.QRectF(310, 511, x - 310, 110))
        p.setPen(QtGui.QPen(QtGui.QColor("#68ebdc"), 3))
        p.drawPolyline(self.poly)
        p.restore()
        p.setPen(QtGui.QPen(QtGui.QColor("#ffcf67"), 1.5))
        p.drawLine(QtCore.QPointF(x, 527), QtCore.QPointF(x, 610))
        p.setBrush(QtGui.QColor("#ffcf67"))
        p.drawEllipse(QtCore.QPointF(x, y), 5, 5)
        text(int(min(x + 7, 1139)), 522, "%.1f m" % self.d[j], 13, "#ffcf67", True)


def side_view(view, scene, elapsed, zoom, focus):
    from scipy.interpolate import PchipInterpolator

    keys = (
        [
            [0, 6.25, 0.69, 5.6],
            [16, 6.14, 0.60, 7],
            [32, 5.59, 0.38, 7.7],
            [48, 5.51, 0.33, 7.2],
            [65, 5.55, 0.39, 7.2],
            [92, 5.85, 0.33, 8.8],
            [110, 6.09, 0.39, 7.2],
            [123, 5.85, 0.32, 7.7],
            [140, 5.07, 0.35, 8.5],
            [161, 5.35, 0.54, 10],
            [179, 5.8, 0.41, 9],
            [198, 5.5, 0.29, 7.6],
            [218, 5.52, 0.33, 7.4],
            [230, 5.55, 0.52, 9],
        ]
        if scene == 1
        else [
            [0, 4.55, 0.42, 5],
            [20, 4.9, 0.31, 7],
            [45, 4.91, 0.21, 8.5],
            [65, 5.2, 0.34, 8],
            [80, 5.45, 0.30, 8],
            [105, 5.45, 0.32, 8],
            [130, 5.6, 0.44, 8],
            [200, 5.45, 0.42, 9],
        ]
    )
    keys = np.array(keys)
    yaw, pitch, dist = PchipInterpolator(keys[:, 0], keys[:, 1:], axis=0)(min(elapsed, keys[-1, 0]))
    focus[2] -= 0.45 * (1 - zoom)
    view.subProp("Pitch").setValue(float(pitch * (1 - zoom) + 0.9 * zoom))
    view.subProp("Distance").setValue(float(dist * (1 - zoom) + (47 if scene == 1 else 32) * zoom))
    view.subProp("Yaw").setValue(float(yaw))
    pitch = pitch * (1 - zoom) + 0.9 * zoom
    return focus + dist * np.array(
        [np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), np.sin(pitch)]
    )


class Foreground:
    """Fade only scenery in the camera-to-vehicle corridor."""

    def __init__(self, world):
        self.boxes = []
        for m in world.static:
            if m.ns != "object":
                continue
            p = np.array([[v.x, v.y, v.z] for v in m.points])
            self.boxes.append((p.min(0) - 1.15, p.max(0) + 1.15, m))

    def update(self, pose, camera):
        ray = np.linspace(pose[:3], camera, 42)
        changed = []
        for lo, hi, m in self.boxes:
            alpha = 0.08 if np.any(((ray >= lo) & (ray <= hi)).all(axis=1)) else 1.0
            if m.color.a != alpha:
                m.color.a = alpha
                for c in m.colors:
                    c.a = alpha
                changed.append(m)
        return changed
