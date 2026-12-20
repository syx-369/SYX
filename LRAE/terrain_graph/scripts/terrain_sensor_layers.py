"""Display only. True online OccupancyGrid and registered scan in world coordinates."""
import threading
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField


def cloud(xyz, rgb):
    # RGB8 in RViz expects packed colour bits in a float32 field.
    p = np.empty((len(xyz), 4), np.float32)
    p[:, :3] = xyz
    r, g, b = np.clip(rgb, 0, 255).astype(np.uint32).T
    p[:, 3] = ((r << 16) | (g << 8) | b).view(np.float32)
    msg = PointCloud2()
    msg.header.frame_id = "world"
    msg.height, msg.width = 1, len(p)
    msg.fields = [
        PointField(n, i * 4, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "rgb"))
    ]
    msg.is_dense = True
    msg.point_step, msg.row_step = 16, len(p) * 16
    msg.data = p.tobytes()
    return msg


def ramp(v, colors):
    return np.column_stack([np.interp(v, np.linspace(0, 1, len(c)), c) for c in np.array(colors).T])


class SensorLayers:
    def __init__(self, scene, transform):
        self.scene = scene
        self.transform = transform
        self.z_offset = None
        self.lock = threading.Lock()
        self.risk_pub = rospy.Publisher("/nav3d/risk", PointCloud2, queue_size=1, latch=True)
        self.lidar_pub = rospy.Publisher("/nav3d/laser", PointCloud2, queue_size=1, latch=True)

    def xy(self, p):
        return p @ self.transform[:, :2].T + self.transform[:, 2]

    def grid(self, msg):
        m = msg.info
        a = np.asarray(msg.data).reshape(m.height, m.width)
        row, col = np.where(a >= 0)
        if not len(row):
            return
        xy = self.xy(
            (np.c_[col, row] + 0.5) * m.resolution + [m.origin.position.x, m.origin.position.y]
        )
        with self.lock:
            h = self.scene.interp(xy)
        ok = np.isfinite(h)
        risk = a[row, col][ok] / 98.0
        rgb = ramp(
            risk, [(6, 145, 110), (89, 200, 82), (255, 200, 29), (255, 87, 10), (237, 27, 61)]
        )
        self.risk_pub.publish(cloud(np.c_[xy[ok], h[ok] + 0.045], rgb))

    def scan(self, msg):
        if msg.header.frame_id.strip("/") != "map":
            return
        offsets = {f.name: f.offset for f in msg.fields}
        dtype = np.dtype(
            dict(
                names=list("xyz"),
                formats=["<f4"] * 3,
                offsets=[offsets[k] for k in "xyz"],
                itemsize=msg.point_step,
            )
        )
        raw = np.ndarray(
            (msg.height, msg.width),
            dtype=dtype,
            buffer=msg.data,
            strides=(msg.row_step, msg.point_step),
        )
        p = np.stack([raw[k].ravel() for k in "xyz"], axis=1)
        p = p[np.isfinite(p).all(axis=1)]
        if len(p) < 30:
            return
        xy = self.xy(p[:, :2])
        # The SLAM origin is relative to the first sensor frame. Register a single
        # vertical translation against the display surface; never feed it back.
        if self.z_offset is None:
            with self.lock:
                residual = self.scene.interp(xy) - p[:, 2]
            if np.isfinite(residual).sum() < 30:
                return
            self.z_offset = np.nanpercentile(residual, 65)
        z = p[:, 2] + self.z_offset
        rgb = ramp(
            (z + 0.7) / 4.7,
            [(62, 161, 255), (58, 239, 255), (184, 225, 255), (188, 131, 255), (255, 140, 224)],
        )
        self.lidar_pub.publish(cloud(np.c_[xy, z + 0.065], rgb))
