#!/usr/bin/env python3
"""3D RViz bridge for a live run or rosbag play. Only publishes display markers."""
import json
from pathlib import Path
import sys
import numpy as np
import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from terrain_sensor_layers import SensorLayers, cloud, ramp
from std_msgs.msg import String
from terrain_graph.msg import TerrainGraph
from terrain_scene_3d import Scene, MarkerArray


class Bridge:
    def __init__(self, episode):
        meta = json.loads((episode / "run_metadata.json").read_text())
        self.scene = Scene(
            meta["scene_id"],
            textured=meta["scene_id"] in (1, 2) and rospy.get_param("~textured", False),
        )
        frame = json.loads((episode / "goal_frame_calibration.json").read_text())[
            "map_to_world"
        ]
        self.transform = np.array(
            [
                [frame["r00"], frame["r01"], frame["tx"]],
                [frame["r10"], frame["r11"], frame["ty"]],
            ]
        )
        self.scene.static.extend(
            self.scene.flag(np.array(meta["spawn_world_xyz"][:2]), 0)
        )
        self.scene.static.extend(self.scene.flag(np.array(meta["goal_world_xy"]), 1))
        self.scene_pub, self.graph_pub, self.car_pub = [
            rospy.Publisher("/nav3d/" + name, MarkerArray, queue_size=1, latch=True)
            for name in ("scene", "topology", "vehicle")
        ]
        self.scene_pub.publish(MarkerArray(self.scene.static))
        # Optional full-scene height layer only exists in this display process.
        self.elevation_pub = rospy.Publisher(
            "/nav3d/elevation", PointCloud2, queue_size=1, latch=True
        )
        extent = 16 if meta["scene_id"] == 1 else 30
        xy = np.mgrid[-extent:extent:0.2, -extent:extent:0.2].reshape(2, -1).T
        z = self.scene.interp(xy)
        valid = np.isfinite(z)
        z = z[valid]
        rgb = ramp(
            (z - z.min()) / np.ptp(z),
            [
                (11, 52, 99),
                (10, 147, 173),
                (104, 205, 153),
                (245, 212, 114),
                (251, 117, 70),
            ],
        )
        self.elevation_pub.publish(cloud(np.c_[xy[valid], z + 0.035], rgb))
        self.layers = SensorLayers(self.scene, self.transform)
        rospy.Subscriber("/plane_OccMap", OccupancyGrid, self.layers.grid, queue_size=1)
        rospy.Subscriber(
            "/registered_point_cloud",
            PointCloud2,
            self.layers.scan,
            queue_size=1,
            buff_size=2**24,
        )
        self.sampled = rospy.get_param("~sampled", False)
        self.goal = np.array(meta["goal_world_xy"])
        self.robot = None
        self.trace = []
        self.loc = {}
        self.ids = []
        self.last_t = None
        if self.sampled:
            rospy.Subscriber("/preview/graph", TerrainGraph, self.graph, queue_size=1)
        else:
            rospy.Subscriber(
                "/terrain_graph/informative_graph",
                TerrainGraph,
                self.graph,
                queue_size=1,
            )
            rospy.Subscriber(
                "/terrain_graph/execution_state", String, self.state, queue_size=1
            )
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self.odom, queue_size=1)

    def state(self, msg):
        self.ids = json.loads(msg.data).get("active_path_node_ids", [])

    def graph(self, msg):
        marks, loc = self.scene.topology(msg, self.transform, dense=self.sampled)
        if self.sampled:
            from terrain_graph.sampled_graph import preview_path

            self.ids = preview_path(loc, msg.edges, self.robot, self.goal)
            rospy.loginfo(
                "Sampled preview: %d nodes, %d edges, A* path %d nodes",
                len(loc),
                len(msg.edges),
                len(self.ids),
            )
        self.loc = loc
        self.graph_pub.publish(MarkerArray(marks))

    def odom(self, msg):
        t = msg.header.stamp.to_sec()
        if self.last_t is not None:
            if t < self.last_t:
                self.trace.clear()
            elif t - self.last_t < 0.049:
                return
        self.last_t = t
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        self.robot = pose[:2]
        if (
            not self.trace
            or np.hypot(self.trace[-1].x - p.x, self.trace[-1].y - p.y) > 0.055
        ):
            self.trace.extend(self.scene.surface([pose[:2]], 0.18))
        self.car_pub.publish(
            MarkerArray(
                self.scene.vehicle(pose)
                + self.scene.route(
                    self.loc, self.ids, pose, self.trace, preview=self.sampled
                )
            )
        )


if __name__ == "__main__":
    rospy.init_node("terrain_scene_bridge")
    bridge = Bridge(Path(rospy.myargv()[1]))
    rospy.spin()
