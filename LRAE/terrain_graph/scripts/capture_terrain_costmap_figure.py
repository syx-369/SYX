#!/usr/bin/env python3
"""从真实 ROS 地形网格保存原始快照及固定色标论文图，不修改地图数值。"""

import argparse
import json
from pathlib import Path
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.patches import Patch
import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Empty


def map_colors(raw):
    """连续蓝—青—绿—黄—红，饱和阻断格为最高代价，未知单独保留。"""
    cmap = plt.get_cmap('jet')
    risk = np.clip(raw.astype(float) / 98., 0., 1.)
    rgba = cmap(risk)
    rgba[raw < 0] = matplotlib.colors.to_rgba('#d8dee5')
    return cmap, rgba


def colored_cloud(message):
    info = message.info
    raw = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
    _, rgba = map_colors(raw)
    rows, cols = np.nonzero(raw >= 0)
    rgb = (rgba[rows, cols, :3] * 255).round().astype(np.uint32)
    packed = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
    points = [(info.origin.position.x + (col + .5)*info.resolution,
               info.origin.position.y + (row + .5)*info.resolution,
               .03, int(color)) for row, col, color in zip(rows, cols, packed)]
    fields = [PointField('x', 0, PointField.FLOAT32, 1),
              PointField('y', 4, PointField.FLOAT32, 1),
              PointField('z', 8, PointField.FLOAT32, 1),
              PointField('rgb', 12, PointField.UINT32, 1)]
    return point_cloud2.create_cloud(message.header, fields, points)


def render(message, prefix, topic, title, full_extent=False):
    info = message.info
    raw = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
    if np.any((raw < -1) | (raw > 100)):
        raise ValueError('地形网格包含超出 [-1,100] 的数值')
    # 与 TerrainGrid.query 一致：0..98 -> raw/98，>=99 阻断，-1 未知。
    known = raw >= 0
    traversable = known & (raw < 99)
    blocked = raw >= 99
    if not known.any():
        raise ValueError('地图尚无已观测格')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(prefix) + '.npz', raw=raw,
                        resolution=info.resolution,
                        origin_xy=[info.origin.position.x, info.origin.position.y],
                        stamp=message.header.stamp.to_sec(),
                        frame_id=message.header.frame_id)
    stats = dict(topic=topic, frame_id=message.header.frame_id,
                 stamp_sim_s=message.header.stamp.to_sec(),
                 resolution_m=info.resolution, width=info.width, height=info.height,
                 known_cells=int(known.sum()), blocked_cells=int(blocked.sum()),
                 traversable_cells=int(traversable.sum()),
                 risk_range=[float(raw[traversable].min() / 98.),
                             float(raw[traversable].max() / 98.)]
                 if traversable.any() else None,
                 mapping={'unknown': '-1 -> gray',
                          'traversable': '0..98 -> raw/98, continuous jet gradient [0,1]',
                          'blocked': '99..100 -> saturated risk 1 (red)'},
                 interpolation='nearest; no smoothing or data rescaling')
    Path(str(prefix) + '.json').write_text(
        json.dumps(stats, ensure_ascii=False, indent=2), encoding='utf-8')
    plt.rcParams['font.sans-serif'] = ['WenQuanYi Micro Hei', 'Noto Sans CJK SC',
                                     'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    cmap, rgba = map_colors(raw)
    x0, y0 = info.origin.position.x, info.origin.position.y
    x1, y1 = x0 + info.width * info.resolution, y0 + info.height * info.resolution
    fig, ax = plt.subplots(figsize=(9.2, 7.5), constrained_layout=True)
    ax.imshow(rgba, origin='lower', interpolation='nearest',
              extent=(x0, x1, y0, y1))
    rows, cols = np.nonzero(known)
    pad = 6 * info.resolution
    ax.set_xlim((x0,x1) if full_extent else (
        x0 + cols.min()*info.resolution - pad,
        x0 + (cols.max()+1)*info.resolution + pad))
    ax.set_ylim((y0,y1) if full_extent else (
        y0 + rows.min()*info.resolution - pad,
        y0 + (rows.max()+1)*info.resolution + pad))
    ax.set_aspect('equal')
    ax.set_facecolor('#d8dee5')
    coordinate_label = '世界坐标' if message.header.frame_id == 'world' else '地图坐标'
    ax.set_xlabel(coordinate_label + ' x / m', fontsize=12)
    ax.set_ylabel(coordinate_label + ' y / m', fontsize=12)
    ax.set_title(title, fontsize=16, pad=12)
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=Normalize(0, 1), cmap=cmap),
                      ax=ax, fraction=0.045, pad=0.035)
    cb.set_ticks([0, .25, .5, .75, 1])
    cb.set_label('归一化地形通行代价（0：低，1：不可通行）', fontsize=11)
    if (raw < 0).any() or not full_extent:
        ax.legend(handles=[Patch(facecolor='#d8dee5', label='未知区域')],
                  loc='upper left', framealpha=.95)
    fig.savefig(str(prefix) + '.png', dpi=300)
    fig.savefig(str(prefix) + '.svg')
    plt.close(fig)
    print(json.dumps(stats, ensure_ascii=False), flush=True)
    print('FIGURE=' + str(prefix) + '.png', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/terrain_graph/global_known_map')
    parser.add_argument('--output-prefix', required=True)
    parser.add_argument('--wait-after-first-map', type=float, default=0.)
    parser.add_argument('--timeout-wall', type=float, default=240.)
    parser.add_argument('--title', default='场景二：在线已观测地形通行代价图')
    parser.add_argument('--input-snapshot', help='直接渲染已经保存的原始 npz 地图')
    parser.add_argument('--publish-colored-cloud', action='store_true')
    parser.add_argument('--pause-for-screenshot', action='store_true')
    parser.add_argument('--full-extent', action='store_true')
    args = parser.parse_args()
    prefix = Path(args.output_prefix).resolve()
    if any(Path(str(prefix) + suffix).exists()
           for suffix in ('.png', '.svg', '.npz', '.json')):
        raise SystemExit('拒绝覆盖已有快照，请指定新的 output-prefix')
    if args.input_snapshot:
        data = np.load(args.input_snapshot, allow_pickle=False)
        message = OccupancyGrid()
        raw = data['raw']
        message.info.height, message.info.width = raw.shape
        message.info.resolution = float(data['resolution'])
        message.info.origin.position.x = float(data['origin_xy'][0])
        message.info.origin.position.y = float(data['origin_xy'][1])
        message.info.origin.orientation.w = 1.
        message.header.frame_id = str(data['frame_id'])
        message.header.stamp = rospy.Time.from_sec(float(data['stamp']))
        message.data = raw.flatten().tolist()
        render(message, prefix, args.topic, args.title, args.full_extent)
        return
    rospy.init_node('terrain_costmap_paper_capture', anonymous=True,
                    disable_signals=True)
    state = {'message': None, 'first_wall': None, 'published_wall': 0.}
    publisher = (rospy.Publisher('/terrain_graph/terrain_costmap_gradient',
                                PointCloud2, queue_size=1, latch=True)
                 if args.publish_colored_cloud else None)

    def callback(message):
        if not any(value >= 0 for value in message.data):
            return
        state['message'] = message
        if state['first_wall'] is None:
            state['first_wall'] = time.monotonic()
            print('收到真实地形地图，开始等待采集时刻', flush=True)
        if publisher is not None and time.monotonic() - state['published_wall'] >= .5:
            publisher.publish(colored_cloud(message))
            state['published_wall'] = time.monotonic()

    subscriber = rospy.Subscriber(args.topic, OccupancyGrid, callback, queue_size=1)
    deadline = time.monotonic() + args.timeout_wall
    while time.monotonic() < deadline:
        first = state['first_wall']
        if first is not None and time.monotonic() - first >= args.wait_after_first_map:
            break
        time.sleep(.1)
    subscriber.unregister()
    if state['message'] is None:
        raise SystemExit('超时：未收到非空地形地图')
    if args.pause_for_screenshot:
        rospy.wait_for_service('/gazebo/pause_physics', timeout=5.)
        rospy.ServiceProxy('/gazebo/pause_physics', Empty)()
        print('Gazebo 已暂停，保留当前截图画面', flush=True)
    if publisher is not None:
        publisher.publish(colored_cloud(state['message']))
        time.sleep(.5)
    render(state['message'], prefix, args.topic, args.title, args.full_extent)


if __name__ == '__main__':
    main()
