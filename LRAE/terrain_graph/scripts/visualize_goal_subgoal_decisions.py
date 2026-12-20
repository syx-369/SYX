#!/usr/bin/env python3
"""只读导航观测，显示全局目标/动态子目标，并保存真实时刻的绘图证据。"""

import argparse
import csv
import json
import math
from pathlib import Path
import threading
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from terrain_graph.msg import TerrainGraph

from capture_terrain_costmap_figure import colored_cloud, map_colors


def marker(ident, kind, color):
    result = Marker()
    result.header.frame_id = 'map'
    result.header.stamp = rospy.Time.now()
    result.ns = 'goal_dynamic_subgoals'
    result.id, result.type, result.action = ident, kind, Marker.ADD
    result.pose.orientation.w = 1.
    result.color.r, result.color.g, result.color.b, result.color.a = color
    return result


def sphere(ident, xy, color, size=.65):
    result = marker(ident, Marker.SPHERE, color)
    result.pose.position.x, result.pose.position.y = xy
    result.pose.position.z = .5
    result.scale.x = result.scale.y = result.scale.z = size
    return result


def text_marker(ident, xy, label, color):
    result = marker(ident, Marker.TEXT_VIEW_FACING, color)
    result.pose.position.x, result.pose.position.y = xy
    result.pose.position.z = 1.7
    result.scale.z = .72
    result.text = label
    return result


def line(ident, points, color, width=.13, kind=Marker.LINE_STRIP):
    result = marker(ident, kind, color)
    result.scale.x = width
    result.points = [Point(float(x), float(y), .35) for x,y in points]
    return result


def decisions_from_run(run_dir):
    source = run_dir / 'goal_decisions.jsonl'
    if not source.exists():
        return []
    rows = []
    for raw in source.read_text().splitlines():
        try:
            rows.append(json.loads(raw))
        except ValueError:
            pass
    return rows


def monitor_trajectory(run_dir, calibration):
    """独立监视器的完整实际轨迹，仅用于显示，绝不送入策略。"""
    source = run_dir/'known_goal_trace.csv'
    if not source.exists():
        return []
    transform = calibration['map_to_world']
    rotation=np.asarray([[transform['r00'],transform['r01']],
                         [transform['r10'],transform['r11']]])
    shift=np.asarray([transform['tx'],transform['ty']])
    trace=[]
    with source.open() as stream:
        for row in csv.DictReader(stream):
            try:
                xy=np.linalg.solve(rotation,np.asarray([
                    float(row['world_x']),float(row['world_y'])])-shift)
                stamp=float(row['sim_time_s'])
            except (ValueError,TypeError):
                continue
            if not trace or np.linalg.norm(xy-np.asarray(trace[-1][:2]))>=.05:
                trace.append([float(xy[0]),float(xy[1]),stamp])
    return trace


def execution_path_display():
    """把执行器实际保存的路径 ID 转为显示线段，不触发任何规划。"""
    rospy.init_node('paper_execution_path_display')
    latest = {'graph': None, 'state': {}}
    publisher = rospy.Publisher('/terrain_graph/greedy_path', Marker,
                                queue_size=1, latch=True)

    def publish():
        graph = latest['graph']
        if graph is None:
            return
        nodes = {n.id: (n.position.x,n.position.y) for n in graph.nodes}
        ids = latest['state'].get('active_path_node_ids', [])
        if any(node_id not in nodes for node_id in ids):
            return
        publisher.publish(line(0,[nodes[node_id] for node_id in ids],
                               (.78,.5,0.,1.),.16))

    def graph_callback(message):
        latest['graph'] = message
        publish()

    def state_callback(message):
        latest['state'] = json.loads(message.data)
        publish()

    rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                     graph_callback, queue_size=1)
    rospy.Subscriber('/terrain_graph/execution_state', String,
                     state_callback, queue_size=1)
    rospy.spin()


def live(args):
    output = args.output_dir / 'snapshots'
    output.mkdir(parents=True, exist_ok=args.resume)
    rospy.init_node('paper_goal_subgoal_visualization', disable_signals=True)
    lock = threading.Lock()
    state = dict(grid=None, robot=None, graph=None, trace=[], first=None,
                 graph_path=[])

    def map_callback(message):
        with lock:
            state['grid'] = message

    def odom_callback(message):
        p = message.pose.pose.position
        stamp = message.header.stamp.to_sec()
        with lock:
            state['robot'] = [float(p.x),float(p.y)]
            if state['first'] is None:
                state['first'] = stamp
            trace = state['trace']
            if not trace or math.hypot(p.x-trace[-1][0], p.y-trace[-1][1]) >= .05:
                trace.append([float(p.x),float(p.y),stamp])

    def graph_callback(message):
        with lock:
            state['graph'] = message

    def path_callback(message):
        with lock:
            state['graph_path'] = [[p.x,p.y] for p in message.points]

    subscribers = [
        rospy.Subscriber('/terrain_graph/global_known_map', OccupancyGrid,
                         map_callback, queue_size=1),
        rospy.Subscriber('/laser_odom_init', Odometry, odom_callback, queue_size=20),
        rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                         graph_callback, queue_size=1),
        rospy.Subscriber('/terrain_graph/greedy_path', Marker, path_callback,
                         queue_size=1)]
    overlay_pub = rospy.Publisher('/paper/goal_subgoal_overlay', MarkerArray,
                                  queue_size=1, latch=True)
    cloud_pub = rospy.Publisher('/paper/observed_terrain_cost', PointCloud2,
                                queue_size=1, latch=True)
    last_saved, last_cloud, old_count = 0.,0.,0
    existing=sorted(output.glob('frame_*.json'))
    number=int(existing[-1].stem.split('_')[-1]) if existing else 0
    deadline = time.monotonic()+args.timeout_wall
    try:
        while time.monotonic() < deadline and not rospy.is_shutdown():
            decisions = decisions_from_run(args.run_dir)
            calibration_path = args.run_dir/'goal_frame_calibration.json'
            if not decisions or not calibration_path.exists():
                time.sleep(.25)
                continue
            calibration = json.loads(calibration_path.read_text())
            goal = calibration['goal_map_xy']
            with lock:
                grid,robot,graph = state['grid'],state['robot'],state['graph']
                trace,graph_path = list(state['trace']),list(state['graph_path'])
                first = state['first']
            if grid is None or robot is None or not trace:
                time.sleep(.25)
                continue
            if args.trajectory_source=='monitor':
                monitored=monitor_trajectory(args.run_dir,calibration)
                if monitored:
                    trace=monitored
                    first=trace[0][2]
            now = time.monotonic()
            markers = [sphere(0,goal,(.85,.05,.45,1),1.05),
                       text_marker(1,(goal[0]+1,goal[1]+1),'GLOBAL GOAL G',(.65,.02,.33,1)),
                       sphere(2,trace[0][:2],(.1,.3,.9,1),.8),
                       text_marker(3,(-2,-1.5),'START',(.1,.2,.65,1)),
                       line(4,[p[:2] for p in trace],(0.,.65,.8,1),.18),
                       sphere(5,robot,(0.,.35,.75,1),.85),
                       text_marker(6,(robot[0]-1.5,robot[1]+1.5),'ROBOT',(.02,.12,.35,1))]
            dashed=[]
            a,b=np.asarray(robot),np.asarray(goal)
            for t in np.arange(0.,1.,.06):
                dashed.extend([a+t*(b-a),a+min(t+.025,1.)*(b-a)])
            markers.append(line(7,dashed,(.85,.2,.55,.8),.09,Marker.LINE_LIST))
            for i,decision in enumerate(decisions):
                xy=decision['node_map_xy']
                active=i==len(decisions)-1
                color=(1.,.38,.02,1.) if active else (.75,.32,.02,.85)
                markers.extend([sphere(100+2*i,xy,color,.9 if active else .55),
                                text_marker(101+2*i,(xy[0]+.9,xy[1]-.8),
                                            'S{}{}'.format(i+1,' CURRENT' if active else ''),
                                            (.7,.19,0.,1))])
            overlay_pub.publish(MarkerArray(markers=markers))
            if now-last_cloud >= 1.:
                cloud_pub.publish(colored_cloud(grid))
                last_cloud=now
            changed=len(decisions)!=old_count
            finished=(args.run_dir/'episode_summary.json').exists()
            if changed or now-last_saved>=8. or finished:
                number+=1
                prefix=output/'frame_{:04d}'.format(number)
                info=grid.info
                raw=np.asarray(grid.data,dtype=np.int16).reshape(info.height,info.width)
                np.savez_compressed(str(prefix)+'.npz',raw=raw,
                                    resolution=info.resolution,
                                    origin_xy=[info.origin.position.x,info.origin.position.y])
                nodes=([[n.position.x,n.position.y,n.terrain_risk] for n in graph.nodes]
                       if graph is not None else [])
                payload=dict(robot_map_xy=robot,goal_map_xy=goal,
                             trace=trace,decisions=decisions,nodes=nodes,
                             graph_path=graph_path,grid_stamp=grid.header.stamp.to_sec(),
                             sim_time_s=rospy.Time.now().to_sec(),
                             elapsed_sim_s=rospy.Time.now().to_sec()-first,
                             map_source='/terrain_graph/global_known_map',
                             trajectory_source=args.trajectory_source,
                             truth_map_used=False,episode_finished=finished)
                Path(str(prefix)+'.json').write_text(json.dumps(payload,ensure_ascii=False),encoding='utf-8')
                progress=dict(latest_snapshot=str(prefix),decisions=len(decisions),
                              goal_distance_m=float(np.linalg.norm(a-b)),
                              elapsed_sim_s=payload['elapsed_sim_s'],finished=finished)
                temporary=args.output_dir/'visual_progress.json.tmp'
                temporary.write_text(json.dumps(progress,indent=2),encoding='utf-8')
                temporary.replace(args.output_dir/'visual_progress.json')
                print(json.dumps(progress),flush=True)
                last_saved=now
                old_count=len(decisions)
            if finished:
                break
            time.sleep(.5)
    finally:
        for subscriber in subscribers:
            subscriber.unregister()


def plot_frame(ax,prefix,title,limits,row_override=None):
    data=np.load(str(prefix)+'.npz',allow_pickle=False)
    row=(row_override if row_override is not None else
         json.loads(Path(str(prefix)+'.json').read_text()))
    raw=data['raw']
    _,rgba=map_colors(raw)
    rgba[raw>=0,:3]=.32*rgba[raw>=0,:3]+.68
    x,y=data['origin_xy']
    res=float(data['resolution'])
    ax.imshow(rgba,origin='lower',interpolation='nearest',
              extent=[x,x+raw.shape[1]*res,y,y+raw.shape[0]*res],zorder=0)
    nodes=np.asarray(row['nodes'])
    if len(nodes):
        ax.scatter(nodes[:,0],nodes[:,1],s=8,c='#697586',alpha=.45,zorder=2)
    trace=np.asarray(row['trace'])
    goal=np.asarray(row['goal_map_xy'])
    robot=np.asarray(row['robot_map_xy'])
    ax.plot(trace[:,0],trace[:,1],color='#008ca7',lw=2.4,zorder=5)
    ax.plot([robot[0],goal[0]],[robot[1],goal[1]],ls='--',color='#c63375',
            lw=1.35,alpha=.85,zorder=3)
    graph_path=np.asarray(row['graph_path'])
    if len(graph_path)>1:
        ax.plot(graph_path[:,0],graph_path[:,1],color='#b58300',lw=1.8,zorder=4)
    ax.scatter(*trace[0,:2],s=70,marker='s',color='#27539c',edgecolor='white',zorder=8)
    ax.annotate('起点',trace[0,:2],xytext=(-24,-18),textcoords='offset points',
                color='#163661',fontsize=10)
    for i,decision in enumerate(row['decisions']):
        xy=decision['node_map_xy']
        current=i==len(row['decisions'])-1
        ax.scatter(*xy,s=105 if current else 42,marker='o',
                   color='#ed6a16' if current else '#ad642e',
                   edgecolor='white',linewidth=1.,zorder=7)
        if len(row['decisions'])>10 and i not in (0,1,2) and i<len(row['decisions'])-3:
            continue
        label='S{}'.format(i+1)+(' 当前子目标' if current else '')
        offset=(10,-15) if current else (5,-12)
        ax.annotate(label,xy,xytext=offset,textcoords='offset points',
                    fontsize=10 if current else 8,color='#9c3d00',zorder=10,
                    bbox=dict(facecolor='white',edgecolor='none',alpha=.78,pad=1.2))
    ax.scatter(*robot,s=100,color='#0965ad',marker='^',edgecolor='white',zorder=9)
    ax.annotate('机器人',robot,xytext=(-48,12),textcoords='offset points',
                color='#104774',fontsize=10,zorder=10,
                bbox=dict(facecolor='white',edgecolor='none',alpha=.8,pad=1.2))
    ax.scatter(*goal,s=250,color='#c72573',marker='*',edgecolor='white',lw=.9,zorder=9)
    ax.add_patch(plt.Circle(goal,1.5,fill=False,color='#c72573',lw=1.1,zorder=7))
    ax.annotate('全局目标 G',goal,xytext=(7,11),textcoords='offset points',
                color='#a31d5e',fontsize=11,fontweight='bold')
    ax.set(xlim=limits[:2],ylim=limits[2:],aspect='equal',title=title,
           xlabel='地图坐标 x / m',ylabel='地图坐标 y / m')
    ax.set_facecolor('#d8dee5')
    ax.tick_params(labelsize=9)
    for spine in ax.spines.values():
        spine.set_color('#79808a')
    return row


def render_figures(args):
    frames=sorted((args.output_dir/'snapshots').glob('frame_*.json'))
    rows=[json.loads(p.read_text()) for p in frames]
    if not frames:
        raise ValueError('缺少本次真实导航快照')
    if args.trajectory_source=='monitor':
        calibration=json.loads((args.run_dir/'goal_frame_calibration.json').read_text())
        complete_trace=monitor_trajectory(args.run_dir,calibration)
        for row in rows:
            trace=[p for p in complete_trace if p[2]<=row['sim_time_s']]
            if trace:
                row['trace']=trace
                row['elapsed_sim_s']=row['sim_time_s']-complete_trace[0][2]
                row['trajectory_source']='independent_gazebo_monitor_visualization_only'
    plt.rcParams['font.sans-serif']=['WenQuanYi Micro Hei','DejaVu Sans']
    plt.rcParams['axes.unicode_minus']=False
    # 仅按预先定义的距离和决策数量选画面，不改变策略及轨迹。
    eligible=[i for i,row in enumerate(rows)
              if 3<=len(row['decisions'])<=8 and not row['episode_finished']
              and 6<=np.linalg.norm(np.asarray(row['goal_map_xy'])-row['robot_map_xy'])<=17]
    index=eligible[len(eligible)//2] if eligible else max(0,len(frames)//2)
    goal=rows[-1]['goal_map_xy']
    limits=(-5,max(34,goal[0]+6),-5,max(34,goal[1]+6))
    legend=[Line2D([0],[0],marker='*',color='none',markerfacecolor='#c72573',markersize=12,label='固定全局目标'),
            Line2D([0],[0],marker='o',color='none',markerfacecolor='#ed6a16',markersize=8,label='动态选择的子目标'),
            Line2D([0],[0],color='#008ca7',lw=2,label='已执行轨迹'),
            Line2D([0],[0],color='#b58300',lw=2,label='当前图规划路径'),
            Line2D([0],[0],color='#c63375',ls='--',label='目标方向（示意，非规划路径）')]
    fig,ax=plt.subplots(figsize=(10,9),constrained_layout=True)
    selected=plot_frame(ax,frames[index].with_suffix(''),
                        '全局目标引导下的动态子目标决策',limits,rows[index])
    ax.legend(handles=legend,loc='upper left',fontsize=9,framealpha=.95)
    fig.savefig(args.output_dir/'global_goal_dynamic_subgoals.png',dpi=300)
    fig.savefig(args.output_dir/'global_goal_dynamic_subgoals.svg')
    plt.close(fig)
    selected_indices=[0,index,len(frames)-1]
    fig,axes=plt.subplots(1,3,figsize=(17,6),constrained_layout=True)
    last_title='(c) 回合结束' if rows[-1]['episode_finished'] else '(c) 最新时刻'
    for ax,i,label in zip(axes,selected_indices,['(a) 起步决策','(b) 途中更新',last_title]):
        row=rows[i]
        plot_frame(ax,frames[i].with_suffix(''),
                   '{} · t={:.0f} s'.format(label,row['elapsed_sim_s']),limits,row)
    fig.legend(handles=legend,loc='lower center',ncol=5,bbox_to_anchor=(.5,-.045),fontsize=9)
    fig.savefig(args.output_dir/'dynamic_subgoals_three_stages.png',dpi=300,bbox_inches='tight')
    fig.savefig(args.output_dir/'dynamic_subgoals_three_stages.svg',bbox_inches='tight')
    plt.close(fig)
    evidence=dict(run_dir=str(args.run_dir.resolve()),
                  chosen_snapshot=str(frames[index]),
                  chosen_elapsed_sim_s=selected['elapsed_sim_s'],
                  chosen_decisions=len(selected['decisions']),
                  rendered_from='本次真实在线观测与决策日志；未使用全场真值地图',
                  trajectory_source=selected.get('trajectory_source','slam'),
                  dashed_line='机器人到全局目标的几何方向，仅用于示意',
                  subgoal_markers='实际选中节点，未宣称每个节点均已到达')
    (args.output_dir/'figure_evidence.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(evidence,ensure_ascii=False),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--timeout-wall',type=float,default=1500.)
    parser.add_argument('--render',action='store_true')
    parser.add_argument('--execution-path-only',action='store_true')
    parser.add_argument('--resume',action='store_true')
    parser.add_argument('--trajectory-source',choices=('slam','monitor'),default='slam')
    args=parser.parse_args()
    if args.execution_path_only:
        execution_path_display()
    elif args.render:
        render_figures(args)
    else:
        live(args)
