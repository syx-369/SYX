#!/usr/bin/env python3
"""独立启动一次 Terrain-Graph-DRL-v0 Gazebo episode 并保留证据。"""

import argparse
import datetime as dt
import hashlib
import json
import os
import pathlib
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from run_greedy_benchmark import (
    SCENES, snapshot_parameters, start_process, stop_process,
    wait_for_controllers, wait_for_master, wait_for_sim_topics,
)


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    with open(temporary, 'w') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    os.replace(temporary, path)


def collision_mesh_hashes(world_path):
    roots = [pathlib.Path(value) for value in
             os.environ.get('GAZEBO_MODEL_PATH', '').split(':') if value]
    uris = {node.text.strip() for node in
            ET.parse(world_path).getroot().findall('.//collision/geometry/mesh/uri')
            if node.text}
    result = {}
    for uri in sorted(uris):
        if not uri.startswith('model://'):
            raise ValueError('不支持的碰撞网格 URI: ' + uri)
        relative = uri[len('model://'):]
        found = next((root / relative for root in roots
                      if (root / relative).is_file()), None)
        if found is None:
            raise ValueError('缺少碰撞网格: ' + uri)
        result[uri] = hashlib.sha256(found.read_bytes()).hexdigest()
    return result


def scrub_environment(log_dir):
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if any(word in upper for word in
               ('TOKEN', 'SECRET', 'PASSWORD', 'KEY', 'CREDENTIAL', 'PASSWD')):
            environment.pop(key, None)
    environment['ROS_LOG_DIR'] = str(log_dir / 'ros')
    environment['MPLCONFIGDIR'] = '/tmp/lrae-matplotlib'
    environment['PYTHONNOUSERSITE'] = '1'
    os.makedirs(environment['ROS_LOG_DIR'], exist_ok=True)
    return environment


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, choices=sorted(SCENES), default=1)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--policy-mode',
                        choices=('random', 'graph_drl', 'terrain_graph_drl'),
                        default='terrain_graph_drl')
    parser.add_argument('--training', action='store_true')
    parser.add_argument('--deterministic', action='store_true')
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--episode-index', type=int, default=0)
    parser.add_argument('--checkpoint', default='')
    parser.add_argument('--max-steps', type=int, default=8)
    parser.add_argument('--max-sim-time', type=float, default=180.0)
    parser.add_argument('--success-known-area-gain', type=float, default=150.0)
    parser.add_argument('--startup-timeout-wall', type=float, default=240.0)
    parser.add_argument('--max-wall-time', type=float, default=900.0)
    parser.add_argument('--candidate-wait-timeout-sim', type=float, default=5.0,
                        help='无候选等待仿真时长；正式默认5秒，演示可延长')
    parser.add_argument('--initial-observation-settle-sim', type=float,
                        default=0.0,
                        help='首次决策前等待前端图稳定的仿真时长')
    parser.add_argument('--closed-launch', default='drl_closed_loop.launch')
    parser.add_argument('--gui', action='store_true',
                        help='启动 Gazebo gzclient；默认仍为无界面 benchmark')
    parser.add_argument('--mask-stalled-entry-edges', action='store_true',
                        help='显式启用 no-progress 失败首跳屏蔽；默认关闭以保持旧协议')
    parser.add_argument('--record-trajectory-risk', action='store_true',
                        help='记录里程计轨迹上的地形图风险；不改变奖励')
    parser.add_argument('--reference-mask', default='',
                        help='冻结参考掩码 JSON；为空时保持原实验行为')
    parser.add_argument('--coverage-threshold', type=float, default=0.95,
                        help='完整探索的参考格覆盖率门槛')
    parser.add_argument('--allow-provisional-reference', action='store_true',
                        help='仅工程冒烟允许未核验参考掩码；禁止用于正式指标')
    parser.add_argument('--rviz', action='store_true',
                        help='启动闭环 RViz；默认仍关闭')
    parser.add_argument('--rviz-config', default='',
                        help='RViz配置绝对或相对路径；仅在--rviz时使用')
    args = parser.parse_args(argv)

    reference_mask = None
    reference_sha256 = None
    reference_status = None
    if args.reference_mask:
        if args.training:
            raise SystemExit('完整探索参考掩码只用于冻结评估，不用于训练')
        from terrain_graph.full_exploration import FullExplorationCoverage, ReferenceMask
        reference_mask = pathlib.Path(args.reference_mask).resolve()
        mask = ReferenceMask.from_json(reference_mask)
        mask_payload = json.loads(reference_mask.read_text(encoding='utf-8'))
        reference_status = mask_payload.get('validation_status', 'UNVALIDATED')
        if reference_status != 'VALIDATED' and not args.allow_provisional_reference:
            raise SystemExit('参考掩码未经核验；仅工程冒烟可显式添加 --allow-provisional-reference')
        if reference_status == 'VALIDATED':
            if mask_payload.get('frame_id') != 'world':
                raise SystemExit('正式参考掩码必须使用 Gazebo world 坐标系')
            world_path = (pathlib.Path(__file__).resolve().parents[2] /
                          'simworld' / 'worlds' /
                          'map_scene_{}.world'.format(args.scene))
            world_hash = hashlib.sha256(world_path.read_bytes()).hexdigest()
            if mask_payload.get('world_sha256') != world_hash:
                raise SystemExit('参考掩码 world_sha256 与当前场景不符')
            if mask_payload.get('collision_mesh_sha256') != collision_mesh_hashes(world_path):
                raise SystemExit('参考掩码 collision_mesh_sha256 与当前碰撞资产不符')
        if mask.scene_id != str(args.scene):
            raise SystemExit('参考掩码 scene_id 与 --scene 不一致')
        FullExplorationCoverage(mask, args.coverage_threshold)
        spawn_x, spawn_y, _ = SCENES[args.scene]
        mask_x = mask.origin_x + (mask.spawn_cell[0] + 0.5) * mask.resolution
        mask_y = mask.origin_y + (mask.spawn_cell[1] + 0.5) * mask.resolution
        if (abs(spawn_x - mask_x) > mask.resolution / 2 or
                abs(spawn_y - mask_y) > mask.resolution / 2):
            raise SystemExit('参考掩码 spawn_cell 与固定出生点不符')
        reference_sha256 = hashlib.sha256(reference_mask.read_bytes()).hexdigest()

    run_dir = pathlib.Path(args.run_dir).resolve()
    if run_dir.exists() and any(run_dir.iterdir()):
        raise SystemExit('拒绝覆盖已有 episode 目录: {}'.format(run_dir))
    run_dir.mkdir(parents=True, exist_ok=True)
    logs_dir = run_dir / 'logs'
    logs_dir.mkdir()
    environment = scrub_environment(logs_dir)
    spawn = SCENES[args.scene]
    package_root = pathlib.Path(__file__).resolve().parents[1]
    repo_root = package_root.parent
    checkpoint = str(pathlib.Path(args.checkpoint).resolve()) if args.checkpoint else ''
    commit = subprocess.check_output(
        ['git', '-C', str(repo_root), 'rev-parse', 'HEAD'], text=True).strip()
    status = subprocess.check_output(
        ['git', '-C', str(repo_root), 'status', '--short'], text=True).splitlines()
    metadata = {
        'version': 'Terrain-Graph-DRL-v0', 'scene_id': args.scene,
        'spawn_xyz': list(spawn), 'policy_mode': args.policy_mode,
        'training': args.training, 'deterministic': args.deterministic,
        'seed': args.seed, 'episode_index': args.episode_index,
        'checkpoint': checkpoint, 'max_steps': args.max_steps,
        'max_sim_time_s': args.max_sim_time,
        'success_known_area_gain_m2': args.success_known_area_gain,
        'initial_observation_settle_sim_s':
            args.initial_observation_settle_sim,
        'mask_stalled_entry_edges': args.mask_stalled_entry_edges,
        'record_trajectory_risk': args.record_trajectory_risk,
        'reference_mask': str(reference_mask) if reference_mask else None,
        'reference_sha256': reference_sha256,
        'reference_validation_status': reference_status,
        'formal_coverage_eligible': reference_status == 'VALIDATED',
        'coverage_threshold': args.coverage_threshold if reference_mask else None,
        'candidate_wait_timeout_sim_s': args.candidate_wait_timeout_sim,
        'gui': args.gui, 'rviz': args.rviz,
        'rviz_config': (str(pathlib.Path(args.rviz_config).resolve())
                        if args.rviz_config else ''),
        'git_commit': commit, 'git_worktree_status_at_start': status,
        'started_utc': utc_now(), 'status': 'STARTING',
        'process_shutdown': [],
    }
    atomic_json(run_dir / 'run_metadata.json', metadata)

    sim_command = [
        'roslaunch', 'terrain_graph', 'benchmark_scene.launch',
        'scene_id:={}'.format(args.scene),
        'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
        'spawn_z:={}'.format(spawn[2]),
        'gui:={}'.format(str(args.gui).lower()),
        'headless:={}'.format(str(not args.gui).lower()),
    ]
    closed_command = [
        'roslaunch', 'terrain_graph', args.closed_launch,
        'policy_mode:={}'.format(args.policy_mode),
        'training:={}'.format(str(args.training).lower()),
        'deterministic:={}'.format(str(args.deterministic).lower()),
        'seed:={}'.format(args.seed),
        'episode_index:={}'.format(args.episode_index),
        'checkpoint_path:={}'.format(checkpoint),
        'output_dir:={}'.format(run_dir),
        'max_episode_steps:={}'.format(args.max_steps),
        'max_episode_sim_time:={}'.format(args.max_sim_time),
        'success_known_area_gain:={}'.format(args.success_known_area_gain),
        'initial_observation_settle_sim_s:={}'.format(
            args.initial_observation_settle_sim),
        'candidate_wait_timeout_sim_s:={}'.format(
            args.candidate_wait_timeout_sim),
        'enable_execution:=true',
        'rviz:={}'.format(str(args.rviz).lower()),
    ]
    if args.mask_stalled_entry_edges:
        closed_command.append('mask_stalled_entry_edges:=true')
    if args.record_trajectory_risk:
        closed_command.append('record_trajectory_risk:=true')
    if args.rviz_config:
        closed_command.append('rviz_config:={}'.format(
            pathlib.Path(args.rviz_config).resolve()))
    metadata['launch_commands'] = {
        'simulation': sim_command, 'closed_loop': closed_command}
    atomic_json(run_dir / 'run_metadata.json', metadata)

    processes = []
    streams = []
    try:
        sim, sim_stream = start_process(
            sim_command, logs_dir / 'simulation_console.log', environment)
        processes.append(('simulation', sim))
        streams.append(sim_stream)
        print('[{}] DRL episode {}：等待 Scene {} 仿真'.format(
            utc_now(), args.episode_index, args.scene), flush=True)
        wait_for_master(sim, args.startup_timeout_wall)
        wait_for_sim_topics(sim, args.startup_timeout_wall)
        controller_text, controller_states = wait_for_controllers(
            sim, args.startup_timeout_wall)
        (run_dir / 'controller_status_ready.txt').write_text(controller_text)
        metadata['controller_states_at_ready'] = controller_states
        metadata['status'] = 'SIM_READY'
        atomic_json(run_dir / 'run_metadata.json', metadata)

        if reference_mask:
            monitor_command = [
                '/usr/bin/python3',
                str(package_root / 'scripts' / 'full_exploration_monitor_node.py'),
                '--mask', str(reference_mask), '--output-dir', str(run_dir),
                '--threshold', str(args.coverage_threshold),
                '--scene-id', str(args.scene),
                '--spawn-x', str(spawn[0]), '--spawn-y', str(spawn[1]),
            ]
            monitor, monitor_stream = start_process(
                monitor_command, logs_dir / 'full_coverage_console.log',
                environment)
            processes.append(('full_coverage_monitor', monitor))
            streams.append(monitor_stream)
            monitor_ready = run_dir / 'full_coverage.json'
            ready_deadline = time.monotonic() + 20.0
            while not monitor_ready.exists() and time.monotonic() < ready_deadline:
                if monitor.poll() is not None:
                    raise RuntimeError('完整探索覆盖监视器启动失败')
                time.sleep(0.2)
            if not monitor_ready.exists():
                raise RuntimeError('完整探索覆盖监视器启动超时')

        closed, closed_stream = start_process(
            closed_command, logs_dir / 'closed_loop_console.log', environment)
        processes.append(('closed_loop', closed))
        streams.append(closed_stream)
        metadata['status'] = 'WAITING_FOR_POLICY_READY'
        atomic_json(run_dir / 'run_metadata.json', metadata)
        policy_start_path = run_dir / 'policy_start.json'
        policy_ready_deadline = time.monotonic() + args.startup_timeout_wall
        while time.monotonic() < policy_ready_deadline:
            if policy_start_path.exists() and policy_start_path.stat().st_size > 0:
                break
            if closed.poll() is not None:
                raise RuntimeError('DRL闭环在策略参数就绪前退出')
            time.sleep(0.5)
        else:
            raise RuntimeError('等待DRL策略参数就绪超时')
        metadata['status'] = 'RUNNING'
        snapshot_parameters(run_dir / 'rosparams.yaml')
        atomic_json(run_dir / 'run_metadata.json', metadata)
        summary_path = run_dir / 'episode_summary.json'
        deadline = time.monotonic() + args.max_wall_time
        while time.monotonic() < deadline:
            if summary_path.exists() and summary_path.stat().st_size > 0:
                break
            if sim.poll() is not None:
                raise RuntimeError('仿真在 episode 完成前退出')
            if closed.poll() is not None:
                time.sleep(1.0)
                if not summary_path.exists():
                    raise RuntimeError('DRL 闭环退出但没有 episode summary')
                break
            time.sleep(2.0)
        else:
            raise RuntimeError('DRL episode 超过墙钟上限')
        with open(summary_path) as stream:
            summary = json.load(stream)
        metadata['episode_summary'] = summary
        metadata['status'] = 'VALID' if not summary.get('error') else 'INVALID'
        if reference_mask:
            time.sleep(1.0)
            with open(run_dir / 'full_coverage.json') as stream:
                coverage = json.load(stream)
            metadata['full_coverage'] = coverage
            if (monitor.poll() is not None or
                    coverage['status'] != 'OBSERVED' or
                    coverage.get('error') or
                    coverage['reference_sha256'] != reference_sha256):
                metadata['status'] = 'INVALID'
                metadata['error'] = '完整探索覆盖记录无有效地图或掩码不符'
        metadata['termination_reason'] = summary.get('finish_reason')
        print('[{}] episode 完成：reward={:.3f} gain={:.2f} steps={} area_proxy_success={} full_coverage={}'.format(
            utc_now(), summary.get('episode_reward', 0.0),
            summary.get('known_area_gain_m2', 0.0),
            summary.get('episode_steps', 0), summary.get('success', False),
            metadata.get('full_coverage', {}).get('complete')),
            flush=True)
    except Exception as error:
        metadata['status'] = 'INVALID'
        metadata['termination_reason'] = 'INFRASTRUCTURE_ERROR'
        metadata['error'] = repr(error)
        print('[{}] DRL episode 无效：{}'.format(utc_now(), error),
              file=sys.stderr, flush=True)
    finally:
        for name, process in reversed(processes):
            metadata['process_shutdown'].append(stop_process(process, name))
        for stream in streams:
            stream.close()
        metadata['finished_utc'] = utc_now()
        atomic_json(run_dir / 'run_metadata.json', metadata)
    return 0 if metadata['status'] == 'VALID' else 2


if __name__ == '__main__':
    sys.exit(main())
