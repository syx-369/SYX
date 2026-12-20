#!/usr/bin/env python3
"""独立启动一次 Terrain-Graph-DRL-v0 Gazebo episode 并保留证据。"""

import argparse
import datetime as dt
import json
import os
import pathlib
import subprocess
import sys
import time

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


def scrub_environment(log_dir):
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if any(word in upper for word in
               ('TOKEN', 'SECRET', 'PASSWORD', 'KEY', 'CREDENTIAL', 'PASSWD')):
            environment.pop(key, None)
    environment['ROS_LOG_DIR'] = str(log_dir / 'ros')
    environment['MPLCONFIGDIR'] = '/tmp/lrae-matplotlib'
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
    parser.add_argument('--closed-launch', default='drl_closed_loop.launch')
    args = parser.parse_args(argv)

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
        'enable_execution:=true', 'rviz:=false',
    ]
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

        closed, closed_stream = start_process(
            closed_command, logs_dir / 'closed_loop_console.log', environment)
        processes.append(('closed_loop', closed))
        streams.append(closed_stream)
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
        metadata['termination_reason'] = summary.get('finish_reason')
        print('[{}] episode 完成：reward={:.3f} gain={:.2f} steps={} success={}'.format(
            utc_now(), summary.get('episode_reward', 0.0),
            summary.get('known_area_gain_m2', 0.0),
            summary.get('episode_steps', 0), summary.get('success', False)),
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
