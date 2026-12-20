#!/usr/bin/env python3
"""已知终点、未知地图导航的一次独立 Gazebo 回合。"""

import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import yaml

from run_drl_episode import atomic_json, scrub_environment
from run_greedy_benchmark import (
    snapshot_parameters, start_process, stop_process,
    wait_for_controllers, wait_for_master, wait_for_sim_topics,
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--task-config', default=str(
        Path(__file__).resolve().parents[1] /
        'config/known_goal_scene1_v0.yaml'))
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--policy', choices=(
        'baseline', 'goal_ppo', 'goal_ppo_v3', 'goal_ppo_v3_guard',
        'goal_ppo_v3_terminal_guard'),
                        default='baseline')
    parser.add_argument('--checkpoint', default='')
    parser.add_argument('--training', action='store_true')
    parser.add_argument('--map-fusion', choices=('cross', 'mean', 'none'),
                        default='cross')
    parser.add_argument('--reward-travel-per-m', type=float, default=0.05,
                        help='PPO 奖励中每米实际行走惩罚；默认保持 v3 旧值')
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--gazebo-seed', type=int, default=None,
                        help='显式固定 Gazebo 物理随机种子；正式配对评估必填')
    parser.add_argument('--max-wall-time', type=float, default=1500.)
    parser.add_argument('--startup-timeout-wall', type=float, default=240.)
    parser.add_argument('--initial-settle-sim-s', type=float, default=None,
                        help='可选启动稳定期；不指定则沿用 launch 默认 2 秒')
    parser.add_argument('--goal-dwell-hold-sim-s', type=float, default=0.0,
                        help='可选近终点暂缓选点；默认 0 保持旧行为')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--train-max-decisions', type=int, default=None,
                        help='仅训练回合的子目标上限')
    parser.add_argument('--smoke-max-decisions', type=int, default=None,
                        help='工程短测用，不计入正式比较')
    args = parser.parse_args()
    if args.gazebo_seed is not None and args.gazebo_seed < 0:
        raise SystemExit('gazebo-seed must be nonnegative')
    if (args.initial_settle_sim_s is not None and
            args.initial_settle_sim_s < 0):
        raise SystemExit('initial-settle-sim-s must be nonnegative')
    if args.goal_dwell_hold_sim_s < 0:
        raise SystemExit('goal-dwell-hold-sim-s must be nonnegative')
    config_path = Path(args.task_config).resolve()
    task = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    if args.policy in ('goal_ppo', 'goal_ppo_v3',
                       'goal_ppo_v3_guard',
                       'goal_ppo_v3_terminal_guard') and not args.checkpoint:
        raise SystemExit('PPO requires its independent checkpoint')
    if args.training and args.policy not in ('goal_ppo', 'goal_ppo_v3'):
        raise SystemExit('training is only supported for PPO')
    scene_id = int(task['scene_id'])
    if scene_id not in (1, 2, 4) or task['map_prior'] != 'none':
        raise SystemExit('当前入口只支持 Scene 1/2/4、未知地图任务')
    closed_loop_launch = ('known_goal_closed_loop_scene2_1p5.launch'
                          if scene_id == 2 else 'known_goal_closed_loop.launch')
    if args.train_max_decisions is not None and (
            not args.training or args.train_max_decisions < 1):
        raise SystemExit('train-max-decisions requires positive training run')
    if args.smoke_max_decisions is not None and args.smoke_max_decisions < 1:
        raise SystemExit('smoke-max-decisions must be positive')
    run_dir = Path(args.run_dir).resolve()
    if run_dir.exists() and any(run_dir.iterdir()):
        raise SystemExit('拒绝覆盖已有回合目录: {}'.format(run_dir))
    run_dir.mkdir(parents=True, exist_ok=True)
    logs = run_dir / 'logs'
    logs.mkdir()
    environment = scrub_environment(logs)
    task_hash = hashlib.sha256(config_path.read_bytes()).hexdigest()
    policy_versions = {
        'baseline': 'Known-Goal-Frontier-v0',
        'goal_ppo': 'Terrain-Graph-Goal-PPO-v1',
        'goal_ppo_v3': 'Terrain-Graph-Goal-PPO-v3',
        'goal_ppo_v3_guard': 'Terrain-Graph-Goal-PPO-v3-PathGuard-v2',
        'goal_ppo_v3_terminal_guard':
            'Terrain-Graph-Goal-PPO-v3-TerminalGuard-v1'}
    metadata = {
        'version': policy_versions[args.policy],
        'policy': args.policy,
        'training': args.training,
        'seed': args.seed if args.policy != 'baseline' else None,
        'map_fusion': args.map_fusion if args.policy in (
            'goal_ppo_v3', 'goal_ppo_v3_guard',
            'goal_ppo_v3_terminal_guard') else None,
        'reward_travel_per_m': args.reward_travel_per_m,
        'gazebo_seed': args.gazebo_seed,
        'initial_settle_sim_s': args.initial_settle_sim_s,
        'goal_dwell_hold_sim_s': args.goal_dwell_hold_sim_s,
        'checkpoint': str(Path(args.checkpoint).resolve()) if args.checkpoint else None,
        'task_config': str(config_path),
        'task_sha256': task_hash,
        'scene_id': scene_id,
        'closed_loop_launch': closed_loop_launch,
        'goal_validation_status': task['status'],
        'goal_world_xy': task['goal_world_xy'],
        'spawn_world_xyz': task['spawn_world_xyz'],
        'map_prior': task['map_prior'],
        'formal_eligible': task['status'] == 'VALIDATED' and
                           args.gazebo_seed is not None and
                           args.smoke_max_decisions is None and
                           not args.gui and
                           not args.rviz and
                           not args.training,
        'smoke_max_decisions': args.smoke_max_decisions,
        'train_max_decisions': args.train_max_decisions,
        'started_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        'status': 'STARTING',
        'process_shutdown': [],
    }
    atomic_json(run_dir / 'run_metadata.json', metadata)
    spawn = task['spawn_world_xyz']
    goal = task['goal_world_xy']
    sim_command = [
        'roslaunch', 'terrain_graph', 'benchmark_scene.launch',
        'scene_id:={}'.format(scene_id),
        'spawn_x:={}'.format(spawn[0]),
        'spawn_y:={}'.format(spawn[1]),
        'spawn_z:={}'.format(spawn[2]),
        'gui:={}'.format(str(args.gui).lower()),
        'headless:={}'.format(str(not args.gui).lower()),
    ]
    if args.gazebo_seed is not None:
        sim_command.append('extra_gazebo_args:=--seed {}'.format(args.gazebo_seed))
    max_decisions = (args.train_max_decisions or args.smoke_max_decisions
                     or task['max_subgoal_decisions'])
    closed_command = [
        'roslaunch', 'terrain_graph', closed_loop_launch,
        'output_dir:={}'.format(run_dir),
        'policy_script:={}'.format(
            'known_goal_ppo_v3_terminal_guard_node.py' if
            args.policy == 'goal_ppo_v3_terminal_guard'
            else 'known_goal_ppo_v3_path_guard_node.py' if args.policy == 'goal_ppo_v3_guard'
            else 'known_goal_ppo_v3_policy_node.py' if args.policy == 'goal_ppo_v3'
            else 'known_goal_ppo_policy_node.py' if args.policy == 'goal_ppo'
            else 'known_goal_policy_node.py'),
        'checkpoint_path:={}'.format(
            Path(args.checkpoint).resolve() if args.checkpoint else ''),
        'training:={}'.format(str(args.training).lower()),
        'seed:={}'.format(args.seed),
        'map_fusion:={}'.format(args.map_fusion),
        'reward_travel_per_m:={}'.format(args.reward_travel_per_m),
        'goal_world_x:={}'.format(goal[0]),
        'goal_world_y:={}'.format(goal[1]),
        'spawn_world_x:={}'.format(spawn[0]),
        'spawn_world_y:={}'.format(spawn[1]),
        'goal_radius_m:={}'.format(task['goal_radius_m']),
        'goal_dwell_sim_s:={}'.format(task['goal_dwell_sim_s']),
        'goal_dwell_hold_sim_s:={}'.format(args.goal_dwell_hold_sim_s),
        'max_subgoal_decisions:={}'.format(max_decisions),
        'max_sim_time_s:={}'.format(task['max_sim_time_s']),
        'rviz:={}'.format(str(args.rviz).lower()),
    ]
    if args.initial_settle_sim_s is not None:
        closed_command.append('initial_settle_sim_s:={}'.format(
            args.initial_settle_sim_s))
    metadata['launch_commands'] = {
        'simulation': sim_command, 'closed_loop': closed_command}
    atomic_json(run_dir / 'run_metadata.json', metadata)
    processes, streams = [], []
    try:
        sim, stream = start_process(
            sim_command, logs / 'simulation_console.log', environment)
        processes.append(('simulation', sim))
        streams.append(stream)
        print('等待 Scene {} Gazebo 仿真启动'.format(scene_id), flush=True)
        wait_for_master(sim, args.startup_timeout_wall)
        wait_for_sim_topics(sim, args.startup_timeout_wall)
        controller_text, states = wait_for_controllers(
            sim, args.startup_timeout_wall)
        (run_dir / 'controller_status_ready.txt').write_text(controller_text)
        metadata['controller_states_at_ready'] = states
        closed, stream = start_process(
            closed_command, logs / 'closed_loop_console.log', environment)
        processes.append(('closed_loop', closed))
        streams.append(stream)
        ready = run_dir / 'policy_start.json'
        deadline = time.monotonic() + args.startup_timeout_wall
        while not ready.exists() and time.monotonic() < deadline:
            if closed.poll() is not None:
                raise RuntimeError('目标导航闭环在启动前退出')
            time.sleep(0.5)
        if not ready.exists():
            raise RuntimeError('目标导航策略启动超时')
        snapshot_parameters(run_dir / 'rosparams.yaml')
        metadata['status'] = 'RUNNING'
        atomic_json(run_dir / 'run_metadata.json', metadata)
        summary_path = run_dir / 'episode_summary.json'
        deadline = time.monotonic() + args.max_wall_time
        while not summary_path.exists() and time.monotonic() < deadline:
            if sim.poll() is not None:
                raise RuntimeError('仿真在导航回合结束前退出')
            if closed.poll() is not None:
                time.sleep(1.)
                if not summary_path.exists():
                    raise RuntimeError('导航闭环退出但未保存回合摘要')
                break
            time.sleep(2.)
        if not summary_path.exists():
            raise RuntimeError('目标导航回合超过墙钟上限')
        summary = json.loads(summary_path.read_text())
        result_path = run_dir / 'known_goal_result.json'
        if not result_path.exists():
            raise RuntimeError('缺少独立目标到达监视器结果')
        monitor = json.loads(result_path.read_text())
        metadata['episode_summary'] = summary
        metadata['goal_monitor'] = monitor
        if (summary.get('error') or monitor.get('error') or
                (bool(summary.get('success')) !=
                 (monitor.get('status') == 'REACHED'))):
            raise RuntimeError('策略摘要与独立目标监视器不一致')
        metadata['status'] = 'VALID'
        print('导航回合结束：reason={} success={} decisions={} '
              'final_goal_error_m={}'.format(
                  summary['finish_reason'], summary['success'],
                  summary['episode_steps'], monitor['last_goal_error_m']),
              flush=True)
    except Exception as error:
        metadata['status'] = 'INVALID'
        metadata['error'] = repr(error)
        print('目标导航回合无效：{}'.format(error), file=sys.stderr,
              flush=True)
    finally:
        for name, process in reversed(processes):
            metadata['process_shutdown'].append(stop_process(process, name))
        for stream in streams:
            stream.close()
        metadata['finished_utc'] = dt.datetime.now(
            dt.timezone.utc).isoformat()
        atomic_json(run_dir / 'run_metadata.json', metadata)
    return 0 if metadata['status'] == 'VALID' else 2


if __name__ == '__main__':
    sys.exit(main())
