#!/usr/bin/env python3
"""Greedy-Terrain-v1 跨场景 benchmark 编排器。

按 Scene 1 -> 2 -> 3 -> 4 串行执行，每个场景 N 个独立 run。每个 run 之间
完全清理 ROS / Gazebo 残留，禁止并行占用仿真，保证资源争用不污染实验。

算法与参数完全由 greedy_terrain_v1_manifest.json 冻结；本脚本只负责编排、
环境清理、资源采样和失败保留，不修改任何算法内容。
"""

import argparse
import datetime as dt
import json
import os
import pathlib
import subprocess
import sys
import time

SCENE_ORDER = (1, 2, 3, 4)
# 清理残留时按依赖顺序逐个终止；Gazebo 最后清，避免节点写入半截文件。
CLEANUP_PATTERNS = (
    'greedy_execution_manager_node.py', 'greedy_selector_node.py',
    'informative_graph_node.py', 'terrain_graph_node.py',
    'localPlanner', 'pathFollower', 'slam_sim_output_node',
    'Traversibility_mapping', 'sample_benchmark_resources.py',
    'roslaunch', 'gzclient', 'gzserver', 'rosmaster', 'rosout',
)


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def log(message):
    print('[{}] {}'.format(utc_now(), message), flush=True)


def scrub_environment():
    """移除凭据类变量，避免 roslaunch DEBUG 日志序列化 key/token。"""
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if (upper.endswith('_KEY') or 'KEY' in upper or 'TOKEN' in upper or
                'SECRET' in upper or 'PASSWORD' in upper or
                'CREDENTIAL' in upper or 'PASSWD' in upper):
            environment.pop(key, None)
    return environment


def process_snapshot():
    """返回仍然存活的相关进程，用于确认清理是否彻底。"""
    alive = []
    try:
        import psutil
    except ImportError:
        return alive
    for process in psutil.process_iter(['pid', 'cmdline']):
        try:
            command = ' '.join(process.info['cmdline'] or [])
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
        if not command:
            continue
        for pattern in CLEANUP_PATTERNS:
            if pattern in command:
                alive.append({'pid': process.info['pid'],
                              'pattern': pattern, 'command': command[:240]})
                break
    return alive


def cleanup_environment(timeout=45.0):
    """强制清理所有 ROS/Gazebo 残留，返回清理证据。"""
    evidence = {'before': process_snapshot(), 'actions': []}
    for pattern in CLEANUP_PATTERNS:
        for signal_name in ('-TERM', '-KILL'):
            result = subprocess.run(['pkill', signal_name, '-f', pattern],
                                    capture_output=True, text=True)
            if result.returncode == 0:
                evidence['actions'].append(
                    {'pattern': pattern, 'signal': signal_name})
                time.sleep(1.5)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        remaining = process_snapshot()
        if not remaining:
            break
        time.sleep(2.0)
    evidence['after'] = process_snapshot()
    evidence['clean'] = not evidence['after']
    # 清掉 roscore 的 socket 残留，确保下一个 run 使用全新 master。
    subprocess.run(['rm', '-rf', os.path.expanduser('~/.ros/roscore-11311.pid')],
                   capture_output=True)
    return evidence


def run_single(package_root, scene, run_id, duration, output_root,
               startup_timeout, environment, resource_interval):
    """执行一个完整独立 run：清理 -> 启动 -> 采样 -> 停止 -> 清理。"""
    run_dir = output_root / 'scene{}'.format(scene) / run_id
    record = {'scene': scene, 'run_id': run_id, 'started_utc': utc_now(),
              'run_dir': str(run_dir)}

    log('Scene {} {}: 清理上一轮残留'.format(scene, run_id))
    record['cleanup_before'] = cleanup_environment()
    if not record['cleanup_before']['clean']:
        log('警告：清理后仍有残留进程 {}'.format(
            [item['pattern'] for item in record['cleanup_before']['after']]))

    # run_greedy_benchmark.py 会拒绝覆盖非空目录，以保护已有实验结果。因此
    # sidecar 先写到临时位置，run 结束后再移入 run 目录，不与该保护冲突。
    staging = output_root / '_staging'
    staging.mkdir(parents=True, exist_ok=True)
    resource_csv = staging / 'resources_scene{}_{}.csv'.format(scene, run_id)
    sampler_log_path = staging / 'sampler_scene{}_{}.log'.format(scene, run_id)

    # 资源采样 sidecar 与 run 同生命周期；它只读 /proc，不发布任何话题。
    sampler_stream = open(sampler_log_path, 'w')
    sampler = subprocess.Popen(
        [sys.executable, str(package_root / 'scripts' /
                             'sample_benchmark_resources.py'),
         '--output', str(resource_csv),
         '--interval', str(resource_interval)],
        stdout=sampler_stream, stderr=subprocess.STDOUT, env=environment,
        start_new_session=True, text=True)

    command = [
        sys.executable, str(package_root / 'scripts' / 'run_greedy_benchmark.py'),
        '--scene', str(scene), '--run-id', run_id,
        '--duration', str(duration), '--mode', 'full',
        '--output-root', str(output_root),
        '--startup-timeout-wall', str(startup_timeout),
    ]
    record['command'] = command
    log('Scene {} {}: 启动 {} s 正式 run'.format(scene, run_id, duration))
    started = time.monotonic()
    try:
        result = subprocess.run(command, env=environment, text=True,
                                timeout=max(1800.0, duration * 12))
        record['returncode'] = result.returncode
        record['timed_out'] = False
    except subprocess.TimeoutExpired:
        record['returncode'] = None
        record['timed_out'] = True
        log('Scene {} {}: 编排层墙钟超时，标记并继续'.format(scene, run_id))
    record['wall_duration_s'] = time.monotonic() - started

    for stop_signal in ('-TERM', '-KILL'):
        if sampler.poll() is not None:
            break
        subprocess.run(['kill', stop_signal, str(sampler.pid)],
                       capture_output=True)
        try:
            sampler.wait(timeout=10)
        except subprocess.TimeoutExpired:
            continue
    sampler_stream.close()
    record['resource_csv_rows'] = (
        sum(1 for _ in open(resource_csv)) - 1
        if resource_csv.exists() else 0)
    # 把采样结果移入 run 目录，再让 summarizer 读取它。
    run_dir.mkdir(parents=True, exist_ok=True)
    if resource_csv.exists():
        os.replace(str(resource_csv), str(run_dir / 'resources.csv'))
    logs_dir = run_dir / 'logs'
    logs_dir.mkdir(parents=True, exist_ok=True)
    if sampler_log_path.exists():
        os.replace(str(sampler_log_path),
                   str(logs_dir / 'resource_sampler.log'))
    # resources.csv 在 run 结束后才到位，需要重跑 summarizer 才能纳入统计。
    summarize = subprocess.run(
        [sys.executable,
         str(package_root / 'scripts' / 'summarize_greedy_benchmark.py'),
         '--run-dir', str(run_dir)],
        capture_output=True, text=True, env=environment)
    record['resummarize_returncode'] = summarize.returncode
    (logs_dir / 'summarizer_with_resources.log').write_text(
        summarize.stdout + summarize.stderr)

    log('Scene {} {}: 结束，退出码 {}，清理环境'.format(
        scene, run_id, record['returncode']))
    record['cleanup_after'] = cleanup_environment()
    record['finished_utc'] = utc_now()

    summary_path = run_dir / 'summary.json'
    if summary_path.exists():
        with open(summary_path) as stream:
            summary = json.load(stream)
        record['run_status'] = summary.get('run_status')
        record['termination_reason'] = summary.get('termination_reason')
        record['simulation_duration_s'] = summary.get('simulation_duration_s')
    else:
        record['run_status'] = 'INVALID'
        record['termination_reason'] = 'NO_SUMMARY'
    return record


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=300.0,
                        help='每个 run 就绪后的固定仿真时长，单位 s')
    parser.add_argument('--runs-per-scene', type=int, default=3)
    parser.add_argument('--scenes', default='1,2,3,4')
    parser.add_argument('--output-root', required=True)
    parser.add_argument('--startup-timeout-wall', type=float, default=300.0)
    parser.add_argument('--resource-interval', type=float, default=2.0)
    parser.add_argument('--settle-seconds', type=float, default=20.0,
                        help='run 之间的冷却时间，避免资源争用污染下一 run')
    parser.add_argument('--start-run-index', type=int, default=1)
    args = parser.parse_args()

    scenes = [int(item) for item in args.scenes.split(',') if item.strip()]
    for scene in scenes:
        if scene not in SCENE_ORDER:
            raise SystemExit('未知 scene: {}'.format(scene))
    scenes.sort()  # 协议要求严格 Scene 1 -> 4 串行。

    package_root = pathlib.Path(__file__).resolve().parents[1]
    output_root = pathlib.Path(args.output_root).resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    environment = scrub_environment()
    environment['MPLCONFIGDIR'] = os.environ.get(
        'MPLCONFIGDIR', '/tmp/lrae-matplotlib')

    protocol = {
        'baseline_name': 'Greedy-Terrain-v1',
        'fixed_duration_sim_s': args.duration,
        'runs_per_scene': args.runs_per_scene,
        'scene_order': scenes,
        'serial_execution_only': True,
        'parallel_scenes': False,
        'independent_restart_per_run': True,
        'timing_starts_after_ready': True,
        'ready_requires': [
            '/clock', '/laser_odom_init', '/plane_OccMap',
            'five Scout ros_control controllers running',
            'informative graph updates', 'greedy target updates',
            'local planner path updates',
        ],
        'coverage_percent_reported': False,
        'counterfactual_only_for_frontier_and_distance': True,
        'closed_loop_controllers_executed': ['Greedy-Terrain-v1'],
        'random_seed_supported': False,
        'startup_timeout_wall_s': args.startup_timeout_wall,
        'resource_sample_interval_s': args.resource_interval,
        'settle_seconds_between_runs': args.settle_seconds,
        'started_utc': utc_now(),
    }
    with open(output_root / 'benchmark_protocol.json', 'w') as stream:
        json.dump(protocol, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')

    records = []
    ledger = output_root / 'run_ledger.json'
    for scene in scenes:
        for index in range(args.start_run_index,
                           args.start_run_index + args.runs_per_scene):
            run_id = 'run{:02d}'.format(index)
            run_dir = output_root / 'scene{}'.format(scene) / run_id
            if (run_dir / 'summary.json').exists():
                log('Scene {} {} 已有 summary，跳过以保留原始结果'.format(
                    scene, run_id))
                with open(run_dir / 'summary.json') as stream:
                    summary = json.load(stream)
                records.append({
                    'scene': scene, 'run_id': run_id, 'skipped_existing': True,
                    'run_status': summary.get('run_status'),
                    'termination_reason': summary.get('termination_reason'),
                    'run_dir': str(run_dir)})
                continue
            record = run_single(
                package_root, scene, run_id, args.duration, output_root,
                args.startup_timeout_wall, environment, args.resource_interval)
            records.append(record)
            with open(ledger, 'w') as stream:
                json.dump(records, stream, indent=2, sort_keys=True,
                          ensure_ascii=False)
                stream.write('\n')
            log('Scene {} {}: status={} reason={}'.format(
                scene, run_id, record.get('run_status'),
                record.get('termination_reason')))
            if args.settle_seconds > 0:
                time.sleep(args.settle_seconds)

    protocol['finished_utc'] = utc_now()
    with open(output_root / 'benchmark_protocol.json', 'w') as stream:
        json.dump(protocol, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    with open(ledger, 'w') as stream:
        json.dump(records, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')

    valid = sum(record.get('run_status') == 'VALID' for record in records)
    log('跨场景 benchmark 结束：{} runs，{} valid'.format(len(records), valid))
    return 0


if __name__ == '__main__':
    sys.exit(main())
