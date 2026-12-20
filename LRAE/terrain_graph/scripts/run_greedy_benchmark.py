#!/usr/bin/env python3
"""顺序运行一个 Greedy-Terrain-v1 场景，并保留完整可审计证据。"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

import yaml


# 这台实验机的 ~/.local/lib/python3.8 中存在与系统 ROS 不兼容的 cffi。
# 所有由本启动器派生的 ROS CLI 都应只使用显式 overlay 与系统包。
os.environ['PYTHONNOUSERSITE'] = '1'


SCENES = {
    1: (-14.0, -14.0, 0.3),
    2: (-27.0, -27.0, 0.3),
    3: (-18.0, -20.0, 0.5),
    4: (0.0, 0.0, 0.5),
}
REQUIRED_TOPICS = (
    '/clock', '/velodyne_points', '/laser_odom_init', '/plane_OccMap',
)
REQUIRED_CONTROLLERS = (
    'scout_state_controller',
    'scout_motor_fr_controller',
    'scout_motor_fl_controller',
    'scout_motor_rl_controller',
    'scout_motor_rr_controller',
)
PARAM_NAMESPACES = (
    '/terrain_graph', '/informative_graph', '/greedy_selector',
    '/greedy_execution_manager', '/localPlanner', '/pathFollower',
    '/terrain_graph_drl_policy',
)


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    with open(temporary, 'w') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    os.replace(temporary, path)


def run_capture(command, timeout=15, check=False):
    try:
        result = subprocess.run(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=timeout, check=False)
    except (subprocess.TimeoutExpired, OSError) as error:
        if check:
            raise RuntimeError('{}: {}'.format(' '.join(command), error))
        return '', -1
    if check and result.returncode != 0:
        raise RuntimeError('{}: {}'.format(' '.join(command), result.stdout))
    return result.stdout, result.returncode


def start_process(command, log_path, environment):
    stream = open(log_path, 'w')
    process = subprocess.Popen(
        command, stdout=stream, stderr=subprocess.STDOUT, env=environment,
        start_new_session=True, text=True)
    return process, stream


def stop_process(process, name, timeout=20):
    result = {'name': name, 'pid': process.pid, 'already_exited': False,
              'signal': None, 'returncode': None}
    if process.poll() is not None:
        result['already_exited'] = True
        result['returncode'] = process.returncode
        return result
    for sig, label, wait_seconds in (
            (signal.SIGINT, 'SIGINT', timeout),
            (signal.SIGTERM, 'SIGTERM', 8),
            (signal.SIGKILL, 'SIGKILL', 3)):
        try:
            os.killpg(process.pid, sig)
            result['signal'] = label
            process.wait(timeout=wait_seconds)
            result['returncode'] = process.returncode
            return result
        except ProcessLookupError:
            result['returncode'] = process.poll()
            return result
        except subprocess.TimeoutExpired:
            continue
    result['returncode'] = process.poll()
    return result


def read_runtime(path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    try:
        with open(path, newline='') as stream:
            return list(csv.DictReader(stream))
    except (OSError, csv.Error):
        return []


def float_value(row, key, default=0.0):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def wait_for_master(process, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('仿真 roslaunch 在 ROS master 就绪前退出')
        _, code = run_capture(['rosnode', 'list'], timeout=5)
        if code == 0:
            return
        time.sleep(2)
    raise RuntimeError('等待 ROS master 超时')


def wait_for_sim_topics(process, timeout):
    deadline = time.monotonic() + timeout
    last_missing = list(REQUIRED_TOPICS)
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('仿真 roslaunch 在前端 topic 就绪前退出')
        output, code = run_capture(['rostopic', 'list'], timeout=6)
        topics = set(output.split()) if code == 0 else set()
        last_missing = [name for name in REQUIRED_TOPICS if name not in topics]
        if not last_missing:
            # topic 存在后，再确认关键地图和里程计确实各产生过一条消息。
            _, odom_code = run_capture(
                ['rostopic', 'echo', '-n', '1', '/laser_odom_init'], timeout=12)
            _, map_code = run_capture(
                ['rostopic', 'echo', '-n', '1', '/plane_OccMap/info'], timeout=15)
            if odom_code == 0 and map_code == 0:
                return
        time.sleep(3)
    raise RuntimeError('等待仿真前端超时；缺失 topic: {}'.format(last_missing))


def parse_controller_states(output):
    """解析 controller_manager/list_controllers 的 ROS service YAML 输出。"""
    try:
        response = yaml.safe_load(output) or {}
    except yaml.YAMLError:
        return {}
    controllers = response.get('controller') or []
    return {
        str(item.get('name')): str(item.get('state'))
        for item in controllers if isinstance(item, dict) and item.get('name')
    }


def wait_for_controllers(process, timeout):
    """要求 Scout 的五个 ros_control controller 均已加载并运行。"""
    deadline = time.monotonic() + timeout
    last_output = ''
    last_states = {}
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('仿真 roslaunch 在控制器就绪前退出')
        output, code = run_capture(
            ['rosservice', 'call', '/controller_manager/list_controllers'],
            timeout=10)
        last_output = output
        if code == 0:
            last_states = parse_controller_states(output)
            if all(last_states.get(name) == 'running'
                   for name in REQUIRED_CONTROLLERS):
                return output, last_states
        time.sleep(2)
    missing = [name for name in REQUIRED_CONTROLLERS
               if last_states.get(name) != 'running']
    raise RuntimeError(
        'Scout 控制器未全部 running；missing_or_stopped={} states={} '
        'last_response={!r}'.format(missing, last_states, last_output[-300:]))


def benchmark_ready(rows):
    if len(rows) < 3:
        return False
    recent = rows[-5:]
    if float_value(rows[-1], 'known_area_m2') <= 0.0:
        return False
    for field in ('plane_hz_sim', 'informative_graph_hz_sim',
                  'greedy_hz_sim', 'local_planner_hz_sim'):
        if max(float_value(row, field) for row in recent) <= 0.0:
            return False
    return True


def verify_manifest(repo_root, manifest_path):
    with open(manifest_path) as stream:
        manifest = json.load(stream)
    mismatches = []
    for relative, expected in manifest['baseline_files_sha256'].items():
        path = repo_root / relative
        actual = sha256(path) if path.exists() else None
        if actual != expected:
            mismatches.append({'path': relative, 'expected': expected,
                               'actual': actual})
    if mismatches:
        raise RuntimeError('Greedy-Terrain-v1 文件哈希漂移: {}'.format(mismatches))
    return manifest


def snapshot_parameters(output_path):
    snapshot = {}
    for namespace in PARAM_NAMESPACES:
        output, code = run_capture(['rosparam', 'get', namespace], timeout=10)
        if code == 0:
            try:
                snapshot[namespace] = yaml.safe_load(output)
            except yaml.YAMLError:
                snapshot[namespace] = output
        else:
            snapshot[namespace] = {'capture_error': output.strip()}
    with open(output_path, 'w') as stream:
        yaml.safe_dump(snapshot, stream, sort_keys=True, allow_unicode=True)
    return snapshot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, choices=sorted(SCENES), required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--duration', type=float, required=True,
                        help='就绪后固定仿真时长，单位 s')
    parser.add_argument('--mode', choices=('smoke', 'full'), default='full')
    parser.add_argument('--output-root')
    parser.add_argument('--startup-timeout-wall', type=float, default=180.0)
    parser.add_argument('--max-wall-factor', type=float, default=5.0)
    parser.add_argument(
        '--diagnostic-output',
        help='可选：启动只读 Scene 3 冷启动探针并写入该目录')
    args = parser.parse_args()

    script_path = pathlib.Path(__file__).resolve()
    package_root = script_path.parents[1]
    repo_root = package_root.parent
    output_root = pathlib.Path(args.output_root).resolve() if args.output_root else (
        package_root / 'artifacts' / 'benchmark')
    if args.mode == 'smoke':
        run_dir = output_root / 'smoke' / 'scene{}'.format(args.scene) / args.run_id
    else:
        run_dir = output_root / 'scene{}'.format(args.scene) / args.run_id
    if run_dir.exists() and any(run_dir.iterdir()):
        raise SystemExit('拒绝覆盖已有实验目录: {}'.format(run_dir))
    run_dir.mkdir(parents=True, exist_ok=True)
    logs_dir = run_dir / 'logs'
    logs_dir.mkdir()

    manifest_path = package_root / 'config' / 'greedy_terrain_v1_manifest.json'
    manifest = verify_manifest(repo_root, manifest_path)
    commit, _ = run_capture(['git', '-C', str(repo_root), 'rev-parse', 'HEAD'], check=True)
    status, _ = run_capture(['git', '-C', str(repo_root), 'status', '--short'], check=True)
    spawn = SCENES[args.scene]
    metadata = {
        'baseline_name': 'Greedy-Terrain-v1',
        'manifest_sha256': sha256(manifest_path),
        'manifest_version': manifest['version'],
        'git_commit': commit.strip(),
        'git_worktree_status_at_start': status.splitlines(),
        'scene_id': args.scene,
        'world_name': 'scene_{}'.format(args.scene),
        'run_id': args.run_id,
        'mode': args.mode,
        'fixed_duration_requested_sim_s': args.duration,
        'declared_start_pose_xyz': list(spawn),
        'random_seed_supported': False,
        'random_seed': None,
        'started_utc': utc_now(),
        'status': 'STARTING',
        'termination_reason': None,
        'process_shutdown': [],
    }
    atomic_json(run_dir / 'run_metadata.json', metadata)

    environment = os.environ.copy()
    # roslaunch DEBUG 日志会记录完整环境；benchmark 不需要外部服务凭据。
    for key in list(environment):
        upper = key.upper()
        if (upper.endswith('_KEY') or 'TOKEN' in upper or
                'SECRET' in upper or 'PASSWORD' in upper):
            environment.pop(key, None)
    environment['ROS_LOG_DIR'] = str(logs_dir / 'ros')
    environment['MPLCONFIGDIR'] = '/tmp/lrae-matplotlib'
    os.makedirs(environment['ROS_LOG_DIR'], exist_ok=True)
    sim_command = [
        'roslaunch', 'terrain_graph', 'benchmark_scene.launch',
        'scene_id:={}'.format(args.scene),
        'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
        'spawn_z:={}'.format(spawn[2]),
    ]
    closed_command = [
        'roslaunch', 'terrain_graph', 'greedy_closed_loop.launch',
        'enable_execution:=true', 'rviz:=false',
        'goal_cycles_csv:={}'.format(run_dir / 'goal_cycles_raw.csv'),
        'runtime_csv:={}'.format(run_dir / 'runtime_raw.csv'),
        'terrain_metrics_csv:={}'.format(run_dir / 'terrain_graph_runtime.csv'),
        'informative_metrics_csv:={}'.format(run_dir / 'informative_runtime.csv'),
        'greedy_metrics_csv:={}'.format(run_dir / 'greedy_runtime.csv'),
        'ranking_jsonl:={}'.format(run_dir / 'candidate_rankings.jsonl'),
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
        print('[{}] Scene {} 仿真启动，等待前端就绪'.format(utc_now(), args.scene),
              flush=True)
        wait_for_master(sim, args.startup_timeout_wall)
        wait_for_sim_topics(sim, args.startup_timeout_wall)
        controller_text, controller_states = wait_for_controllers(
            sim, args.startup_timeout_wall)
        (run_dir / 'controller_status_ready.txt').write_text(controller_text)
        controller_types, _ = run_capture(
            ['rosservice', 'call',
             '/controller_manager/list_controller_types'], timeout=12)
        (run_dir / 'controller_types_ready.txt').write_text(controller_types)
        metadata['controller_states_at_ready'] = controller_states
        metadata['required_controllers'] = list(REQUIRED_CONTROLLERS)
        atomic_json(run_dir / 'run_metadata.json', metadata)
        print('[{}] Scout 五个控制器均已 running'.format(utc_now()),
              flush=True)

        closed, closed_stream = start_process(
            closed_command, logs_dir / 'closed_loop_console.log', environment)
        processes.append(('closed_loop', closed))
        streams.append(closed_stream)
        if args.diagnostic_output:
            diagnostic_command = [
                sys.executable,
                str(package_root / 'scripts' / 'scene3_coldstart_probe.py'),
                '--output-dir', str(pathlib.Path(args.diagnostic_output).resolve()),
            ]
            diagnostic, diagnostic_stream = start_process(
                diagnostic_command, logs_dir / 'diagnostic_probe.log', environment)
            processes.append(('diagnostic_probe', diagnostic))
            streams.append(diagnostic_stream)
            metadata['launch_commands']['diagnostic_probe'] = diagnostic_command
            atomic_json(run_dir / 'run_metadata.json', metadata)
            print('[{}] 只读冷启动诊断探针已启动'.format(utc_now()), flush=True)
        metadata['status'] = 'WAITING_FOR_BENCHMARK_READY'
        atomic_json(run_dir / 'run_metadata.json', metadata)
        print('[{}] 地图/里程计已就绪，闭环启动'.format(utc_now()), flush=True)

        raw_runtime = run_dir / 'runtime_raw.csv'
        ready_deadline = time.monotonic() + args.startup_timeout_wall
        start_row = None
        while time.monotonic() < ready_deadline:
            if sim.poll() is not None or closed.poll() is not None:
                raise RuntimeError('benchmark 就绪前 roslaunch 退出')
            rows = read_runtime(raw_runtime)
            if benchmark_ready(rows):
                start_row = rows[-1]
                break
            time.sleep(2)
        if start_row is None:
            raise RuntimeError('等待 Graph/Greedy/local planner 就绪超时')

        start_ros = float_value(start_row, 'ros_timestamp')
        metadata['benchmark_start_ros_s'] = start_ros
        metadata['benchmark_start_wall_unix_s'] = float_value(
            start_row, 'wall_timestamp')
        metadata['benchmark_start_runtime_row'] = start_row
        metadata['status'] = 'RUNNING'
        snapshot_parameters(run_dir / 'rosparams.yaml')
        world, _ = run_capture(
            ['rosservice', 'call', '/gazebo/get_world_properties'], timeout=12)
        (run_dir / 'gazebo_world_properties.txt').write_text(world)
        cmd_info, _ = run_capture(['rostopic', 'info', '/cmd_vel'], timeout=10)
        (run_dir / 'cmd_vel_topic_info.txt').write_text(cmd_info)
        odom, _ = run_capture(
            ['rostopic', 'echo', '-n', '1', '-p', '/laser_odom_init'], timeout=12)
        (run_dir / 'start_odom.csv').write_text(odom)
        atomic_json(run_dir / 'run_metadata.json', metadata)
        print('[{}] benchmark 正式计时：ROS {:.3f} s，固定时长 {:.1f} s'.format(
            utc_now(), start_ros, args.duration), flush=True)

        wall_deadline = time.monotonic() + max(
            180.0, args.duration * args.max_wall_factor)
        next_progress = time.monotonic() + 20.0
        end_row = start_row
        while True:
            if sim.poll() is not None:
                raise RuntimeError('仿真 roslaunch 在固定时长结束前退出')
            if closed.poll() is not None:
                raise RuntimeError('闭环 roslaunch 在固定时长结束前退出')
            rows = read_runtime(raw_runtime)
            if rows:
                end_row = rows[-1]
                elapsed = float_value(end_row, 'ros_timestamp') - start_ros
                if elapsed >= args.duration:
                    break
            if time.monotonic() >= wall_deadline:
                raise RuntimeError('ROS 时间未能在墙钟上限内达到固定时长')
            if time.monotonic() >= next_progress:
                print('[{}] Scene {} {}：仿真已计时 {:.1f}/{:.1f} s，状态 {}'.format(
                    utc_now(), args.scene, args.run_id, max(0.0, elapsed),
                    args.duration, end_row.get('state', 'UNKNOWN')), flush=True)
                next_progress += 20.0
            time.sleep(2)

        metadata['benchmark_end_ros_s'] = float_value(end_row, 'ros_timestamp')
        metadata['benchmark_end_wall_unix_s'] = float_value(
            end_row, 'wall_timestamp')
        metadata['benchmark_end_runtime_row'] = end_row
        metadata['termination_reason'] = 'TIME_LIMIT'
        metadata['status'] = 'TIME_LIMIT'
        print('[{}] 达到固定仿真时长，开始安全停止'.format(utc_now()), flush=True)
    except Exception as error:
        metadata['status'] = 'INVALID'
        metadata['termination_reason'] = 'INFRASTRUCTURE_ERROR'
        metadata['error'] = repr(error)
        print('[{}] 实验无效：{}'.format(utc_now(), error), file=sys.stderr,
              flush=True)
    finally:
        # 先停闭环，确保 Manager 发布 /stop=2；再停 Gazebo。
        for name, process in reversed(processes):
            metadata['process_shutdown'].append(stop_process(process, name))
        for stream in streams:
            stream.close()
        metadata['finished_utc'] = utc_now()
        atomic_json(run_dir / 'run_metadata.json', metadata)

    summarize = package_root / 'scripts' / 'summarize_greedy_benchmark.py'
    result = subprocess.run(
        [sys.executable, str(summarize), '--run-dir', str(run_dir)],
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        env=environment, check=False)
    (logs_dir / 'summarizer.log').write_text(result.stdout)
    print(result.stdout, end='', flush=True)
    if metadata['status'] != 'TIME_LIMIT' or result.returncode != 0:
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
