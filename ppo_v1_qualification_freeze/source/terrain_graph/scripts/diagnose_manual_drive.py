#!/usr/bin/env python3
"""只启动仿真，手动发布 /cmd_vel，验证 Scout 执行链是否真的能前进。

这个测试刻意不启动 Greedy / local planner：如果手动线速度能让机器人前进，
说明问题在 pathFollower 的对齐条件；如果连手动都不动，说明 Scout 控制器或
URDF 链路本身失效。不修改任何算法与参数。
"""

import argparse
import json
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time

import yaml

SCENES = {1: (-14.0, -14.0, 0.3), 2: (-27.0, -27.0, 0.3),
          3: (-18.0, -20.0, 0.5), 4: (0.0, 0.0, 0.5)}
REQUIRED_CONTROLLERS = (
    'scout_state_controller', 'scout_motor_fr_controller',
    'scout_motor_fl_controller', 'scout_motor_rl_controller',
    'scout_motor_rr_controller',
)


def scrub():
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if ('KEY' in upper or 'TOKEN' in upper or 'SECRET' in upper or
                'PASSWORD' in upper or 'CREDENTIAL' in upper):
            environment.pop(key, None)
    return environment


def cleanup():
    for pattern in ('roslaunch', 'gzserver', 'gzclient', 'rosmaster',
                    'slam_sim_output_node', 'Traversibility_mapping',
                    'rostopic'):
        subprocess.run(['pkill', '-TERM', '-f', pattern], capture_output=True)
    time.sleep(3)
    for pattern in ('roslaunch', 'gzserver', 'rosmaster'):
        subprocess.run(['pkill', '-KILL', '-f', pattern], capture_output=True)
    time.sleep(2)


def stop(process):
    if process.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=12)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue


def read_pose(environment):
    try:
        probe = subprocess.run(['rostopic', 'echo', '-n', '1',
                                '/laser_odom_init'],
                               capture_output=True, text=True,
                               env=environment, timeout=15)
    except subprocess.TimeoutExpired:
        return None
    text = probe.stdout
    position = re.search(
        r'position:\s*\n\s*x: ([-\d.e]+)\s*\n\s*y: ([-\d.e]+)', text)
    orientation = re.search(
        r'orientation:\s*\n\s*x: ([-\d.e]+)\s*\n\s*y: ([-\d.e]+)'
        r'\s*\n\s*z: ([-\d.e]+)\s*\n\s*w: ([-\d.e]+)', text)
    if not position or not orientation:
        return None
    qx, qy, qz, qw = [float(value) for value in orientation.groups()]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {'x': float(position.group(1)), 'y': float(position.group(2)),
            'yaw': yaw}


def controller_states(text):
    try:
        response = yaml.safe_load(text) or {}
    except yaml.YAMLError:
        return {}
    return {
        str(item.get('name')): str(item.get('state'))
        for item in (response.get('controller') or [])
        if isinstance(item, dict) and item.get('name')
    }


def wait_until_ready(process, environment, timeout):
    """等待真实里程计和五个控制器，而不是只检查 topic 名称。"""
    deadline = time.monotonic() + timeout
    last_states = {}
    last_controller_text = ''
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('仿真 roslaunch 在执行链就绪前退出')
        try:
            response = subprocess.run(
                ['rosservice', 'call',
                 '/controller_manager/list_controllers'],
                capture_output=True, text=True, env=environment, timeout=10)
            last_controller_text = response.stdout
            if response.returncode == 0:
                last_states = controller_states(response.stdout)
        except subprocess.TimeoutExpired:
            pass
        controllers_ready = all(
            last_states.get(name) == 'running'
            for name in REQUIRED_CONTROLLERS)
        if controllers_ready:
            pose = read_pose(environment)
            if pose is not None:
                return last_controller_text, last_states, pose
        time.sleep(2)
    missing = [name for name in REQUIRED_CONTROLLERS
               if last_states.get(name) != 'running']
    raise RuntimeError(
        '等待 Scout 执行链超时；未运行控制器={}，states={}'.format(
            missing, last_states))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, default=1, choices=sorted(SCENES))
    parser.add_argument('--drive-seconds', type=float, default=20.0)
    parser.add_argument('--linear', type=float, default=0.25)
    parser.add_argument('--min-displacement-ratio', type=float, default=0.5)
    parser.add_argument('--startup-timeout-wall', type=float, default=240.0)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    output = pathlib.Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    environment = scrub()
    environment['ROS_LOG_DIR'] = str(output / 'ros')
    os.makedirs(environment['ROS_LOG_DIR'], exist_ok=True)
    spawn = SCENES[args.scene]

    cleanup()
    processes = []
    result = {
        'scene': args.scene,
        'commanded_linear': args.linear,
        'drive_seconds': args.drive_seconds,
        'startup_timeout_wall': args.startup_timeout_wall,
    }
    sim_log = None
    try:
        sim_log = open(output / 'sim.log', 'w')
        sim = subprocess.Popen(
            ['roslaunch', 'terrain_graph', 'benchmark_scene.launch',
             'scene_id:={}'.format(args.scene),
             'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
             'spawn_z:={}'.format(spawn[2])],
            stdout=sim_log, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(sim)

        controller_text, states, initial_pose = wait_until_ready(
            sim, environment, args.startup_timeout_wall)
        result['controllers'] = controller_text[:4000]
        result['controller_states'] = states
        result['controllers_running'] = True
        result['cmd_vel_info_before'] = subprocess.run(
            ['rostopic', 'info', '/cmd_vel'], capture_output=True, text=True,
            env=environment, timeout=15).stdout[:500]

        result['pose_before'] = initial_pose
        # 以 10 Hz 手动发布前进指令；Scout 控制器若正常应立即产生位移。
        driver = subprocess.Popen(
            ['rostopic', 'pub', '-r', '10', '/cmd_vel', 'geometry_msgs/Twist',
             '{{linear: {{x: {}, y: 0.0, z: 0.0}}, '
             'angular: {{x: 0.0, y: 0.0, z: 0.0}}}}'.format(args.linear)],
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
            env=environment, start_new_session=True, text=True)
        processes.append(driver)
        time.sleep(args.drive_seconds)
        stop(driver)
        time.sleep(1)
        result['pose_after'] = read_pose(environment)

        before, after = result['pose_before'], result['pose_after']
        if before and after:
            result['displacement_m'] = math.hypot(after['x'] - before['x'],
                                                  after['y'] - before['y'])
            result['yaw_change_rad'] = after['yaw'] - before['yaw']
            result['expected_displacement_m'] = (
                args.linear * args.drive_seconds)
            result['min_displacement_m'] = (
                result['expected_displacement_m'] *
                args.min_displacement_ratio)
            result['actuation_works'] = (
                result['controllers_running'] and
                result['displacement_m'] >= result['min_displacement_m'])
    except Exception as error:
        result['error'] = repr(error)
        result['actuation_works'] = False
    finally:
        for process in reversed(processes):
            stop(process)
        if sim_log is not None:
            sim_log.close()
        cleanup()

    with open(output / 'manual_drive.json', 'w') as stream:
        json.dump(result, stream, indent=2, ensure_ascii=False)
        stream.write('\n')
    print(json.dumps({key: value for key, value in result.items()
                      if key not in ('controllers', 'cmd_vel_info_before')},
                     indent=2, ensure_ascii=False))
    print('--- controllers ---')
    print(result.get('controllers', '')[:600])
    return 0 if result.get('actuation_works') else 2


if __name__ == '__main__':
    sys.exit(main())
