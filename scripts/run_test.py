#!/usr/bin/env python3
"""Validation tests of Assignment I (README "Validation"): run one test, record, summarise.

Usage (launch running, CoppeliaSim simulating through the plugin):
  ros2 run sdcr_assignment1 run_test.py direct      [--joint elbow_joint --delta 0.05 --vel 0.05 --duration 1.0]
  ros2 run sdcr_assignment1 run_test.py trajectory  [--offset 0.15 --segment 3.0]
  ros2 run sdcr_assignment1 run_test.py switch      [--hold 2.0]
  ros2 run sdcr_assignment1 run_test.py startup     (right after the launch: home pose in /joint_states and TF)
  ros2 run sdcr_assignment1 run_test.py home        (move back to the home pose in 8 s)

Every run writes results/<test>_<date-time>/ (relative to the current directory):
  joint_states.csv      t, pos_<joint>, vel_<joint>          (measured, from /joint_states)
  controller_state.csv  t, ref_<joint>, fb_<joint>           (JTC desired and measured)
  events.csv            t, event                             (what the script did and when)
  summary.txt           the numbers for the README
Plot them with:  ros2 run sdcr_assignment1 plot_test.py results/<folder>
"""
# Python notes:
# - "import x" loads a module; "from x import y" takes the name y out of module x.
# - Indentation is the block structure (no braces). "def f(a, b=1):" defines a function, b has a default.
# - [expr for x in items] builds a list ("list comprehension"); {k: v for ...} builds a dict (key -> value map).
# - f'text {value:.3f}' is a formatted string: {value:.3f} inserts value with 3 decimals.
# - "with open(path, 'w') as f:" opens a file and closes it automatically at the end of the block.
# - try/except/finally: "finally" always runs, also after an error or Ctrl+C (used to stop the arm).

import argparse
import csv
import math
import os
import threading
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
       'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
JTC = 'joint_trajectory_controller'
FVC = 'forward_velocity_controller'


def load_home():
    """Home pose (rad) from the single source config/initial_positions.yaml, in ARM order."""
    path = os.path.join(get_package_share_directory('sdcr_assignment1'), 'config', 'initial_positions.yaml')
    with open(path) as f:
        data = yaml.safe_load(f)          # -> dict {joint name: value}
    return [float(data[j]) for j in ARM]


def to_duration(seconds):
    """float seconds -> builtin_interfaces/Duration (whole seconds + nanoseconds)."""
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def wait_future(future, timeout, what):
    """Waits for an rclpy future that the executor thread completes; raises after timeout seconds."""
    end = time.time() + timeout
    while not future.done():
        if time.time() > end:
            raise TimeoutError(f'{what}: no answer within {timeout:.1f} s')
        time.sleep(0.01)
    return future.result()


class Tester(Node):
    """Records /joint_states and the JTC state, and drives the controllers."""

    def __init__(self):
        super().__init__('assignment1_tester')   # calls the constructor of the base class Node
        self.lock = threading.Lock()             # callbacks run in the executor thread
        self.t0 = time.time()                    # all CSV times are seconds since this moment
        self.joint_rows = []                     # [t, pos..., vel...]
        self.state_rows = []                     # [t, ref..., fb...]
        self.events = []                         # [t, text]
        self.latest = None                       # last measured positions, ARM order

        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 50)
        self.create_subscription(JointTrajectoryControllerState, f'/{JTC}/controller_state',
                                 self.on_controller_state, 50)
        self.velocity_pub = self.create_publisher(Float64MultiArray, f'/{FVC}/commands', 10)
        self.trajectory_client = ActionClient(self, FollowJointTrajectory,
                                              f'/{JTC}/follow_joint_trajectory')
        self.switch_client = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.list_client = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.tf_buffer = Buffer()                               # stores the TF tree received on /tf, /tf_static
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # ---- recording (executor thread) ----
    def on_joint_state(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}   # /joint_states order is not ARM order
        if not all(j in index for j in ARM):
            return
        pos = [msg.position[index[j]] for j in ARM]
        vel = [msg.velocity[index[j]] if len(msg.velocity) > index[j] else math.nan for j in ARM]
        with self.lock:
            self.latest = pos
            self.joint_rows.append([time.time() - self.t0] + pos + vel)

    def on_controller_state(self, msg):
        # Humble's message has desired/actual; newer versions add reference/feedback. Use what is filled.
        ref = msg.reference if hasattr(msg, 'reference') and len(msg.reference.positions) else msg.desired
        fb = msg.feedback if hasattr(msg, 'feedback') and len(msg.feedback.positions) else msg.actual
        index = {name: i for i, name in enumerate(msg.joint_names)}
        if len(ref.positions) != len(msg.joint_names) or len(fb.positions) != len(msg.joint_names):
            return
        row = [ref.positions[index[j]] for j in ARM] + [fb.positions[index[j]] for j in ARM]
        with self.lock:
            self.state_rows.append([time.time() - self.t0] + row)

    def event(self, text):
        t = time.time() - self.t0
        with self.lock:
            self.events.append([t, text])
        self.get_logger().info(f'[{t:7.3f} s] {text}')

    def now(self):
        return time.time() - self.t0

    def current(self):
        """Latest measured arm positions (waits up to 5 s for the first message)."""
        end = time.time() + 5.0
        while True:
            with self.lock:
                if self.latest is not None:
                    return list(self.latest)
            if time.time() > end:
                raise TimeoutError('no /joint_states received - is the launch running?')
            time.sleep(0.01)

    # ---- controllers ----
    def controller_states(self):
        """-> dict {controller name: state}, e.g. {'joint_trajectory_controller': 'active'}."""
        if not self.list_client.wait_for_service(timeout_sec=5.0):
            raise TimeoutError('controller_manager/list_controllers not available')
        response = wait_future(self.list_client.call_async(ListControllers.Request()), 5.0, 'list_controllers')
        return {c.name: c.state for c in response.controller}

    def switch(self, activate, deactivate):
        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = SwitchController.Request.STRICT   # all or nothing
        request.timeout = to_duration(2.0)
        if not self.switch_client.wait_for_service(timeout_sec=5.0):
            raise TimeoutError('controller_manager/switch_controller not available')
        response = wait_future(self.switch_client.call_async(request), 5.0, 'switch_controller')
        self.event(f'switch activate={activate} deactivate={deactivate} -> ok={response.ok}')
        if not response.ok:
            raise RuntimeError('controller switch rejected (see the controller_manager log)')

    def send_velocity(self, values):
        self.velocity_pub.publish(Float64MultiArray(data=[float(v) for v in values]))

    def follow(self, waypoints, times, what):
        """Sends a JTC trajectory (waypoints in ARM order, times from start in s); waits for the result."""
        if not self.trajectory_client.wait_for_server(timeout_sec=5.0):
            raise TimeoutError('follow_joint_trajectory action server not available')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        for q, t in zip(waypoints, times):      # zip pairs the two lists element by element
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in q]
            point.velocities = [0.0] * len(ARM)   # stop at every waypoint
            point.time_from_start = to_duration(t)
            goal.trajectory.points.append(point)
        self.event(f'{what}: trajectory sent ({len(waypoints)} points, {times[-1]:.1f} s)')
        handle = wait_future(self.trajectory_client.send_goal_async(goal), 5.0, 'send_goal')
        if not handle.accepted:
            raise RuntimeError(f'{what}: goal rejected by the JTC')
        result = wait_future(handle.get_result_async(), times[-1] + 10.0, 'trajectory result').result
        self.event(f'{what}: result error_code={result.error_code} "{result.error_string}"')
        return result

    # ---- output ----
    def save(self, folder, summary_lines):
        print('\n'.join(summary_lines))          # first, so the numbers are never lost
        try:
            os.makedirs(folder, exist_ok=True)
        except PermissionError:
            fallback = os.path.join('/tmp', os.path.basename(folder))
            print(f'Cannot write {folder} (permissions of the shared folder?) - saving to {fallback}')
            folder = fallback
            os.makedirs(folder, exist_ok=True)
        with self.lock:
            joint_rows, state_rows, events = list(self.joint_rows), list(self.state_rows), list(self.events)
        with open(os.path.join(folder, 'joint_states.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t'] + [f'pos_{j}' for j in ARM] + [f'vel_{j}' for j in ARM])
            w.writerows(joint_rows)
        with open(os.path.join(folder, 'controller_state.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t'] + [f'ref_{j}' for j in ARM] + [f'fb_{j}' for j in ARM])
            w.writerows(state_rows)
        with open(os.path.join(folder, 'events.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'event'])
            w.writerows(events)
        with open(os.path.join(folder, 'summary.txt'), 'w') as f:
            f.write('\n'.join(summary_lines) + '\n')
        print(f'\nSaved to {folder}')

    def rows_between(self, t_start, t_end):
        with self.lock:
            return [r for r in self.joint_rows if t_start <= r[0] <= t_end]


# ---------------------------------------------------------------- tests
def require_active(node, name):
    states = node.controller_states()
    if states.get(name) != 'active':     # dict.get returns None if the key is missing
        raise RuntimeError(f'{name} must be active (state: {states.get(name)})')


def test_direct(node, args):
    """Small displacement of one joint in position mode (JTC, 0.5 s step) and in velocity mode (FVC)."""
    require_active(node, JTC)
    j = ARM.index(args.joint)
    q0 = node.current()
    lines = [f'Direct joint commands - joint {args.joint}',
             f'Declared tolerances: position final error <= 0.01 rad; '
             f'velocity mean error <= 10 % of the command']

    # position mode: one waypoint reached in 0.5 s (fast, close to a step), hold, back
    target = list(q0)
    target[j] += args.delta
    t_cmd = node.now()
    node.follow([target, target], [0.5, 2.0], 'position step')
    q = node.current()
    pos_err = q[j] - target[j]
    rows = node.rows_between(t_cmd, node.now())
    peak = max(r[1 + j] for r in rows) if args.delta > 0 else min(r[1 + j] for r in rows)
    overshoot = (peak - target[j]) * (1 if args.delta > 0 else -1)
    lines += [f'Position mode: command {args.delta:+.4f} rad in 0.5 s; final error {pos_err:+.5f} rad '
              f'({math.degrees(pos_err):+.3f} deg); overshoot {max(overshoot, 0.0):.5f} rad']
    node.follow([q0], [1.5], 'back to start')

    # velocity mode: switch, command for a fixed time, always end with zero
    node.switch([FVC], [JTC])
    try:
        command = [0.0] * len(ARM)
        command[j] = args.vel
        q_start = node.current()[j]
        node.event(f'velocity command {args.vel:+.4f} rad/s for {args.duration:.2f} s')
        t_v0 = node.now()
        end = time.time() + args.duration
        while time.time() < end:
            node.send_velocity(command)             # re-sent at 20 Hz (the controller keeps the last one)
            time.sleep(0.05)
        node.send_velocity([0.0] * len(ARM))
        t_v1 = node.now()
        node.event('velocity command 0')
        time.sleep(1.0)
        q_end = node.current()[j]
        # mean measured velocity over the middle half of the command window (start/stop transients excluded)
        mid = node.rows_between(t_v0 + 0.25 * args.duration, t_v1 - 0.25 * args.duration)
        vel_mean = sum(r[1 + len(ARM) + j] for r in mid) / max(len(mid), 1)
        lines += [f'Velocity mode: command {args.vel:+.4f} rad/s for {args.duration:.2f} s; '
                  f'measured mean velocity {vel_mean:+.5f} rad/s (error {100 * (vel_mean - args.vel) / args.vel:+.1f} %); '
                  f'displacement {q_end - q_start:+.5f} rad (ideal {args.vel * args.duration:+.5f} rad)']
    finally:
        node.send_velocity([0.0] * len(ARM))
        node.switch([JTC], [FVC])
    node.follow([q0], [2.0], 'back to start')
    return lines


def test_trajectory(node, args):
    """Trajectory from home through 3 configurations and back; desired vs measured from the JTC state."""
    require_active(node, JTC)
    home = load_home()
    q0 = node.current()
    if max(abs(a - b) for a, b in zip(q0, home)) > 0.02:
        node.follow([home], [8.0], 'go home first')
    d = args.offset
    # three configurations around home; every joint moves at least once, the gripper stays high
    offsets = [[+d, +d / 2, 0, 0, +d, 0],
               [0, 0, -d, +d, 0, +d],
               [-d, -d / 2, +d / 2, -d, -d, -d]]
    waypoints = [[h + o for h, o in zip(home, off)] for off in offsets] + [home]
    times = [args.segment * (i + 1) for i in range(len(waypoints))]
    t_start = node.now()
    result = node.follow(waypoints, times, 'trajectory')
    t_end = node.now()
    with node.lock:
        rows = [r for r in node.state_rows if t_start <= r[0] <= t_end]
    lines = [f'Joint trajectory - {len(offsets)} configurations + home, offset {d} rad, '
             f'{args.segment} s per segment',
             'Declared tolerances: tracking |desired - measured| <= 0.1 rad (JTC path tolerance), '
             'final error <= 0.01 rad (JTC goal tolerance)',
             f'Action result: error_code {result.error_code} ("{result.error_string}"), 0 = SUCCESSFUL',
             f'{"joint":22s} {"max err [rad]":>14s} {"RMS err [rad]":>14s} {"final err [rad]":>16s}']
    final = node.current()
    for k, name in enumerate(ARM):
        errors = [r[1 + k] - r[1 + len(ARM) + k] for r in rows]
        max_err = max(abs(e) for e in errors) if errors else math.nan
        rms = math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else math.nan
        lines.append(f'{name:22s} {max_err:14.5f} {rms:14.5f} {final[k] - home[k]:+16.5f}')
    lines.append(f'Samples: {len(rows)} controller_state messages')
    return lines


def test_switch(node, args):
    """JTC -> velocity controller (zero command) -> JTC, holding still; measures motion caused by each switch."""
    require_active(node, JTC)
    lines = ['Controller switching - position (JTC) -> velocity (FVC, zero command) -> position (JTC)',
             'Declared tolerance: no unintended motion, |q - q_before_switch| <= 0.002 rad '
             f'during {args.hold} s after each switch']
    stages = [([FVC], [JTC], 'JTC -> FVC'), ([JTC], [FVC], 'FVC -> JTC')]
    time.sleep(args.hold)
    for activate, deactivate, label in stages:
        q_before = node.current()
        t_switch = node.now()
        node.switch(activate, deactivate)
        if FVC in activate:
            node.send_velocity([0.0] * len(ARM))
        time.sleep(args.hold)
        rows = node.rows_between(t_switch, node.now())
        deviation = [max(abs(r[1 + k] - q_before[k]) for r in rows) for k in range(len(ARM))]
        states = node.controller_states()
        lines.append(f'{label}: max |dq| per joint [rad] = ' + ', '.join(f'{v:.5f}' for v in deviation)
                     + f'  -> {"OK" if max(deviation) <= 0.002 else "EXCEEDED"}; controllers: '
                     + ', '.join(f'{n}={s}' for n, s in states.items()))
    return lines


def test_startup(node, args):
    """Run right after the launch: measured joints = home pose (YAML), and the TCP pose from TF."""
    home = load_home()
    time.sleep(2.0)                        # let /joint_states and /tf arrive
    q = node.current()
    lines = ['Startup and feedback',
             'Declared tolerance: |measured - home| <= 0.001 rad per joint (the arm must start in the home pose)',
             f'{"joint":22s} {"home [rad]":>11s} {"measured [rad]":>15s} {"diff [rad]":>11s}']
    for name, h, m in zip(ARM, home, q):
        lines.append(f'{name:22s} {h:11.5f} {m:15.5f} {m - h:+11.6f}')
    worst = max(abs(m - h) for h, m in zip(home, q))
    lines.append(f'Max |diff| = {worst:.6f} rad -> {"OK" if worst <= 0.001 else "EXCEEDED"}')
    # TCP pose from TF (robot_state_publisher, fed by /joint_states): compare with CoppeliaSim by hand
    for frame in ['tool0', 'ft_wrench']:
        try:
            tf = node.tf_buffer.lookup_transform('world', frame, Time())   # Time() = latest available
            p, r = tf.transform.translation, tf.transform.rotation
            lines.append(f'TF world -> {frame}: position ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}) m, '
                         f'quaternion xyzw ({r.x:.4f}, {r.y:.4f}, {r.z:.4f}, {r.w:.4f})')
        except Exception as e:
            lines.append(f'TF world -> {frame}: not available ({e})')
    states = node.controller_states()
    lines.append('Controllers: ' + ', '.join(f'{n}={s}' for n, s in states.items()))
    return lines


def test_home(node, args):
    require_active(node, JTC)
    node.follow([load_home()], [8.0], 'home')
    return ['Moved to the home pose.']


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('test', choices=['startup', 'direct', 'trajectory', 'switch', 'home'])
    parser.add_argument('--joint', default='elbow_joint', choices=ARM)
    parser.add_argument('--delta', type=float, default=0.05, help='position step [rad]')
    parser.add_argument('--vel', type=float, default=0.05, help='velocity command [rad/s]')
    parser.add_argument('--duration', type=float, default=1.0, help='velocity command time [s]')
    parser.add_argument('--offset', type=float, default=0.15, help='trajectory offsets [rad]')
    parser.add_argument('--segment', type=float, default=3.0, help='time per trajectory segment [s]')
    parser.add_argument('--hold', type=float, default=2.0, help='hold time around each switch [s]')
    parser.add_argument('--out', default='results', help='parent folder for the result folders')
    args = parser.parse_args()

    rclpy.init()
    node = Tester()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    # the executor runs the callbacks in a background thread; this thread runs the test sequence
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    tests = {'startup': test_startup, 'direct': test_direct, 'trajectory': test_trajectory, 'switch': test_switch, 'home': test_home}
    folder = os.path.join(args.out, f'{args.test}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    try:
        node.current()                   # wait for the first /joint_states
        time.sleep(0.5)                  # some data before the first command
        lines = tests[args.test](node, args)
        time.sleep(0.5)
        if args.test != 'home':
            node.save(folder, lines)
        else:
            print('\n'.join(lines))
    except Exception as e:               # also KeyboardInterrupt is handled by finally below
        node.get_logger().error(f'Test failed: {e}')
        try:
            node.save(folder, [f'TEST FAILED: {e}'])
        except Exception as save_error:
            node.get_logger().error(f'Could not save the results: {save_error}')
        raise
    finally:
        node.send_velocity([0.0] * len(ARM))   # never leave a velocity command running
        time.sleep(0.2)
        # order matters: stop the executor and wait for its thread, then destroy the node, then shut down
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':   # true only when the file is run as a program, not imported
    main()
