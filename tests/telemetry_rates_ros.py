#!/usr/bin/env python3
"""Verify single-authority default timing (1/5 ms, 100 Hz local/imu), explicit overrides, resting IMU, and 0.36 hover equilibrium over real ROS1."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
import xmlrpc.client

from frozen_session import robot, session
from world_client import Xsim, until


def run_case(binary, root, rospy, *, label, frozen_doc, expected_step_ns, expected_output_ns,
             expected_rates, align_period_ns, expected_counts, expected_exact_deltas_ns):
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import AttitudeTarget
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu

    stamps, lock, subs = {}, threading.Lock(), []
    topics = {
        'clock': ('/clock', Clock),
        'localization_pose': ('/uav1/pose', PoseStamped),
        'local_pose': ('/uav1/mavros/local_position/pose', PoseStamped),
        'local_velocity': ('/uav1/mavros/local_position/velocity_local', TwistStamped),
        'imu': ('/uav1/mavros/imu/data', Imu),
        'imu_raw': ('/uav1/mavros/imu/data_raw', Imu),
        'target': ('/uav1/mavros/setpoint_raw/target_attitude', AttitudeTarget),
    }

    for key, (topic, kind) in topics.items():
        stamps[key] = []

        def record(msg, key=key):
            ts = msg.clock.to_nsec() if key == 'clock' else msg.header.stamp.to_nsec()
            with lock:
                stamps[key].append(ts)

        subs.append(rospy.Subscriber(topic, kind, record, queue_size=4096, tcp_nodelay=True))

    x = Xsim(binary, root / label, frozen_doc, ros=True, paused=False)
    try:
        x.start()
        until(lambda: all(s.get_num_connections() > 0 for s in subs), label + ': ROS connections', seconds=15)

        status, world = x.call('GET', '/v1/world')
        assert status == 200, (status, world)
        diag = world['diagnostics']
        assert diag['model_step_ns'] == expected_step_ns, diag
        telemetry = diag['telemetry']
        assert telemetry['snapshot_period_ns'] == expected_output_ns, telemetry
        assert telemetry['requested_rates_hz'] == expected_rates, telemetry
        epoch_ns = diag['epoch_ns']

        # Wait until /clock is flowing after all TCPROS subscriptions connected, then choose a
        # deterministic 1.000 s simulation-time window aligned to align_period_ns relative to epoch_ns.
        until(lambda: _latest(stamps, lock, 'clock') > epoch_ns, label + ': clock flowing', seconds=10)
        connected_ns = _latest(stamps, lock, 'clock')
        status, world_before = x.call('GET', '/v1/world')
        assert status == 200
        coalesced_before = world_before['diagnostics']['publication']['coalesced_worker_frames']
        misses_before = world_before['diagnostics']['output_misses']

        offset = (connected_ns + 100_000_000) - epoch_ns
        aligned_offset = ((offset + align_period_ns - 1) // align_period_ns) * align_period_ns
        window_start = epoch_ns + aligned_offset
        window_end = window_start + 1_000_000_000
        until(lambda: _latest(stamps, lock, 'clock') >= window_end + 50_000_000,
              label + ': 1.0s simulation window', seconds=15)
        x.operation('POST', '/v1/world/pause', {})
        time.sleep(0.05)

        status, world_after = x.call('GET', '/v1/world')
        assert status == 200
        coalesced_after = world_after['diagnostics']['publication']['coalesced_worker_frames']
        misses_after = world_after['diagnostics']['output_misses']
        assert coalesced_after == coalesced_before, (label, coalesced_before, coalesced_after)
        assert misses_after == misses_before, (label, misses_before, misses_after)

        summary = {'label': label, 'model_step_ns': expected_step_ns, 'output_period_ns': expected_output_ns,
                   'requested_rates_hz': telemetry['requested_rates_hz'],
                   'effective_cap_hz': telemetry['effective_cap_hz'], 'topics': {}}
        with lock:
            snapshot = {k: list(v) for k, v in stamps.items()}

        for key, want_count in expected_counts.items():
            # World emits frame n at stamp >= epoch + n * output_period, so [window_start, window_end)
            # contains exactly 1.000 s of frames, and extending by half a frame captures the boundary frame.
            in_win = [ts for ts in snapshot[key] if window_start <= ts < window_end]
            with_end = [ts for ts in snapshot[key] if window_start <= ts < window_end + expected_output_ns // 2]
            deltas = [with_end[i] - with_end[i - 1] for i in range(1, len(with_end))]
            rounded_ms_hist = {str(k): v for k, v in sorted(Counter(round(d / 1_000_000) for d in deltas).items())}
            min_ms = round(min(deltas) / 1e6, 4) if deltas else 0.0
            mean_ms = round((sum(deltas) / len(deltas)) / 1e6, 4) if deltas else 0.0
            max_ms = round(max(deltas) / 1e6, 4) if deltas else 0.0
            summary['topics'][key] = {
                'count_1s': len(in_win), 'hz_1s': float(len(in_win)),
                'delta_ms_min': min_ms, 'delta_ms_mean': mean_ms, 'delta_ms_max': max_ms,
                'delta_rounded_ms_hist': rounded_ms_hist,
            }
            assert len(in_win) == want_count, (label, key, len(in_win), want_count, summary['topics'][key])
            if key in expected_exact_deltas_ns:
                want_delta = expected_exact_deltas_ns[key]
                assert len(deltas) == want_count, (label, key, len(deltas), want_count)
                assert all(abs(d - want_delta) <= 1_000_000 for d in deltas), (label, key, summary['topics'][key], want_delta)
        return summary
    finally:
        for s in subs:
            s.unregister()
        x.stop()


def _latest(stamps, lock, key):
    with lock:
        return stamps[key][-1] if stamps[key] else -1


def run_hover_equilibrium(binary, root, rospy, *, frozen_doc):
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import AttitudeTarget, PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from sensor_msgs.msg import Imu

    latest, lock, subs = {}, threading.Lock(), []
    topics = {
        'pose': ('/uav1/mavros/local_position/pose', PoseStamped),
        'velocity': ('/uav1/mavros/local_position/velocity_local', TwistStamped),
        'imu': ('/uav1/mavros/imu/data', Imu),
        'target': ('/uav1/mavros/setpoint_raw/target_attitude', AttitudeTarget),
        'state': ('/uav1/mavros/state', State),
    }
    for key, (topic, kind) in topics.items():
        def record(msg, key=key):
            with lock:
                latest[key] = msg
        subs.append(rospy.Subscriber(topic, kind, record, queue_size=1, tcp_nodelay=True))

    def last(key):
        with lock:
            return latest.get(key)

    def stamp(msg):
        return msg.header.stamp.to_nsec()

    pva = rospy.Publisher('/uav1/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
    att = rospy.Publisher('/uav1/mavros/setpoint_raw/attitude', AttitudeTarget, queue_size=1)
    x = Xsim(binary, root / 'hover_equilibrium_036', frozen_doc, ros=True, paused=True)
    try:
        x.start()
        until(lambda: all(s.get_num_connections() > 0 for s in subs), 'hover: feedback connections', seconds=15)
        until(lambda: pva.get_num_connections() > 0 and att.get_num_connections() > 0, 'hover: command connections', seconds=15)

        def step(steps):
            result = x.operation('POST', '/v1/world/step', {'steps': steps})
            return int(result['result']['time']['nanoseconds'])

        # Ground contact resting IMU check: zero drag-quadrature bias on the pad.
        rest_t = step(50)
        until(lambda: last('imu') and stamp(last('imu')) >= rest_t - 10_000_000,
              'hover: resting IMU sample', seconds=10)
        rest_imu = last('imu').linear_acceleration
        rest_bias = rest_imu.z - 9.8066
        assert abs(rest_imu.x) < 1e-6 and abs(rest_imu.y) < 1e-6 and abs(rest_bias) < 1e-6, (
            'resting IMU bias on pad', (rest_imu.x, rest_imu.y, rest_imu.z), rest_bias)

        rospy.wait_for_service('/uav1/mavros/cmd/arming', timeout=5)
        arm = rospy.ServiceProxy('/uav1/mavros/cmd/arming', CommandBool)
        mode = rospy.ServiceProxy('/uav1/mavros/set_mode', SetMode)
        assert arm(True).success
        until(lambda: last('state') and last('state').armed, 'hover: armed', seconds=10)

        pva_cmd = PositionTarget()
        pva_cmd.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        pva_cmd.type_mask = PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE
        pva_cmd.position.z = 2.0

        settled_chunks = 0
        for _ in range(100):
            pva.publish(pva_cmd)
            t = step(100)
            if not (last('state') and last('state').mode == 'OFFBOARD'):
                mode(0, 'OFFBOARD')
            until(lambda: last('pose') and stamp(last('pose')) >= t - 10_000_000
                  and last('velocity') and stamp(last('velocity')) >= t - 10_000_000,
                  'hover: takeoff feedback', seconds=10)
            z = last('pose').pose.position.z
            vz = last('velocity').twist.linear.z
            if last('state') and last('state').mode == 'OFFBOARD' and abs(z - 2.0) < 0.02 and abs(vz) < 0.02:
                settled_chunks += 1
                if settled_chunks >= 5:
                    break
            else:
                settled_chunks = 0
        assert settled_chunks >= 5, ('did not settle at z=2.0', last('pose'), last('velocity'), last('state'))
        until(lambda: last('target') and stamp(last('target')) >= t - 100_000_000, 'hover: settled target', seconds=10)
        settled_z = last('pose').pose.position.z
        settled_vz = last('velocity').twist.linear.z
        settled_thrust = last('target').thrust
        assert abs(settled_thrust - 0.36) < 0.005, ('closed-loop hover thrust mismatch', settled_thrust)

        # Open-loop hover equilibrium at MPC_THR_HOVER = 0.36 for 1.0 s (1000 x 1 ms steps).
        raw_cmd = AttitudeTarget()
        raw_cmd.type_mask = AttitudeTarget.IGNORE_ATTITUDE
        raw_cmd.thrust = 0.36
        switch_start = t

        def switch_step():
            att.publish(raw_cmd)
            step(100)
            tgt = last('target')
            return tgt if (tgt and stamp(tgt) >= switch_start and tgt.type_mask == 128) else None

        switched = until(switch_step, 'hover: open-loop switch', seconds=10)
        assert abs(switched.thrust - 0.36) < 1e-6, switched
        t_switch = stamp(switched)
        until(lambda: last('pose') and stamp(last('pose')) >= t_switch, 'hover: switch pose', seconds=10)
        z_start = last('pose').pose.position.z

        for _ in range(10):
            att.publish(raw_cmd)
            t_open = step(100)
        until(lambda: last('pose') and stamp(last('pose')) >= t_open - 10_000_000
              and last('velocity') and stamp(last('velocity')) >= t_open - 10_000_000
              and last('imu') and stamp(last('imu')) >= t_open - 10_000_000,
              'hover: open-loop end feedback', seconds=10)
        z_end = last('pose').pose.position.z
        vz_end = last('velocity').twist.linear.z
        open_imu_az = last('imu').linear_acceleration.z
        delta_z = z_end - z_start
        assert abs(delta_z) < 0.02, ('open-loop 0.36 hover altitude drift', z_start, z_end, delta_z)
        assert abs(vz_end) < 0.02, ('open-loop 0.36 hover vertical velocity', vz_end)
        assert abs(open_imu_az - 9.8066) < 0.05, ('open-loop 0.36 hover IMU az', open_imu_az)

        return {
            'resting_imu_az_m_s2': rest_imu.z,
            'resting_imu_bias_m_s2': rest_bias,
            'settled_z_m': round(settled_z, 6),
            'settled_vz_m_s': round(settled_vz, 6),
            'settled_thrust': round(settled_thrust, 6),
            'open_loop_036_delta_z_m': round(delta_z, 6),
            'open_loop_036_vz_m_s': round(vz_end, 6),
            'open_loop_036_imu_az_m_s2': round(open_imu_az, 6),
        }
    finally:
        for s in subs:
            s.unregister()
        pva.unregister()
        att.unregister()
        x.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--xsim', required=True)
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    owned = not args.output
    root = Path(tempfile.mkdtemp(prefix='xsim-telemetry-rates-ros-')) if owned else Path(args.output)
    if not owned and root.exists():
        shutil.rmtree(root)
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    for name in ('ros-home', 'ros-log'):
        (root / name).mkdir(mode=0o700, exist_ok=True)
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',
                      ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                      ROS_HOME=str(root / 'ros-home'), ROS_LOG_DIR=str(root / 'ros-log'))
    master_log = (root / 'roscore.log').open('w')
    master = subprocess.Popen(['roscore', '-p', str(port)], stdout=master_log, stderr=subprocess.STDOUT,
                              start_new_session=True)
    try:
        master_rpc = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        until(lambda: master.poll() is None and _master_ready(master_rpc), 'private ROS master', seconds=15)
        import rospy
        rospy.init_node('xsim_telemetry_rates_ros_test', disable_signals=True)

        uav = [robot('px4-1', 'uav1', 'px4_multirotor', (0.0, 0.0, 0.0))]

        default_doc = session(uav, model_step_ms=None, output_period_ms=None, telemetry_rates_hz=None)
        assert default_doc['scene']['parameters'] == {}
        default_summary = run_case(
            args.xsim, root, rospy, label='default_omitted_5ms_100hz', frozen_doc=default_doc,
            expected_step_ns=1_000_000, expected_output_ns=5_000_000,
            expected_rates={'localization': 125, 'local': 100, 'imu': 100, 'imu_raw': 30,
                            'state': 1, 'extended_state': 1, 'target': 10},
            align_period_ns=200_000_000,
            expected_counts={'clock': 200, 'localization_pose': 125, 'local_pose': 100,
                             'local_velocity': 100, 'imu': 100, 'imu_raw': 30, 'target': 10},
            expected_exact_deltas_ns={'clock': 5_000_000, 'local_pose': 10_000_000,
                                      'local_velocity': 10_000_000, 'imu': 10_000_000,
                                      'target': 100_000_000},
        )
        # On a 5 ms grid, 125 Hz (8 ms) localization has exact 125.0 Hz mean rate with
        # repeating 40 ms-cycle intervals {10, 10, 5, 10, 5} ms (75x 10 ms + 50x 5 ms over 1.0 s).
        assert default_summary['topics']['localization_pose']['delta_rounded_ms_hist'] == {
            '5': 50, '10': 75,
        }, default_summary['topics']['localization_pose']

        override_doc = session(uav, model_step_ms=2, output_period_ms=8,
                               telemetry_rates_hz={'imu': 30})
        override_summary = run_case(
            args.xsim, root, rospy, label='override_8ms_30hz', frozen_doc=override_doc,
            expected_step_ns=2_000_000, expected_output_ns=8_000_000,
            expected_rates={'localization': 125, 'local': 100, 'imu': 30, 'imu_raw': 30,
                            'state': 1, 'extended_state': 1, 'target': 10},
            align_period_ns=200_000_000,
            expected_counts={'clock': 125, 'localization_pose': 125, 'local_pose': 100,
                             'local_velocity': 100, 'imu': 30, 'imu_raw': 30, 'target': 10},
            expected_exact_deltas_ns={'clock': 8_000_000, 'localization_pose': 8_000_000},
        )

        hover_summary = run_hover_equilibrium(args.xsim, root, rospy, frozen_doc=default_doc)

        print(json.dumps({'result': 'PASS', 'defaults': default_summary,
                          'override': override_summary, 'hover_equilibrium_036': hover_summary}, indent=2))
    finally:
        try:
            import rospy
            rospy.signal_shutdown('done')
        except Exception:
            pass
        try:
            os.killpg(master.pid, signal.SIGTERM)
            master.wait(timeout=10)
        except Exception:
            try:
                os.killpg(master.pid, signal.SIGKILL)
                master.wait(timeout=5)
            except Exception:
                pass
        master_log.close()
        if owned:
            shutil.rmtree(root, ignore_errors=True)


def _master_ready(rpc):
    try:
        return rpc.getPid('/xsim_telemetry_rates_ros_test')[0] == 1
    except Exception:
        return False


if __name__ == '__main__':
    main()
