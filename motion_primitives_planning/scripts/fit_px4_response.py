#!/usr/bin/env python3
"""Fit and replay the high-speed Plane response from six empty-world ROS bags."""

import argparse
import math
import tempfile
from pathlib import Path

import numpy as np
import rosbag
import yaml


SPEEDS = tuple(range(10, 61, 10))
DT = .02
PREFIX = '/suav1/'


def roll_and_pitch(q):
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)),
            math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x)))))


def read_response(path):
    channels = dict(truth=[], command=[], hud=[])
    phases = {}
    complete = False
    truth_topic = PREFIX + 'gazebo_ground_truth'
    command_topic = PREFIX + 'mavros/setpoint_raw/attitude'
    hud_topic = PREFIX + 'mavros/vfr_hud'
    with rosbag.Bag(str(path)) as bag:
        for topic, msg, time in bag.read_messages(topics=['/rosout', truth_topic, command_topic, hud_topic]):
            stamp = time.to_sec()
            if topic == '/rosout':
                parts = msg.msg.split(' | ')
                if parts[0] == 'PX4 response step' and len(parts) > 1:
                    phases[parts[1]] = stamp
                if parts[0] == 'PX4 flight response test complete':
                    complete = True
            elif topic == truth_topic:
                pose, twist = msg.pose.pose, msg.twist.twist
                q = pose.orientation
                rotation = np.array([q.x, q.y, q.z])
                body = np.array([twist.linear.x, twist.linear.y, twist.linear.z])
                cross = 2 * np.cross(rotation, body)
                velocity = body + q.w * cross + np.cross(rotation, cross)
                roll, pitch = roll_and_pitch(q)
                gamma = math.atan2(velocity[2], math.hypot(*velocity[:2]))
                channels['truth'].append((msg.header.stamp.to_sec(), -roll, -pitch, gamma,
                                          pose.position.z, np.linalg.norm(velocity)))
            elif topic == command_topic:
                roll, pitch = roll_and_pitch(msg.orientation)
                channels['command'].append((msg.header.stamp.to_sec(), -roll, -pitch))
            else:
                channels['hud'].append((stamp, msg.airspeed))
    if len(phases) != 10 or not complete:
        raise ValueError('bag does not contain all ten flight response phases and the completion marker')
    arrays = {}
    for name, rows in channels.items():
        array = np.asarray(rows, dtype=float)
        if len(array) < 2 or not np.isfinite(array).all():
            raise ValueError(f'incomplete {name} samples')
        index = np.unique(array[:, 0], return_index=True)[1]
        arrays[name] = array[index]
    return arrays, phases


def fit_response(state, command):
    # Integrate over 120 ms to reduce differentiation noise. Disjoint physical
    # test phases supply independent inputs for the pitch, roll and path fit.
    window = 6
    changes = (state[window:] - state[:-window]) / (window * DT)

    def interval_average(values):
        sums = np.r_[0., np.cumsum(values)]
        return (sums[window:-1] - sums[:-window-1]) / window

    def fit_tau(axis):
        error = interval_average(command[:, axis] - state[:, axis])
        rate = changes[:, axis]
        if np.linalg.norm(error) < .1 or np.linalg.norm(rate) < .1:
            raise ValueError('insufficient pitch or roll excitation')
        gain = np.dot(error, rate) / np.dot(error, error)
        if gain <= 0.:
            raise ValueError('measured attitude response has the opposite sign to its command')
        return float(np.clip(1. / gain, .04, 2.))

    load = interval_average(1 - np.cos(state[:, 0]))
    alpha = interval_average(state[:, 1] - state[:, 2])
    basis = np.column_stack((np.ones(len(load)), load, changes[:, 2]))
    params, _, rank, _ = np.linalg.lstsq(basis, alpha, rcond=None)
    if rank != basis.shape[1] or np.ptp(state[:, 2]) < math.radians(2.):
        raise ValueError('insufficient flight-path excitation to fit the response')
    trim, bank, path_tau = params
    # Keep the continuous response numerically resolvable at the 20 ms step.
    path_tau = float(np.clip(path_tau, .025, .80))
    trim, bank = np.linalg.lstsq(basis[:, :2], alpha - path_tau * changes[:, 2], rcond=None)[0]
    return dict(pitch_tau=fit_tau(1), path_tau=path_tau, roll_tau=fit_tau(0),
                equilibrium_attack_deg=math.degrees(trim), bank_attack_deg=math.degrees(bank))


def replay_response(initial, input_angles, model):
    history = np.empty((len(input_angles), 3))
    history[0] = initial
    if model:
        equilibrium = math.radians(model['equilibrium_attack_deg'])
        bank_gain = math.radians(model['bank_attack_deg'])
    for i, (roll_cmd, pitch_cmd) in enumerate(input_angles[:-1]):
        roll, pitch, gamma = history[i]
        roll_rate = (roll_cmd - roll) / (model['roll_tau'] if model else .5)
        pitch_rate = (pitch_cmd - pitch) / (model['pitch_tau'] if model else 2.)
        gamma_rate = ((pitch - gamma - equilibrium - bank_gain * (1. - math.cos(roll))) /
                      model['path_tau'] if model else pitch_rate)
        history[i + 1] = history[i] + DT * np.array([roll_rate, pitch_rate, gamma_rate])
    return history


def replay_metrics(state, command, position, ground_speed, model):
    # Use the recorded attitude commands and ground speed to isolate errors
    # from the response model. Score separate one-second prediction windows.
    window = round(1. / DT)
    angles, height = [], []
    for start in range(0, len(state) - window, 10):
        stop = start + window
        prediction = replay_response(state[start], command[start:stop + 1], model)
        angles.append(np.degrees(prediction[-1] - state[stop]))
        dz = np.dot(np.sin(prediction[:-1, 2]), ground_speed[start:stop]) * DT
        height.append(dz - (position[stop] - position[start]))
    roll, pitch, path = np.sqrt(np.mean(np.square(angles), axis=0))
    return dict(roll_rmse_deg=float(roll), pitch_rmse_deg=float(pitch), flight_path_rmse_deg=float(path),
                height_rmse_m=float(np.sqrt(np.mean(np.square(height)))))


def analyze(path, speed):
    samples, phases = read_response(path)
    truth, command, hud = (samples[name] for name in ('truth', 'command', 'hud'))
    end = phases['recovery'] + 3.5
    time = np.arange(phases['baseline'] + .20, end, DT)
    for name, array in samples.items():
        relevant = array[(array[:, 0] >= time[0] - .15) & (array[:, 0] <= time[-1] + .15), 0]
        if not len(relevant) or relevant[0] > time[0] or relevant[-1] < time[-1] or np.max(np.diff(relevant)) > .25:
            raise ValueError(f'gap or incomplete {name} data during the maneuvers')
    state = np.column_stack([np.interp(time, truth[:, 0], column) for column in truth.T[1:4]])
    altitude = np.interp(time, truth[:, 0], truth[:, 4])
    ground_speed = np.interp(time, truth[:, 0], truth[:, 5])
    attitude = command[np.searchsorted(command[:, 0], time, side='right') - 1, 1:]
    baseline = hud[(hud[:, 0] >= phases['baseline']) & (hud[:, 0] < phases['roll positive']), 1]
    if len(baseline) < 10 or abs(np.median(baseline) - speed) > 1.0:
        raise ValueError(f'calibrated airspeed did not settle near {speed} m/s')
    split = np.searchsorted(time, phases['combined climb'])
    fit = fit_response(state[:split], attitude[:split])
    held_out = (state[split:], attitude[split:], altitude[split:], ground_speed[split:])
    report = dict(airspeed=speed, baseline_cas=float(np.median(baseline)), bag=str(path),
                  standard=replay_metrics(*held_out, None), calibrated=replay_metrics(*held_out, fit))
    return dict(airspeed=speed, **fit), report


def write_yaml(path, data):
    with tempfile.NamedTemporaryFile(mode='w', dir=str(path.parent), delete=False) as output:
        yaml.safe_dump(data, output, sort_keys=False)
    Path(output.name).replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings', type=Path)
    parser.add_argument('--install', type=Path, help='Replace the planner calibration after all six fits finish')
    args = parser.parse_args()
    points, reports, errors = [], [], []
    for speed in SPEEDS:
        bags = list((args.recordings / str(speed)).glob('px4_response*.bag'))
        try:
            if len(bags) != 1:
                raise ValueError('expected one completed bag')
            point, report = analyze(bags[0], speed)
            points.append(point)
            reports.append(report)
            print(f'{speed:2d} m/s | steady CAS {report["baseline_cas"]:.2f} m/s | '
                  f'held-out height RMSE {report["standard"]["height_rmse_m"]:.2f} → '
                  f'{report["calibrated"]["height_rmse_m"]:.2f} m', flush=True)
        except (ValueError, OSError, rosbag.ROSBagException) as exc:
            errors.append(dict(airspeed=speed, error=str(exc)))
            print(f'{speed:2d} m/s | {exc}', flush=True)
    write_yaml(args.recordings / 'calibration_report.yaml', dict(measurements=reports, errors=errors))
    if errors:
        return 1
    table = {'response_calibration': points}
    write_yaml(args.recordings / 'response_calibration.yaml', table)
    if args.install is not None:
        write_yaml(args.install, table)
        print(f'Planner calibration installed at {args.install}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
