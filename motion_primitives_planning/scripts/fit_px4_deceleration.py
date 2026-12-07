#!/usr/bin/env python3
"""Fit the high-speed Plane's along-path acceleration from empty-world CAS steps."""

import argparse
from pathlib import Path
from typing import NamedTuple

import numpy as np
import rosbag

from fit_px4_response import PREFIX, write_yaml


SPEEDS = (30, 40, 50, 60)
DT = .05
GRAVITY = 9.81
THROTTLE_MIN = .05
THROTTLE_MAX = .60
THROTTLE_TRIM = .25
SPEED_KP = .045
SPEED_KI = .02
TERMS = ('constant', 'speed', 'speed_squared', 'throttle', 'speed_times_throttle')


class Samples(NamedTuple):
    time: np.ndarray
    speed: np.ndarray
    throttle: np.ndarray
    path: np.ndarray
    speed_integral: np.ndarray
    xy: np.ndarray


def features(speed, throttle):
    x = (np.asarray(speed) - 40.) / 20.
    u = np.asarray(throttle)
    return np.stack(np.broadcast_arrays(1., x, x ** 2, u, x * u), axis=-1)


def airspeed_rate(speed, throttle, path, coefficients):
    return features(speed, throttle) @ coefficients - GRAVITY * np.sin(path)


def fit_speed_model(training):
    total_basis = []
    total_response = []
    interval = 10
    for segment in training:
        basis = features(segment.speed, segment.throttle)
        normal = np.column_stack((basis, GRAVITY * np.sin(segment.path)))
        integral = np.vstack((np.zeros(normal.shape[1]), np.cumsum(normal[:-1], axis=0) * DT))
        measured = segment.speed[interval:] - segment.speed[:-interval]
        integrated = integral[interval:] - integral[:-interval]
        total_basis.append(integrated[:, :-1])
        total_response.append(measured + integrated[:, -1])
    x, y = np.concatenate(total_basis), np.concatenate(total_response)

    # Integrate over half a second before fitting so airspeed quantization and
    # the different ROS topic update rates do not dominate the acceleration.
    def regress(design):
        weights = np.ones(len(y))
        for _ in range(5):
            root = np.sqrt(weights)
            result, _, rank, _ = np.linalg.lstsq(design * root[:, None], y * root, rcond=None)
            if rank != design.shape[1]:
                raise ValueError('insufficient independent speed and throttle excitation')
            residual = y - design @ result
            scale = max(.015, 1.4826 * np.median(np.abs(residual - np.median(residual))))
            weights = np.minimum(1., 1.5 * scale / np.maximum(np.abs(residual), 1.e-8))
        return result

    model = regress(x)
    if model[3] <= abs(model[4]):
        model = np.r_[regress(x[:, :-1]), 0.]
    if model[3] <= 0.:
        raise ValueError('fitted acceleration does not increase with throttle')
    return model


def read_steps(bag_path):
    topics = {PREFIX + name: key for name, key in (
        ('px4_flight_reference', 'reference'), ('mavros/vfr_hud', 'hud'), ('odom', 'odom'),
        ('mavros/setpoint_raw/attitude', 'command'), ('gazebo_ground_truth', 'truth'),
    )}
    channels = {key: [] for key in topics.values()}
    complete = None
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, time in bag.read_messages(topics=['/rosout', *topics]):
            if topic == '/rosout':
                if msg.msg.startswith('PX4 deceleration test complete'):
                    complete = time.to_sec()
                continue
            key = topics[topic]
            if key == 'reference':
                data = (msg.vector.z,)
            elif key == 'hud':
                data = (msg.airspeed,)
            elif key == 'odom':
                data = (msg.twist.twist.linear.y, msg.twist.twist.angular.z)
            elif key == 'command':
                data = (msg.thrust,)
            else:
                data = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            # Use the sender's simulation time for the bridge's 20 Hz command
            # and state, and the bag's receive time for the measured CAS.
            stamp = time.to_sec() if key == 'hud' else msg.header.stamp.to_sec()
            channels[key].append((stamp, *data))
    if complete is None:
        raise ValueError('deceleration test did not record its completion marker')
    for key, rows in channels.items():
        values = np.asarray(rows, dtype=float)
        if len(values) < 2 or not np.isfinite(values).all():
            raise ValueError(f'incomplete {key} data')
        channels[key] = values[np.unique(values[:, 0], return_index=True)[1]]
    reference = channels['reference']
    edges = np.flatnonzero(np.abs(np.diff(reference[:, 1])) > .5) + 1
    if len(edges) != 3:
        raise ValueError('expected two speed reductions separated by recovery')
    return channels, reference[edges, :], complete


def sample_interval(channels, start, end):
    time = np.arange(start, end, DT)
    if len(time) < 11:
        raise ValueError('speed-change interval is too short')
    for key in ('hud', 'odom', 'command', 'truth'):
        stamps = channels[key][:, 0]
        nearby = stamps[(stamps >= time[0] - .25) & (stamps <= time[-1] + .25)]
        if len(nearby) < 2 or nearby[0] > time[0] or nearby[-1] < time[-1] or np.max(np.diff(nearby)) > .25:
            raise ValueError(f'gap in {key} data during speed change')
    hud, cmd, odom, truth = (channels[key] for key in ('hud', 'command', 'odom', 'truth'))
    throttle = cmd[np.searchsorted(cmd[:, 0], time, side='right') - 1, 1]
    return Samples(time, np.interp(time, hud[:, 0], hud[:, 1]), throttle,
                   np.interp(time, odom[:, 0], odom[:, 1]), np.interp(time, odom[:, 0], odom[:, 2]),
                   np.column_stack([np.interp(time, truth[:, 0], xy) for xy in truth.T[1:]]))


def sustained_target(time, speed, target):
    # Report the first crossing of target + 0.7 m/s that lasts at least 0.5 s.
    start = None
    for i, sample in enumerate(speed):
        if sample > target + .7:
            start = None
        elif start is None:
            start = i
        elif time[i] - time[start] >= .5 - 1.e-9:
            return start
    return None


def measured_step(segment, target):
    reached = sustained_target(segment.time, segment.speed, target)
    if reached is None:
        raise ValueError('lower CAS was not sustained')
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(segment.xy, axis=0), axis=1))]
    elapsed = segment.time - segment.time[0]
    return dict(initial_cas=float(segment.speed[0]), target_cas=target,
                time_to_target_s=float(elapsed[reached]), distance_to_target_m=float(distance[reached]),
                cas_after_2_5s=float(np.interp(2.5, elapsed, segment.speed)),
                distance_after_2_5s_m=float(np.interp(2.5, elapsed, distance)),
                minimum_cas=float(segment.speed.min()),
                minimum_commanded_throttle=float(segment.throttle.min()))


def prediction(segment, target, model, dt=DT):
    """Replay the bridge's speed PI with the recorded flight-path angle."""
    estimate = np.empty(len(segment.speed))
    estimate[0] = segment.speed[0]
    integral = segment.speed_integral[0]
    for i, path in enumerate(segment.path[:-1]):
        speed = estimate[i]
        error = target - speed
        base = THROTTLE_TRIM + SPEED_KP * error
        corrected = float(np.clip(integral + SPEED_KI * error * dt,
                                  THROTTLE_MIN - THROTTLE_TRIM, THROTTLE_MAX - THROTTLE_TRIM))
        request = base + corrected
        throttle = float(np.clip(request, THROTTLE_MIN, THROTTLE_MAX))
        if throttle == request or (throttle == THROTTLE_MIN and error > 0.) or (
                throttle == THROTTLE_MAX and error < 0.):
            integral = corrected
        if model is None:
            acceleration = (throttle - THROTTLE_TRIM) / (2. * SPEED_KP) - GRAVITY * np.sin(path)
        else:
            acceleration = airspeed_rate(speed, throttle, path, model)
        estimate[i + 1] = speed + acceleration * dt
    return estimate


def verification(segment, target, model):
    estimated = prediction(segment, target, model)
    index = sustained_target(segment.time, estimated, target)
    elapsed = segment.time - segment.time[0]
    planning_window = elapsed <= 2.5 + 1.e-9
    return dict(speed_rmse_mps=float(np.sqrt(np.mean((estimated - segment.speed) ** 2))),
                first_2_5s_rmse_mps=float(np.sqrt(np.mean((estimated[planning_window] - segment.speed[planning_window]) ** 2))),
                time_to_target_s=float(elapsed[index]) if index is not None else None)


def load_pair(path, high):
    channels, edges, complete = read_steps(path)
    target = high - 10.
    if not np.allclose(edges[:, 1], [target, high, target]):
        raise ValueError('recorded speed targets do not match the requested pair')
    first, recovery, second = edges[:, 0]
    first_trial = sample_interval(channels, first, recovery)
    holdout = sample_interval(channels, second, complete - .1)
    training = sample_interval(channels, first - 2., second)
    return training, holdout, dict(initial_target=high, lower_target=target, bag=str(path),
                                   first_run=measured_step(first_trial, target),
                                   repeat_run=measured_step(holdout, target))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings', type=Path)
    args = parser.parse_args()
    if not args.recordings.is_dir():
        parser.error(f'recordings directory not found: {args.recordings}')
    training, holdout, summaries, errors = [], [], [], []
    for speed in SPEEDS:
        bags = list((args.recordings / str(speed)).glob('px4_response*.bag'))
        try:
            if len(bags) != 1:
                raise ValueError('expected one completed bag')
            first, repeat, report = load_pair(bags[0], speed)
            training.append(first)
            holdout.append(repeat)
            summaries.append(report)
            actual = report['repeat_run']
            print(f'{speed:2d} → {speed - 10:2d} m/s | repeat reached target in '
                  f'{actual["time_to_target_s"]:.2f} s over {actual["distance_to_target_m"]:.1f} m', flush=True)
        except (ValueError, OSError, rosbag.ROSBagException) as exc:
            errors.append(f'{speed} → {speed - 10} m/s: {exc}')
    coefficient_model = None
    if not errors:
        try:
            coefficient_model = fit_speed_model(training)
            for summary, repeat in zip(summaries, holdout):
                summary['standard'] = verification(repeat, summary['lower_target'], None)
                summary['calibrated'] = verification(repeat, summary['lower_target'], coefficient_model)
                print(f'{summary["initial_target"]} → {summary["lower_target"]:.0f} m/s | '
                      f'first 2.5 s CAS RMSE {summary["standard"]["first_2_5s_rmse_mps"]:.2f} → '
                      f'{summary["calibrated"]["first_2_5s_rmse_mps"]:.2f} m/s', flush=True)
        except (ValueError, np.linalg.LinAlgError) as exc:
            errors.append(str(exc))
    for error in errors:
        print(error, flush=True)
    write_yaml(args.recordings / 'deceleration_report.yaml', dict(
        test_mode='high_speed, nearly level, speed target step', arrival_tolerance_mps=.7,
        arrival_hold_s=.5, measurements=summaries, errors=errors))
    if errors:
        return 1
    write_yaml(args.recordings / 'deceleration_calibration.yaml', dict(
        propulsion='high_speed', airspeed_range_mps=[20., 60.], throttle_range=[THROTTLE_MIN, THROTTLE_MAX],
        speed_center_mps=40., speed_scale_mps=20., gravity_mps2=GRAVITY,
        coefficients={name: float(value) for name, value in zip(TERMS, coefficient_model)}))
    print(f'Deceleration calibration saved at {args.recordings / "deceleration_calibration.yaml"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
