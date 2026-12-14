#!/usr/bin/env python3
"""Replay the 2026-12-13 IMU sessions through the firmware heading filter (src/heading_filter.c).

The C file is compiled into a shared library and stepped with the same inputs the firmware gets,
taken from the recordings:
  - gyro: increments of /gyrodom yaw. /gyrodom is the raw gyro integrated in the firmware at 100 Hz
    (no bias, no scale), so its increments are the full-rate gyro integral between messages;
  - wheels still: no wheel motion on /motor_vel over the step.
The filter never sees ground truth; it is scored afterwards against the poster (spins), tape
(straights), and stillness (static).

Usage: tests/host/heading_filter_replay.py [--data ~/mbot_ros_labs/Competition/imu_cal]
"""
import argparse
import csv
import ctypes as C
import math
import os
import subprocess
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.abspath(os.path.join(HERE, '..', '..'))
SESSIONS = dict(static='20261213_163906_static_all', spin='20261213_165100_spin_all',
                straight='20261213_170908_straight_all', brake='20261213_175431_brake_0.6ms_3ms2')


class Cfg(C.Structure):
    _fields_ = [(n, C.c_float) for n in ('scale_ccw', 'scale_cw', 'arw', 'bias_rw', 'turn_var_per_rad',
                                         'bias_init', 'bias_init_sigma', 'still_time_s', 'still_rate_max')]


class HF(C.Structure):
    _fields_ = [('cfg', Cfg)] + [(n, C.c_float) for n in ('theta', 'bias', 'p_tt', 'p_tb', 'p_bb', 'rate',
                                                          'still_s')] + [('zupt', C.c_int)]


def build_lib():
    out = os.path.join(tempfile.mkdtemp(), 'libheading_filter.so')
    subprocess.check_call(['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-shared', '-fPIC',
                           os.path.join(FW, 'src', 'heading_filter.c'), '-lm', '-o', out])
    lib = C.CDLL(out)
    lib.heading_filter_default_config.restype = Cfg
    lib.heading_filter_init.argtypes = [C.POINTER(HF), C.POINTER(Cfg)]
    lib.heading_filter_step.argtypes = [C.POINTER(HF), C.c_float, C.c_float, C.c_int]
    lib.heading_filter_step.restype = C.c_float
    return lib


def load(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        r = csv.reader(f)
        h = next(r)
        rows = list(r)
    if h == ['t_rx', 'event']:
        return {e: float(t) for t, e in rows}
    a = np.array(rows, dtype=float) if rows else np.zeros((0, len(h)))
    return {k: a[:, i] for i, k in enumerate(h)}


def dedupe(d):
    o = np.argsort(d['stamp'], kind='stable')
    keep = np.r_[True, np.diff(d['stamp'][o]) > 0]
    return {k: v[o[keep]] for k, v in d.items()}


def trial_inputs(tdir):
    """Per /gyrodom interval: raw gyro rate (rad/s), dt (s), wheels-still flag; plus wheel-odom yaw."""
    gd = dedupe(load(os.path.join(tdir, 'gyrodom.csv')))
    mv = load(os.path.join(tdir, 'motor_vel.csv'))
    od = dedupe(load(os.path.join(tdir, 'odom.csv')))
    yaw = np.unwrap(gd['yaw'])
    dt = np.diff(gd['stamp'])
    rate = np.diff(yaw) / dt
    # wheels still over (t_rx[i], t_rx[i+1]]: every /motor_vel sample in the window is exactly 0
    moving_t = mv['t_rx'][(mv['wl'] != 0) | (mv['wr'] != 0)]
    t0, t1 = gd['t_rx'][:-1], gd['t_rx'][1:]
    idx0 = np.searchsorted(moving_t, t0, side='right')
    idx1 = np.searchsorted(moving_t, t1, side='right')
    still = (idx1 == idx0).astype(int)
    odom_yaw = np.unwrap(od['yaw'])
    return dict(rate=rate, dt=dt, still=still, raw_total=yaw[-1] - yaw[0], t=gd['stamp'],
                odom_total=odom_yaw[-1] - odom_yaw[0])


def run_filter(lib, cfg, inp, force_moving_after=None):
    f = HF()
    lib.heading_filter_init(C.byref(f), C.byref(cfg))
    theta = [0.0]
    bias, ptt, nz = [], [], 0
    tacc = 0.0
    for r, dt, st in zip(inp['rate'], inp['dt'], inp['still']):
        tacc += dt
        if force_moving_after is not None and tacc > force_moving_after:
            st = 0
        lib.heading_filter_step(C.byref(f), r, dt, int(st))
        theta.append(f.theta)
        bias.append(f.bias)
        ptt.append(f.p_tt)
        nz += f.zupt
    th = np.unwrap(np.array(theta))
    return dict(total=th[-1] - th[0], theta=th, bias=np.array(bias), p_tt=np.array(ptt), n_zupt=nz)


def ls_scale(truth, est):
    truth, est = np.asarray(truth), np.asarray(est)
    return float(np.sum(truth * est) / np.sum(est * est))


def per_turn(err_deg, truth_deg):
    return err_deg / (abs(truth_deg) / 360.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.expanduser('~/mbot_ros_labs/Competition/imu_cal'))
    a = ap.parse_args()
    lib = build_lib()
    base = lib.heading_filter_default_config()
    unscaled = Cfg.from_buffer_copy(base)
    unscaled.scale_ccw = unscaled.scale_cw = 1.0

    # ---------------- spins ----------------
    sdir = os.path.join(a.data, SESSIONS['spin'])
    rows = list(csv.DictReader(open(os.path.join(sdir, 'trials.csv'))))
    res = []
    for row in rows:
        inp = trial_inputs(os.path.join(sdir, row['trial']))
        dirn = float(row['direction'])
        truth = dirn * 360.0 * float(row['turns']) + float(row['poster_end_deg']) - float(row['poster_start_deg'])
        f1 = run_filter(lib, unscaled, inp)
        fd = run_filter(lib, base, inp)
        res.append(dict(name=row['trial'], dirn=dirn, truth=truth, raw=math.degrees(inp['raw_total']),
                        odom=math.degrees(inp['odom_total']), f_unscaled=math.degrees(f1['total']),
                        f_default=math.degrees(fd['total']), bias=fd['bias'][-1] * 1e3, nz=fd['n_zupt'],
                        sig=math.degrees(math.sqrt(max(fd['p_tt'][-1], 0)))))
    print('SPINS (poster truth +-1-2 deg). Heading change over the whole trial, deg; err/turn = deg per 360 turned')
    print(f'{"trial":<18}{"truth":>8}{"raw":>9}{"odom":>9}{"filt s=1":>10}{"filter":>9}{"err/turn":>9}'
          f'{"1sig":>6}{"bias mrad/s":>12}{"zupts":>6}')
    for r in res:
        print(f'{r["name"]:<18}{r["truth"]:>8.1f}{r["raw"]:>9.2f}{r["odom"]:>9.2f}{r["f_unscaled"]:>10.2f}'
              f'{r["f_default"]:>9.2f}{per_turn(r["f_default"] - r["truth"], r["truth"]) * np.sign(r["truth"]):>+9.2f}'
              f'{r["sig"]:>6.2f}{r["bias"]:>12.3f}{r["nz"]:>6d}')
    truth = np.array([r['truth'] for r in res])
    ccw = truth > 0
    for key, label in (('raw', 'raw gyro (no bias, no scale)'), ('odom', 'wheel odometry'),
                       ('f_unscaled', 'filter, scale 1'), ('f_default', 'filter, default scales')):
        est = np.array([r[key] for r in res])
        e = (est - truth) * np.sign(truth) / (np.abs(truth) / 360)
        print(f'  {label:<30} err/turn mean {e.mean():+.2f}  std {e.std(ddof=1):.2f}  |max| {np.abs(e).max():.2f}')
    est = np.array([r['f_unscaled'] for r in res])
    s_ccw, s_cw = ls_scale(truth[ccw], est[ccw]), ls_scale(truth[~ccw], est[~ccw])
    e_fit = (np.where(ccw, s_ccw, s_cw) * est - truth) * np.sign(truth) / (np.abs(truth) / 360)
    print(f'  scales fitted through the filter: CCW {s_ccw:.5f}  CW {s_cw:.5f}  (in-sample err/turn std '
          f'{e_fit.std(ddof=1):.2f}, |max| {np.abs(e_fit).max():.2f})')
    s_all = ls_scale(truth, est)
    e_one = (s_all * est - truth) * np.sign(truth) / (np.abs(truth) / 360)
    print(f'  one scale for both directions: {s_all:.5f}  (err/turn mean {e_one.mean():+.2f}, by direction '
          f'CCW {e_one[ccw].mean():+.2f}, CW {e_one[~ccw].mean():+.2f})')
    # leave-one-out: fit per-direction scales without trial i, predict trial i
    loo = []
    for i in range(len(res)):
        m = np.arange(len(res)) != i
        sel = m & (ccw == ccw[i])
        s = ls_scale(truth[sel], est[sel])
        loo.append(per_turn((s * est[i] - truth[i]) * np.sign(truth[i]), truth[i]))
    loo = np.array(loo)
    print(f'  leave-one-out per-direction scale: err/turn mean {loo.mean():+.2f}  std {loo.std(ddof=1):.2f}  '
          f'|max| {np.abs(loo).max():.2f}')

    # ---------------- straights ----------------
    print('\nSTRAIGHTS (tape truth, heading +-0.8 deg). Heading change, deg')
    print(f'{"trial":<34}{"truth":>7}{"raw":>8}{"odom":>8}{"filter":>8}{"filt err":>9}{"odom err":>9}')
    for key in ('straight', 'brake'):
        d = os.path.join(a.data, SESSIONS[key])
        for row in csv.DictReader(open(os.path.join(d, 'trials.csv'))):
            inp = trial_inputs(os.path.join(d, row['trial']))
            truth = math.degrees(float(row['truth_th1']) - float(row['truth_th0']))
            fd = run_filter(lib, base, inp)
            fdeg, odeg = math.degrees(fd['total']), math.degrees(inp['odom_total'])
            print(f'{row["trial"]:<34}{truth:>7.2f}{math.degrees(inp["raw_total"]):>8.2f}{odeg:>8.2f}'
                  f'{fdeg:>8.2f}{fdeg - truth:>+9.2f}{odeg - truth:>+9.2f}')

    # ---------------- static ----------------
    d = os.path.join(a.data, SESSIONS['static'], 'static')
    inp = trial_inputs(d)
    T = float(np.sum(inp['dt']))
    fs = run_filter(lib, base, inp)
    print(f'\nSTATIC ({T:.0f} s still). raw gyro heading drift {math.degrees(inp["raw_total"]):+.2f} deg; '
          f'filter {math.degrees(fs["total"]):+.3f} deg ({fs["n_zupt"]} zero-velocity steps of {len(inp["dt"])})')
    print(f'  filter bias at 10 s {fs["bias"][np.searchsorted(np.cumsum(inp["dt"]), 10)] * 1e3:+.3f}, '
          f'end {fs["bias"][-1] * 1e3:+.3f} mrad/s; mean raw rate {np.mean(inp["rate"]) * 1e3:+.3f} mrad/s')
    print('  Bias stability test: learn the bias while still for 10 s, then pretend the robot is moving')
    print('  (no more zero-velocity updates) and compare the heading drift with the filter\'s own 1-sigma:')
    for after in (10.0, 60.0, 150.0):
        fm = run_filter(lib, base, inp, force_moving_after=after)
        tt = np.cumsum(inp['dt'])
        i0 = np.searchsorted(tt, after)
        th = fm['theta'][1:]
        for span in (30.0, 60.0, 120.0):
            i1 = np.searchsorted(tt, after + span)
            if i1 >= len(tt):
                continue
            drift = math.degrees(th[i1] - th[i0])
            sig = math.degrees(math.sqrt(fm['p_tt'][i1]))
            print(f'    learn until {after:5.0f} s, drive {span:4.0f} s: drift {drift:+.3f} deg, filter 1-sigma {sig:.3f} deg')


if __name__ == '__main__':
    main()
