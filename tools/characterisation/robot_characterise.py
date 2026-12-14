#!/usr/bin/env python3
"""Automated per-robot characterisation: one command, no tape, no prompts.

Measures the per-robot constants of the firmware profile (include/config/robots/<robot>.h):
  still     15 s still: gyro bias, IMU alive, and the heading filter's hold (sanity)
  spin      N turns CCW and CW at --spin-rate; truth = lidar scan matching between stationary
            scans before/after -> gyro scale per direction (MBOT_HF_SCALE_*), base radius
            (DIFF_BASE_RADIUS) from the wheel encoders
  topspeed  open-loop duty sweep while spinning in place -> each wheel's top speed per direction
            and its voltage dependence (MBOT_DESAT_W_REF_*, _V_REF, _V_STALL)
  straight  --straight m forward and back at 0.25 m/s; truth = scan matching -> wheel radius
            (DIFF_WHEEL_RADIUS). Needs that much clear floor ahead; --straight 0 skips it.

Needs: the micro-ROS agent and the lidar running (ros2 launch mbot_bringup mbot_bringup.launch.py),
firmware with /motor_pwm and the heading filter (2026-12-13 or later).
Space: a clear circle ~1 m across; plus a lane of --straight + 0.5 m ahead for `straight`.
Scene: static structure 0.5-5 m away in several directions (walls, furniture, boxes); nobody
walking within ~2 m. A featureless corridor or open hall will fail the scan-match quality gates.

  python3 robot_characterise.py                  # everything, ~4 min; results in ~/mbot_characterisation/
  python3 robot_characterise.py --apply          # also write include/config/robots/<host>.h if all gates pass
  python3 robot_characterise.py --only spin,topspeed --straight 0
  python3 robot_characterise.py --analyse ~/mbot_characterisation/<run>   # re-analyse saved data

See characterisation_strategy.md at the repo root.
"""
import argparse
import json
import math
import os
import re
import socket
import sys
import threading
import time
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import scan_match as sm  # noqa: E402

GEAR_RATIO, ENCODER_RES = 78.0, 48.0
TICKS_PER_RAD = GEAR_RATIO * ENCODER_RES / (2 * math.pi)
PHASES = ('still', 'spin', 'topspeed', 'straight')

# gates: a measured value outside these is reported but never applied
GATES = dict(icp_rms=0.02, icp_inliers=0.5, gyro_scale=(0.97, 1.03), base_change=0.05, wheel_change=0.03,
             w_top=(8.0, 25.0), scale_spread=0.002)


# ------------------------------------------------------------------------------------------------
# profile header: read the current values, write a new one
# ------------------------------------------------------------------------------------------------
DEFAULTS = dict(DIFF_WHEEL_RADIUS=0.04172, DIFF_BASE_RADIUS=0.08695, MBOT_HF_SCALE_CCW=1.00409,
                MBOT_HF_SCALE_CW=1.00259, MBOT_DESAT_W_REF_L_POS=15.63, MBOT_DESAT_W_REF_L_NEG=15.63,
                MBOT_DESAT_W_REF_R_POS=14.84, MBOT_DESAT_W_REF_R_NEG=14.84, MBOT_DESAT_V_REF=9.45,
                MBOT_DESAT_V_STALL=1.0, MBOT_DESAT_MARGIN=0.95)


def profile_path(robot):
    return os.path.join(REPO, 'include', 'config', 'robots', f'{robot}.h')


def read_profile(robot):
    vals = dict(DEFAULTS)
    p = profile_path(robot)
    if os.path.exists(p):
        for m in re.finditer(r'#define\s+(\w+)\s+([-+0-9.eE]+)f?', open(p).read()):
            if m.group(1) in vals:
                vals[m.group(1)] = float(m.group(2))
    return vals, os.path.exists(p)


def write_profile(robot, vals, note):
    def f(k, digits):
        s = f'{vals[k]:.{digits}f}'
        return s if k.startswith('DIFF_') else s + 'f'
    txt = f'''/* Robot profile: {robot}. Selected by CMake from the hostname (MBOT_ROBOT).
 * Written by tools/characterisation/robot_characterise.py, {note}.
 * See characterisation_strategy.md. */
#ifndef MBOT_ROBOT_PROFILE_H
#define MBOT_ROBOT_PROFILE_H

/* Odometry radii (m) */
#define DIFF_WHEEL_RADIUS        {f('DIFF_WHEEL_RADIUS', 5)}
#define DIFF_BASE_RADIUS         {f('DIFF_BASE_RADIUS', 5)}

/* Gyro scale per turn direction (multiplies the bias-corrected gyro rate) */
#define MBOT_HF_SCALE_CCW        {f('MBOT_HF_SCALE_CCW', 5)}
#define MBOT_HF_SCALE_CW         {f('MBOT_HF_SCALE_CW', 5)}

/* Wheel top speed (rad/s, wheel frame: left forward +, right forward -) at loaded battery
 * voltage V_REF; w_max(V) = w_ref * (V - V_STALL) / (V_REF - V_STALL) * MARGIN */
#define MBOT_DESAT_W_REF_L_POS   {f('MBOT_DESAT_W_REF_L_POS', 2)}
#define MBOT_DESAT_W_REF_L_NEG   {f('MBOT_DESAT_W_REF_L_NEG', 2)}
#define MBOT_DESAT_W_REF_R_POS   {f('MBOT_DESAT_W_REF_R_POS', 2)}
#define MBOT_DESAT_W_REF_R_NEG   {f('MBOT_DESAT_W_REF_R_NEG', 2)}
#define MBOT_DESAT_V_REF         {f('MBOT_DESAT_V_REF', 2)}
#define MBOT_DESAT_V_STALL       {f('MBOT_DESAT_V_STALL', 2)}
#define MBOT_DESAT_MARGIN        {f('MBOT_DESAT_MARGIN', 2)}

#endif
'''
    os.makedirs(os.path.dirname(profile_path(robot)), exist_ok=True)
    with open(profile_path(robot), 'w') as fh:
        fh.write(txt)
    return txt


# ------------------------------------------------------------------------------------------------
# recording (ROS)
# ------------------------------------------------------------------------------------------------
class Recorder:
    """Subscribes to everything, keeps arrays in memory, drives the robot."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from mbot_interfaces.msg import MotorVelocity, Encoders, BatteryADC, MotorPWM
        from std_srvs.srv import Trigger
        self.Twist, self.MotorPWM, self.Trigger = Twist, MotorPWM, Trigger
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node('robot_characterise')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=100)
        self.lock = threading.Lock()
        self.d = {k: [] for k in ('gyrodom', 'odom', 'enc', 'mv', 'pwm', 'batt', 'scan', 'events')}
        self.scan_meta = None
        n = self.node
        n.create_subscription(Odometry, '/gyrodom', lambda m: self._odo('gyrodom', m), qos)
        n.create_subscription(Odometry, '/odom', lambda m: self._odo('odom', m), qos)
        n.create_subscription(Encoders, '/encoders', self._enc, qos)
        n.create_subscription(MotorVelocity, '/motor_vel', self._mv, qos)
        n.create_subscription(MotorPWM, '/motor_pwm', self._pwm, qos)
        n.create_subscription(BatteryADC, '/battery_adc', self._batt, qos)
        n.create_subscription(LaserScan, '/scan', self._scan, qos)
        self.cmd_pub = n.create_publisher(Twist, '/cmd_vel', 10)
        self.pwm_pub = n.create_publisher(MotorPWM, '/motor_pwm_cmd', 10)
        self.reset_cli = n.create_client(Trigger, '/reset_odometry')
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    @staticmethod
    def now():
        return time.monotonic()

    @staticmethod
    def _yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _odo(self, key, m):
        p = m.pose.pose
        r = (self.now(), p.position.x, p.position.y, self._yaw(p.orientation), m.twist.twist.linear.z)
        with self.lock:
            self.d[key].append(r)

    def _enc(self, m):
        with self.lock:
            self.d['enc'].append((self.now(), m.ticks[0], m.ticks[1]))

    def _mv(self, m):
        with self.lock:
            self.d['mv'].append((self.now(), m.velocity[0], m.velocity[1], m.velocity[2]))

    def _pwm(self, m):
        with self.lock:
            self.d['pwm'].append((self.now(), m.pwm[0], m.pwm[1]))

    def _batt(self, m):
        with self.lock:
            self.d['batt'].append((self.now(), m.volts[3]))

    def _scan(self, m):
        with self.lock:
            if self.scan_meta is None:
                self.scan_meta = dict(angle_min=m.angle_min, angle_increment=m.angle_increment, n=len(m.ranges))
            if len(m.ranges) == self.scan_meta['n']:
                self.d['scan'].append((self.now(), np.asarray(m.ranges, dtype=np.float32)))

    def event(self, name):
        with self.lock:
            self.d['events'].append((self.now(), name))
        print(f'  [{name}]')

    def last(self, key):
        with self.lock:
            return self.d[key][-1] if self.d[key] else None

    def count(self, key):
        with self.lock:
            return len(self.d[key])

    def twist(self, v, w):
        t = self.Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def duty(self, l, r):
        m = self.MotorPWM()
        m.pwm = [float(l), float(r), 0.0]
        self.pwm_pub.publish(m)

    def stop(self, secs=0.3):
        t_end = self.now() + secs
        while self.now() < t_end:
            self.twist(0.0, 0.0)
            time.sleep(0.02)

    def wheels_still(self, secs):
        """True if /motor_vel shows both wheels at 0 for the last `secs`."""
        t0 = self.now() - secs
        with self.lock:
            rs = [r for r in self.d['mv'] if r[0] >= t0]
        return len(rs) > 5 and all(r[1] == 0.0 and r[2] == 0.0 for r in rs)

    def settle(self, secs, timeout=6.0):
        t_end = self.now() + timeout
        while self.now() < t_end:
            self.stop(0.1)
            if self.wheels_still(secs):
                return True
        return False

    def reset_odometry(self):
        if self.reset_cli.wait_for_service(timeout_sec=2.0):
            self.reset_cli.call_async(self.Trigger.Request())
            time.sleep(0.5)

    def shutdown(self):
        for _ in range(10):
            self.twist(0.0, 0.0)
            time.sleep(0.02)
        self.ex.shutdown()
        self.th.join(timeout=2)
        self.node.destroy_node()
        self.rclpy.shutdown()

    def save(self, out):
        with self.lock:
            d = {k: list(v) for k, v in self.d.items()}
        arr = {}
        for k in ('gyrodom', 'odom', 'enc', 'mv', 'pwm', 'batt'):
            arr[k] = np.array(d[k], dtype=float) if d[k] else np.zeros((0, 1))
        arr['scan_t'] = np.array([t for t, _ in d['scan']], dtype=float)
        arr['scan_r'] = np.array([r for _, r in d['scan']], dtype=np.float32) if d['scan'] else np.zeros((0, 1))
        np.savez_compressed(os.path.join(out, 'raw.npz'), **arr)
        with open(os.path.join(out, 'events.json'), 'w') as fh:
            json.dump(dict(events=d['events'], scan_meta=self.scan_meta), fh, indent=1)


def gyro_yaw_now(rec):
    """Unwrapped raw gyro yaw (from /gyrodom) at the latest sample."""
    with rec.lock:
        ys = [r[3] for r in rec.d['gyrodom'][-400:]]
    return float(np.unwrap(ys)[-1]) if ys else 0.0


def capture_still(rec, name, secs):
    if not rec.settle(0.5):
        print('  [warn] wheels did not come to rest')
    rec.event(f'{name}_start')
    t_end = rec.now() + secs
    while rec.now() < t_end:
        rec.stop(0.1)
    rec.event(f'{name}_end')


def do_spin(rec, direction, turns, rate, accel=3.0):
    """Spin `turns` full turns, progress from the raw gyro integral (good to ~1%, the scan match
    measures the rest)."""
    target = 2 * math.pi * turns
    # track the unwrapped gyro yaw incrementally
    with rec.lock:
        n0 = len(rec.d['gyrodom'])
        y_prev = rec.d['gyrodom'][-1][3]
    done, w, t_prev = 0.0, 0.0, rec.now()
    t_limit = rec.now() + target / rate * 2 + 10
    while rec.now() < t_limit:
        with rec.lock:
            new = [r[3] for r in rec.d['gyrodom'][n0:]]
            n0 += len(new)
        for y in new:
            done += abs((y - y_prev + math.pi) % (2 * math.pi) - math.pi)
            y_prev = y
        rem = target - done
        if rem <= 0.01:
            break
        t = rec.now()
        dt, t_prev = t - t_prev, t
        w_cap = min(rate, math.sqrt(2 * accel * 0.8 * rem) + 0.05)   # brake early (latency)
        w = min(w + accel * dt, w_cap)
        rec.twist(0.0, direction * max(w, 0.15))
        time.sleep(0.02)
    rec.stop(0.4)


def do_straight(rec, dist, speed=0.25, accel=0.4):
    """Drive dist (m, signed) using the encoder-based /odom distance."""
    with rec.lock:
        x0, y0 = rec.d['odom'][-1][1], rec.d['odom'][-1][2]
    v, t_prev = 0.0, rec.now()
    t_limit = rec.now() + abs(dist) / speed * 2 + 8
    sgn = 1.0 if dist > 0 else -1.0
    while rec.now() < t_limit:
        o = rec.last('odom')
        s = math.hypot(o[1] - x0, o[2] - y0)
        rem = abs(dist) - s
        if rem <= 0.003:
            break
        t = rec.now()
        dt, t_prev = t - t_prev, t
        v = min(v + accel * dt, speed, math.sqrt(2 * accel * 0.8 * rem) + 0.02)
        rec.twist(sgn * max(v, 0.03), 0.0)
        time.sleep(0.02)
    rec.stop(0.4)


def detect_pwm_signs(rec, duty=0.25, secs=0.8):
    """Raw duty signs (sL, sR) that give positive wheel-frame speed on each wheel (a CW spin)."""
    t0 = rec.now()
    t_end = t0 + secs
    while rec.now() < t_end:
        rec.duty(duty, duty)
        time.sleep(0.02)
    with rec.lock:
        rs = [r for r in rec.d['mv'] if r[0] > t0 + 0.4]
    for _ in range(25):
        rec.duty(0.0, 0.0)
        time.sleep(0.02)
    if not rs:
        raise RuntimeError('no /motor_vel during the PWM sign test')
    wl, wr = np.median([r[1] for r in rs]), np.median([r[2] for r in rs])
    if abs(wl) < 0.5 or abs(wr) < 0.5:
        raise RuntimeError(f'wheels barely moved at duty {duty} (wl {wl:.2f}, wr {wr:.2f} rad/s)')
    return (1.0 if wl > 0 else -1.0), (1.0 if wr > 0 else -1.0)


def do_duty_sweep(rec, signs, direction, duties, hold=1.2, name='cw'):
    """direction +1: both wheels positive in wheel frame (CW spin); -1: both negative (CCW)."""
    sl, sr = signs
    for d in duties:
        rec.event(f'duty_{name}_{d:.2f}_start')
        t_end = rec.now() + hold
        while rec.now() < t_end:
            rec.duty(direction * sl * d, direction * sr * d)
            time.sleep(0.02)
        rec.event(f'duty_{name}_{d:.2f}_end')
    for k in range(15):                     # ramp down (the firmware low-pass smooths it further)
        f = duties[-1] * (1 - (k + 1) / 15)
        rec.duty(direction * sl * f, direction * sr * f)
        time.sleep(0.04)
    for _ in range(40):
        rec.duty(0.0, 0.0)
        time.sleep(0.02)


def record(args, out):
    rec = Recorder()
    try:
        print('waiting for topics ...')
        need = ['gyrodom', 'odom', 'enc', 'mv', 'batt'] + (['scan'] if {'spin', 'straight'} & args.only else [])
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8 and any(rec.count(k) == 0 for k in need):
            time.sleep(0.1)
        missing = [k for k in need if rec.count(k) == 0]
        if missing:
            raise SystemExit(f'no data on {missing}. Is the agent running? For scan: '
                             'ros2 launch mbot_bringup mbot_bringup.launch.py')
        if rec.count('pwm') == 0 and 'topspeed' in args.only:
            print('  [warn] no /motor_pwm: firmware older than 2026-12-13? continuing')
        vb = rec.last('batt')[1]
        print(f'battery {vb:.2f} V' + ('  [warn] below 9.6 V: top speeds will read low' if vb < 9.6 else ''))
        rec.reset_odometry()

        if 'still' in args.only:
            print(f'still {args.still_time:.0f} s')
            capture_still(rec, 'still', args.still_time)

        if 'spin' in args.only:
            for rep in range(args.repeats):
                for dirn, name in ((1, 'ccw'), (-1, 'cw')):
                    tag = f'spin_{name}_{rep}'
                    print(f'{tag}: {args.turns} turns at {args.spin_rate} rad/s')
                    capture_still(rec, f'{tag}_before', args.cloud_time)
                    rec.event(f'{tag}_move_start')
                    do_spin(rec, dirn, args.turns, args.spin_rate)
                    rec.event(f'{tag}_move_end')
                    capture_still(rec, f'{tag}_after', args.cloud_time)

        if 'topspeed' in args.only:
            print(f'top speed: open-loop duty sweep spinning in place, up to duty {args.max_duty}')
            capture_still(rec, 'pre_sweep', 1.0)
            signs = detect_pwm_signs(rec)
            print(f'  raw duty signs for positive wheel-frame speed: L {signs[0]:+.0f}, R {signs[1]:+.0f}')
            duties = [d for d in (0.3, 0.45, 0.6, 0.75, 0.9, 1.0) if d <= args.max_duty + 1e-9]
            for dirn, name in ((1, 'cw'), (-1, 'ccw')):
                capture_still(rec, f'pre_{name}', 1.0)
                do_duty_sweep(rec, signs, dirn, duties, name=name)
            with open(os.path.join(out, 'pwm_signs.json'), 'w') as fh:
                json.dump(dict(sl=signs[0], sr=signs[1]), fh)
            rec.settle(1.0)
            rec.reset_odometry()             # the gyro clips above 250 deg/s: the heading is junk now

        if 'straight' in args.only and args.straight > 0:
            print(f'straight: {args.straight} m forward and back')
            capture_still(rec, 'straight_0', args.cloud_time)
            rec.event('straight_fwd_start')
            do_straight(rec, args.straight)
            rec.event('straight_fwd_end')
            capture_still(rec, 'straight_1', args.cloud_time)
            rec.event('straight_back_start')
            do_straight(rec, -args.straight)
            rec.event('straight_back_end')
            capture_still(rec, 'straight_2', args.cloud_time)
    except KeyboardInterrupt:
        print('stopped by user: saving what was recorded')
    finally:
        rec.save(out)
        rec.shutdown()


# ------------------------------------------------------------------------------------------------
# analysis (from the saved files only)
# ------------------------------------------------------------------------------------------------
class Scan:
    __slots__ = ('ranges', 'angle_min', 'angle_increment')

    def __init__(self, r, meta):
        self.ranges, self.angle_min, self.angle_increment = r, meta['angle_min'], meta['angle_increment']


def load_run(run):
    z = np.load(os.path.join(run, 'raw.npz'))
    ev = json.load(open(os.path.join(run, 'events.json')))
    data = {k: z[k] for k in z.files}
    events = {name: t for t, name in ev['events']}
    signs = None
    sp = os.path.join(run, 'pwm_signs.json')
    if os.path.exists(sp):
        signs = json.load(open(sp))
    meta = json.load(open(os.path.join(run, 'meta.json'))) if os.path.exists(os.path.join(run, 'meta.json')) else {}
    return data, events, ev['scan_meta'], signs, meta


def cloud(data, meta, t0, t1, skip=0.3):
    sel = (data['scan_t'] >= t0 + skip) & (data['scan_t'] <= t1)
    scans = [Scan(r, meta) for r in data['scan_r'][sel]]
    return sm.merge_scans(scans), len(scans)


def interp_unwrapped(arr, col, t):
    tt = arr[:, 0]
    y = np.unwrap(arr[:, col])
    return float(np.interp(t, tt, y))


def gyro_bias(data, events, prefixes):
    """Raw gyro bias (rad/s) from the /gyrodom yaw slope over still windows."""
    g = data['gyrodom']
    rates = []
    for p in prefixes:
        a, b = events.get(f'{p}_start'), events.get(f'{p}_end')
        if a is None or b is None:
            continue
        m = (g[:, 0] >= a) & (g[:, 0] <= b)
        if m.sum() >= 5:
            t = g[m, 0]
            y = np.unwrap(g[m, 3])
            rates.append(np.polyfit(t - t[0], y, 1)[0])
    return float(np.mean(rates)) if rates else 0.0, rates


def encoder_polarity(data):
    """Sign mapping ticks -> wheel-frame angle, from the correlation with /motor_vel."""
    e, mv = data['enc'], data['mv']
    if len(e) < 10 or len(mv) < 10:
        return 1.0, 1.0
    t = e[:, 0]
    pol = []
    for col_e, col_v in ((1, 1), (2, 2)):
        rate = np.gradient(e[:, col_e], t)
        v = np.interp(t, mv[:, 0], mv[:, col_v])
        c = float(np.sum(rate * v))
        pol.append(1.0 if c >= 0 else -1.0)
    return pol[0], pol[1]


def wheel_angles(data, pol, t):
    """Wheel-frame angles (rad) of L and R at time t from the cumulative encoder ticks."""
    e = data['enc']
    return (pol[0] * float(np.interp(t, e[:, 0], e[:, 1])) / TICKS_PER_RAD,
            pol[1] * float(np.interp(t, e[:, 0], e[:, 2])) / TICKS_PER_RAD)


def icp_ok(res):
    return res.converged and res.rms < GATES['icp_rms'] and res.inlier_frac > GATES['icp_inliers']


def analyse_spins(data, events, meta, prof, rep_out):
    out = []
    pol = encoder_polarity(data)
    r_w, B = prof['DIFF_WHEEL_RADIUS'], prof['DIFF_BASE_RADIUS']
    tags = sorted({k[:-len('_move_start')] for k in events if k.startswith('spin_') and k.endswith('_move_start')})
    for tag in tags:
        b0, b1 = events.get(f'{tag}_before_start'), events.get(f'{tag}_before_end')
        a0, a1 = events.get(f'{tag}_after_start'), events.get(f'{tag}_after_end')
        if None in (b0, b1, a0, a1):
            continue
        c_before, n0 = cloud(data, meta, b0, b1)
        c_after, n1 = cloud(data, meta, a0, a1)
        tb, ta = 0.5 * (b0 + b1), 0.5 * (a0 + a1)
        bias, _ = gyro_bias(data, events, [f'{tag}_before', f'{tag}_after'])
        g_raw = interp_unwrapped(data['gyrodom'], 3, ta) - interp_unwrapped(data['gyrodom'], 3, tb)
        g = g_raw - bias * (ta - tb)
        o = interp_unwrapped(data['odom'], 3, ta) - interp_unwrapped(data['odom'], 3, tb)
        lb, rb = wheel_angles(data, pol, tb)
        la, ra = wheel_angles(data, pol, ta)
        wheel_yaw = r_w * (-(la - lb) - (ra - rb)) / (2 * B)
        pred = (g + math.pi) % (2 * math.pi) - math.pi
        res = sm.match(c_after, c_before, init=(0.0, 0.0, pred), search_deg=25)
        delta = (res.dth + math.pi) % (2 * math.pi) - math.pi
        truth = delta + 2 * math.pi * round((g - delta) / (2 * math.pi))
        row = dict(tag=tag, dir='ccw' if truth > 0 else 'cw', truth_deg=math.degrees(truth),
                   gyro_deg=math.degrees(g), gyro_raw_deg=math.degrees(g_raw), odom_deg=math.degrees(o),
                   wheel_deg=math.degrees(wheel_yaw), bias_mrad_s=bias * 1e3, icp_rms_cm=res.rms * 100,
                   icp_inliers=res.inlier_frac, icp_converged=res.converged, scans=(n0, n1),
                   icp_ok=icp_ok(res), drift_cm=100 * math.hypot(res.dx, res.dy))
        row['gyro_scale'] = truth / g if abs(g) > 1 else float('nan')
        row['wheel_ratio'] = wheel_yaw / truth if abs(truth) > 1 else float('nan')
        row['odom_err_deg_per_turn'] = (math.degrees(o - truth)) / (abs(truth) / (2 * math.pi))
        out.append(row)
        rep_out.append(f'  {tag:<12} truth {row["truth_deg"]:+9.2f}  gyro {row["gyro_deg"]:+9.2f}  '
                       f'/odom {row["odom_deg"]:+9.2f}  wheels {row["wheel_deg"]:+9.2f} deg | scale {row["gyro_scale"]:.5f} '
                       f'| icp rms {row["icp_rms_cm"]:.2f} cm, inliers {row["icp_inliers"]:.2f}, '
                       f'drift {row["drift_cm"]:.1f} cm{"" if row["icp_ok"] else "  ** ICP REJECTED **"}')
    return out


def analyse_topspeed(data, events, signs):
    """Steady wheel speed against duty x loaded voltage, per wheel and direction."""
    mv, bt = data['mv'], data['batt']
    res = {}
    for name in ('cw', 'ccw'):
        steps = sorted({float(k.split('_')[2]) for k in events if k.startswith(f'duty_{name}_') and k.endswith('_start')})
        rows = []
        for d in steps:
            a, b = events.get(f'duty_{name}_{d:.2f}_start'), events.get(f'duty_{name}_{d:.2f}_end')
            if a is None or b is None:
                continue
            m = (mv[:, 0] >= b - 0.5) & (mv[:, 0] <= b)
            mb = (bt[:, 0] >= a) & (bt[:, 0] <= b)
            if m.sum() < 5:
                continue
            v = float(np.median(bt[mb, 1])) if mb.any() else float('nan')
            rows.append((d, v, float(np.median(mv[m, 1])), float(np.median(mv[m, 2]))))
        res[name] = rows
    # cw: both wheel-frame speeds positive; ccw: both negative
    out = {}
    for wheel, col in (('L', 2), ('R', 3)):
        for name, key in (('cw', 'POS'), ('ccw', 'NEG')):
            rows = res.get(name, [])
            if len(rows) < 3:
                continue
            u = np.array([d * v for d, v, *_ in rows])
            w = np.abs(np.array([r[col] for r in rows]))
            K, c = np.polyfit(u, w, 1)
            v0 = -c / K if K > 0 else float('nan')
            top = rows[-1]
            fit_rms = float(np.sqrt(np.mean((K * u + c - w) ** 2)))
            out[f'{wheel}_{key}'] = dict(w_top=float(abs(top[col])), duty_top=top[0], v_loaded=top[1],
                                         K=float(K), v_stall=float(v0), fit_rms=fit_rms,
                                         table=[(r[0], r[1], abs(r[col])) for r in rows])
    return out


def analyse_straight(data, events, meta, prof):
    pol = encoder_polarity(data)
    r_w = prof['DIFF_WHEEL_RADIUS']
    out = []
    for i, (p, q) in enumerate((('straight_0', 'straight_1'), ('straight_1', 'straight_2'))):
        a0, a1, b0, b1 = (events.get(f'{p}_start'), events.get(f'{p}_end'),
                          events.get(f'{q}_start'), events.get(f'{q}_end'))
        if None in (a0, a1, b0, b1):
            continue
        ca, _ = cloud(data, meta, a0, a1)
        cb, _ = cloud(data, meta, b0, b1)
        ta, tb = 0.5 * (a0 + a1), 0.5 * (b0 + b1)
        la, ra = wheel_angles(data, pol, ta)
        lb, rb = wheel_angles(data, pol, tb)
        enc = r_w * ((lb - la) - (rb - ra)) / 2.0          # signed forward distance
        best = None
        for sgn in (1.0, -1.0):                             # lidar axis direction unknown: try both
            res = sm.match(cb, ca, init=(sgn * enc, 0.0, 0.0))
            if best is None or (res.converged and res.rms < best.rms):
                best = res
        truth = math.hypot(best.dx, best.dy)
        out.append(dict(leg='forward' if i == 0 else 'backward', enc_m=enc, truth_m=truth,
                        ratio=truth / abs(enc) if abs(enc) > 0.05 else float('nan'),
                        heading_deg=math.degrees(best.dth), icp_rms_cm=best.rms * 100,
                        icp_inliers=best.inlier_frac, icp_ok=icp_ok(best)))
    return out


def analyse(run, robot, apply):
    data, events, meta, signs, run_meta = load_run(run)
    prof, had_profile = read_profile(robot)
    new = dict(prof)
    applied, rep = [], []
    rep.append(f'Robot characterisation {os.path.basename(run)}  robot {robot}  '
               f'(profile {"found" if had_profile else "missing: defaults"})')
    if len(data['batt']):
        rep.append(f'battery {data["batt"][:, 1].min():.2f}-{data["batt"][:, 1].max():.2f} V')
    summary = dict(robot=robot, run=run, current=prof)

    # still
    if 'still_start' in events:
        b, _ = gyro_bias(data, events, ['still'])
        o = data['odom']
        m = (o[:, 0] >= events['still_start']) & (o[:, 0] <= events['still_end'])
        hold = math.degrees(np.ptp(np.unwrap(o[m, 3]))) if m.sum() > 2 else float('nan')
        rep.append(f'\nSTILL: gyro bias {b * 1e3:+.3f} mrad/s; /odom heading moved {hold:.4f} deg while still')
        summary['still'] = dict(bias_mrad_s=b * 1e3, odom_hold_deg=hold)

    # spins
    if any(k.startswith('spin_') for k in events):
        rep.append('\nSPINS (truth: scan match between stationary clouds)')
        rows = analyse_spins(data, events, meta, prof, rep)
        good = [r for r in rows if r['icp_ok']]
        summary['spins'] = rows
        for dname, key in (('ccw', 'MBOT_HF_SCALE_CCW'), ('cw', 'MBOT_HF_SCALE_CW')):
            s = [r['gyro_scale'] for r in good if r['dir'] == dname]
            if not s:
                rep.append(f'  {dname}: no accepted spins')
                continue
            sc, spread = float(np.mean(s)), float(np.ptp(s)) if len(s) > 1 else 0.0
            ok = GATES['gyro_scale'][0] < sc < GATES['gyro_scale'][1] and spread < GATES['scale_spread']
            rep.append(f'  gyro scale {dname.upper()}: {sc:.5f} (n {len(s)}, spread {spread:.5f}; current {prof[key]:.5f})'
                       + ('' if ok else '  ** outside gates, not applied **'))
            if ok:
                new[key] = sc
                applied.append(key)
        wr = [r['wheel_ratio'] for r in good]
        if wr:
            Bn = prof['DIFF_BASE_RADIUS'] * float(np.mean(wr))
            ok = abs(Bn / prof['DIFF_BASE_RADIUS'] - 1) < GATES['base_change']
            rep.append(f'  wheel yaw / truth {np.mean(wr):.5f} (CCW {np.mean([r["wheel_ratio"] for r in good if r["dir"] == "ccw"] or [np.nan]):.5f}, '
                       f'CW {np.mean([r["wheel_ratio"] for r in good if r["dir"] == "cw"] or [np.nan]):.5f}) '
                       f'-> DIFF_BASE_RADIUS {Bn:.5f} (current {prof["DIFF_BASE_RADIUS"]:.5f})'
                       + ('' if ok else '  ** change > 5%, not applied **'))
            if ok:
                new['DIFF_BASE_RADIUS'] = Bn
                applied.append('DIFF_BASE_RADIUS')
        e = [r['odom_err_deg_per_turn'] for r in good]
        if e:
            rep.append(f'  current firmware /odom heading error: {np.mean(e):+.2f} +- {np.std(e):.2f} deg/turn '
                       '(after flashing the new profile this should be ~0)')

    # top speed
    if any(k.startswith('duty_') for k in events):
        ts = analyse_topspeed(data, events, signs)
        summary['topspeed'] = ts
        rep.append('\nTOP SPEED (open-loop duty sweep, spinning in place)')
        for k, v in ts.items():
            rep.append(f'  {k}: {v["w_top"]:.2f} rad/s ({v["w_top"] * prof["DIFF_WHEEL_RADIUS"]:.3f} m/s) at duty {v["duty_top"]:.2f}, '
                       f'{v["v_loaded"]:.2f} V loaded; fit w = {v["K"]:.3f} (d*V - {v["v_stall"]:.2f}), rms {v["fit_rms"]:.2f} rad/s')
        full = [v for v in ts.values() if v['duty_top'] >= 0.999]
        if len(full) == 4 and all(GATES['w_top'][0] < v['w_top'] < GATES['w_top'][1] for v in full):
            vref = float(np.mean([v['v_loaded'] for v in full]))
            vst = float(np.median([v['v_stall'] for v in full]))
            if not (0.0 <= vst < 0.5 * vref):
                rep.append(f'  v_stall {vst:.2f} V implausible: keeping {prof["MBOT_DESAT_V_STALL"]}')
                vst = prof['MBOT_DESAT_V_STALL']
            for k, v in ts.items():
                # express at the common v_ref with the fitted voltage model
                key = f'MBOT_DESAT_W_REF_{k}'
                new[key] = v['w_top'] * (vref - vst) / (v['v_loaded'] - vst)
                applied.append(key)
            new['MBOT_DESAT_V_REF'], new['MBOT_DESAT_V_STALL'] = vref, vst
            applied += ['MBOT_DESAT_V_REF', 'MBOT_DESAT_V_STALL']
            rep.append(f'  -> profile: V_REF {vref:.2f} V, V_STALL {vst:.2f} V, w_ref L+ {new["MBOT_DESAT_W_REF_L_POS"]:.2f} '
                       f'L- {new["MBOT_DESAT_W_REF_L_NEG"]:.2f} R+ {new["MBOT_DESAT_W_REF_R_POS"]:.2f} R- {new["MBOT_DESAT_W_REF_R_NEG"]:.2f} rad/s')
            rep.append('     (spinning loads the wheels slightly differently from driving straight; '
                       'the 0.95 margin covers a few %)')
        else:
            rep.append('  not applied: needs duty 1.0 in both directions with plausible speeds')

    # straight
    if 'straight_0_start' in events:
        rows = analyse_straight(data, events, meta, prof)
        summary['straight'] = rows
        rep.append('\nSTRAIGHT (truth: scan match)')
        for r in rows:
            rep.append(f'  {r["leg"]:<8} encoders {r["enc_m"]:+.4f} m, scan match {r["truth_m"]:.4f} m, ratio {r["ratio"]:.5f}, '
                       f'heading change {r["heading_deg"]:+.2f} deg, icp rms {r["icp_rms_cm"]:.2f} cm'
                       + ('' if r['icp_ok'] else '  ** ICP REJECTED **'))
        ok = [r['ratio'] for r in rows if r['icp_ok'] and np.isfinite(r['ratio'])]
        if ok:
            rn = prof['DIFF_WHEEL_RADIUS'] * float(np.mean(ok))
            good = abs(rn / prof['DIFF_WHEEL_RADIUS'] - 1) < GATES['wheel_change']
            rep.append(f'  -> DIFF_WHEEL_RADIUS {rn:.5f} (current {prof["DIFF_WHEEL_RADIUS"]:.5f})'
                       + ('' if good else '  ** change > 3%, not applied **'))
            if good:
                new['DIFF_WHEEL_RADIUS'] = rn
                applied.append('DIFF_WHEEL_RADIUS')

    # base radius uses the old wheel radius: if both changed, B scales with r too (wheel yaw ~ r/B)
    if 'DIFF_WHEEL_RADIUS' in applied and 'DIFF_BASE_RADIUS' in applied:
        new['DIFF_BASE_RADIUS'] *= new['DIFF_WHEEL_RADIUS'] / prof['DIFF_WHEEL_RADIUS']

    summary['new'] = new
    summary['applied'] = applied
    rep.append('\nPROFILE CHANGES')
    for k in DEFAULTS:
        if abs(new[k] - prof[k]) > 1e-9:
            rep.append(f'  {k:<24} {prof[k]:.5f} -> {new[k]:.5f}  ({100 * (new[k] / prof[k] - 1):+.2f}%)')
    if not applied:
        rep.append('  none')
    if apply and applied:
        write_profile(robot, new, f'run {os.path.basename(run)}')
        rep.append(f'\nWROTE {profile_path(robot)}. Next: rebuild and flash, then verify:')
        rep.append('  cd ~/mbot_firmware_ros/build && cmake .. && make -j4 mbot_classic_ros')
        rep.append('  sudo mbot-upload-firmware flash ~/mbot_firmware_ros/build/mbot_classic_ros.uf2')
        rep.append('  python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py --dist 0 --still 30')
        rep.append('  python3 ~/mbot_firmware_ros/tools/characterisation/robot_characterise.py --only spin --straight 0  '
                   '# /odom error should now be ~0 deg/turn')
    elif applied:
        rep.append('\n(dry run: add --apply to write the profile)')
    txt = '\n'.join(rep)
    print(txt)
    with open(os.path.join(run, 'report.txt'), 'w') as fh:
        fh.write(txt + '\n')
    with open(os.path.join(run, 'summary.json'), 'w') as fh:
        json.dump(summary, fh, indent=1, default=float)
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', default=','.join(PHASES), help=f'comma list of {PHASES}')
    ap.add_argument('--turns', type=int, default=5)
    ap.add_argument('--spin-rate', type=float, default=1.5, help='rad/s')
    ap.add_argument('--repeats', type=int, default=1, help='spin pairs (CCW + CW)')
    ap.add_argument('--max-duty', type=float, default=1.0, help='top of the open-loop sweep')
    ap.add_argument('--straight', type=float, default=1.0, help='m each way; 0 skips')
    ap.add_argument('--still-time', type=float, default=15.0)
    ap.add_argument('--cloud-time', type=float, default=2.0, help='s of stationary scans per cloud')
    ap.add_argument('--robot', default=socket.gethostname(), help='profile name (default: hostname)')
    ap.add_argument('--out', default=os.path.expanduser('~/mbot_characterisation'))
    ap.add_argument('--apply', action='store_true', help='write include/config/robots/<robot>.h if gates pass')
    ap.add_argument('--analyse', metavar='RUN_DIR', help='only re-analyse a saved run')
    a = ap.parse_args()
    a.only = set(x.strip() for x in a.only.split(',') if x.strip())
    if a.analyse:
        analyse(a.analyse, a.robot, a.apply)
        return
    if a.straight > 3.0 or a.spin_rate > 4.0 or a.max_duty > 1.0:
        raise SystemExit('refusing: --straight > 3 m, --spin-rate > 4 rad/s or --max-duty > 1 (typo?)')
    run = os.path.join(a.out, f'{a.robot}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(run, exist_ok=True)
    with open(os.path.join(run, 'meta.json'), 'w') as fh:
        json.dump(dict(args={k: (sorted(v) if isinstance(v, set) else v) for k, v in vars(a).items()},
                       started=datetime.now().isoformat()), fh, indent=1)
    print(f'run folder {run}\nThe robot will spin in place and (unless --straight 0) drive {a.straight} m '
          'forward and back. Starting in 5 s (Ctrl-C to abort) ...')
    time.sleep(5)
    record(a, run)
    analyse(run, a.robot, a.apply)


if __name__ == '__main__':
    main()
