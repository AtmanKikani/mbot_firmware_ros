#!/usr/bin/env python3
"""Non-interactive robot check of the heading filter + wheel desaturation firmware (2026-12-13).

  1. still --still s: the heading filter learns the gyro bias; /odom yaw must not drift.
  2. one straight of --dist m at --v m/s with accel/decel ramps (distance from /odom), wz = 0.
     With desaturation, a command above the top speed is slowed to it and the robot still goes
     straight (before: veered right 10-18 deg/s at 0.8 m/s).
  3. still again, then a summary. --dist 0 does only the still check.

Needs ~dist + 1 m of clear straight floor ahead. Ctrl-C stops (the firmware brakes when /cmd_vel
stops). Data is saved to ~/mbot_ros_labs/Competition/fw_checks/<time>/ as CSV.

  python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py            # 0.8 m/s, 2 m
  python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py --dist 0 --still 60
"""
import argparse
import csv
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from mbot_interfaces.msg import MotorVelocity, BatteryADC
try:
    from mbot_interfaces.msg import MotorPWM
except ImportError:
    MotorPWM = None

R_WHEEL = 0.04172


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__('fw_drive_check')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50)
        self.lock = threading.Lock()
        self.rows = {k: [] for k in ('odom', 'gyrodom', 'motor_vel', 'motor_pwm', 'battery', 'cmd')}
        self.odom = None
        self.phase = 'init'
        self.create_subscription(Odometry, '/odom', self.cb_odom, qos)
        self.create_subscription(Odometry, '/gyrodom', self.cb_gyrodom, qos)
        self.create_subscription(MotorVelocity, '/motor_vel', self.cb_mv, qos)
        self.create_subscription(BatteryADC, '/battery_adc', self.cb_batt, qos)
        if MotorPWM is not None:
            self.create_subscription(MotorPWM, '/motor_pwm', self.cb_pwm, qos)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def now(self):
        return time.monotonic()

    def cb_odom(self, m):
        p = m.pose.pose
        r = (self.now(), self.phase, p.position.x, p.position.y, yaw_of(p.orientation),
             m.twist.twist.linear.x, m.twist.twist.angular.z)
        with self.lock:
            self.odom = r
            self.rows['odom'].append(r)

    def cb_gyrodom(self, m):
        with self.lock:
            self.rows['gyrodom'].append((self.now(), self.phase, yaw_of(m.pose.pose.orientation),
                                         m.twist.twist.linear.z))   # linear.z = filter gyro bias

    def cb_mv(self, m):
        with self.lock:
            self.rows['motor_vel'].append((self.now(), self.phase, m.velocity[0], m.velocity[1], m.velocity[2]))

    def cb_pwm(self, m):
        with self.lock:
            self.rows['motor_pwm'].append((self.now(), self.phase, m.pwm[0], m.pwm[1]))

    def cb_batt(self, m):
        with self.lock:
            self.rows['battery'].append((self.now(), self.phase, m.volts[3]))

    def send(self, v):
        t = Twist()
        t.linear.x = float(v)
        self.pub.publish(t)
        with self.lock:
            self.rows['cmd'].append((self.now(), self.phase, v))


HEAD = dict(odom='t,phase,x,y,yaw,vx,wz', gyrodom='t,phase,yaw,bias', motor_vel='t,phase,wl,wr,desat_k',
            motor_pwm='t,phase,pwm_l,pwm_r', battery='t,phase,volts', cmd='t,phase,v')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--v', type=float, default=0.8, help='commanded top speed, m/s')
    ap.add_argument('--dist', type=float, default=2.0, help='m (0 = still check only)')
    ap.add_argument('--accel', type=float, default=1.0, help='m/s^2')
    ap.add_argument('--decel', type=float, default=1.0, help='m/s^2')
    ap.add_argument('--still', type=float, default=5.0, help='still time before and after, s')
    ap.add_argument('--out', default=os.path.expanduser('~/mbot_ros_labs/Competition/fw_checks'))
    a = ap.parse_args()
    if a.v > 1.0 or a.dist > 4.0:
        raise SystemExit('refusing: --v above 1 m/s or --dist above 4 m (unit typo?)')

    rclpy.init()
    n = Check()
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    t0 = time.monotonic()
    while n.odom is None and time.monotonic() - t0 < 5:
        time.sleep(0.05)
    if n.odom is None:
        raise SystemExit('no /odom: is the micro-ROS agent running?')
    if MotorPWM is None or not n.rows['motor_pwm']:
        print('[note] no /motor_pwm yet (old firmware or not received); continuing')

    try:
        n.phase = 'still_pre'
        print(f'still {a.still:.0f} s ...')
        time.sleep(a.still)
        if a.dist > 0:
            n.phase = 'drive'
            with n.lock:
                x0, y0, th0 = n.odom[2], n.odom[3], n.odom[4]
            print(f'driving {a.dist} m at {a.v} m/s ...')
            t_start = time.monotonic()
            while True:
                with n.lock:
                    x, y = n.odom[2], n.odom[3]
                s = math.cos(th0) * (x - x0) + math.sin(th0) * (y - y0)
                rem = a.dist - s
                if rem <= 0.002 or time.monotonic() - t_start > 4 * a.dist / max(a.v, 0.1) + 5:
                    break
                v = min(a.v, math.sqrt(2 * a.accel * max(s, 0.0)) + 0.05, math.sqrt(2 * a.decel * rem))
                n.send(max(v, 0.03))
                time.sleep(0.02)
            for _ in range(10):
                n.send(0.0)
                time.sleep(0.02)
        n.phase = 'still_post'
        time.sleep(a.still)
    except KeyboardInterrupt:
        print('stopped by user')
        for _ in range(5):
            n.send(0.0)
            time.sleep(0.02)
    n.phase = 'done'
    time.sleep(0.2)

    out = os.path.join(a.out, datetime.now().strftime('%Y%m%d_%H%M%S') + f'_v{a.v:g}_d{a.dist:g}')
    os.makedirs(out, exist_ok=True)
    with n.lock:
        rows = {k: list(v) for k, v in n.rows.items()}
    for k, rs in rows.items():
        with open(os.path.join(out, f'{k}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(HEAD[k].split(','))
            w.writerows([(r[0] - t0,) + tuple(r[1:]) for r in rs])

    def sel(k, ph):
        return [r for r in rows[k] if r[1] == ph]

    def unwrap_delta(rs, i):
        tot = 0.0
        for p, q in zip(rs, rs[1:]):
            d = q[i] - p[i]
            tot += (d + math.pi) % (2 * math.pi) - math.pi
        return tot

    print(f'\nSUMMARY (saved to {out})')
    for ph in ('still_pre', 'drive', 'still_post'):
        od, gd = sel('odom', ph), sel('gyrodom', ph)
        if len(od) < 2:
            continue
        dur = od[-1][0] - od[0][0]
        line = (f'  {ph:<10} {dur:5.1f} s: /odom yaw change {math.degrees(unwrap_delta(od, 4)):+7.3f} deg, '
                f'raw /gyrodom {math.degrees(unwrap_delta(gd, 2)):+7.3f} deg')
        if gd:
            line += f', bias {gd[-1][3] * 1e3:+.3f} mrad/s'
        print(line)
    dr = sel('odom', 'drive') + sel('odom', 'still_post')
    if len(sel('odom', 'drive')) > 2:
        x0, y0, th0 = dr[0][2], dr[0][3], dr[0][4]
        x1, y1 = dr[-1][2], dr[-1][3]
        al = math.cos(th0) * (x1 - x0) + math.sin(th0) * (y1 - y0)
        lat = -math.sin(th0) * (x1 - x0) + math.cos(th0) * (y1 - y0)
        mv = sel('motor_vel', 'drive')
        vmax = max((0.5 * R_WHEEL * (r[2] - r[3]) for r in mv), default=float('nan'))
        kmin = min((r[4] for r in mv), default=float('nan'))
        pw = sel('motor_pwm', 'drive')
        pmax = max((max(abs(r[2]), abs(r[3])) for r in pw), default=float('nan'))
        bt = [r[2] for r in sel('battery', 'drive')]
        wz = [abs(r[6]) for r in sel('odom', 'drive')]
        print(f'  drive: along {al:.3f} m, lateral {lat * 100:+.1f} cm (odometry), peak speed {vmax:.3f} m/s, '
              f'min desat k {kmin:.3f}, max |pwm| {pmax:.3f}')
        print(f'         max |yaw rate| {math.degrees(max(wz, default=0)):.1f} deg/s, battery '
              f'{min(bt, default=float("nan")):.2f}-{max(bt, default=float("nan")):.2f} V')
        print('  expect: k < 1 when --v is above the top speed (~0.59 m/s at 9.45 V loaded), lateral within a few cm,\n'
              '          yaw rate a few deg/s at most (it was 10-18 deg/s before), /odom yaw flat while still.')
    ex.shutdown()
    spin.join(timeout=2)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
