# Motor model and drive characteristics (MBot Classic, team 5 AM)

What we know about how commands become wheel motion, measured or read from the code, with
dates. Use it when choosing and tuning the path-following controller (NMPC, regulated pure
pursuit, ...) and the odometry/IMU fusion. **Measured** = from logged data; **code** = read from
this repo; **datasheet** = not verified on our board.

## 1. Signal chain (code)

```
/cmd_vel (vx, wz)
  -> wheel targets  wL = (vx - B*wz)/r,  wR = (-vx - B*wz)/r      r = 0.04172 m, B = 0.08695 m
  -> desaturation:  if either target is above that wheel's top speed, BOTH are scaled by one
                    factor k <= 1 (src/wheel_desat.c, since 2026-12-13; see section 3)
  -> feedforward:   pwm_ff = slope * w + intercept   (separate slope/intercept per wheel and per
                    direction, from the calibration program, stored in flash; 0 when w == 0)
  -> + wheel_pid    (per wheel, output clamped to +-1, conditional-integration anti-windup)
  -> first-order low-pass on the PWM, time constant 0.20 s   (enable_pwm_lpf = true)
  -> mbot_motor_set_duty(): sign -> PH pin, |duty| -> EN pin PWM at 10 kHz
  -> DRV8874 H-bridge in PH/EN mode -> 78:1 gearmotor, 48-count encoder
```

- The control loop runs at 100 Hz. If no command arrives for 1 s, PWM = 0 and the PIDs are reset.
- **Shared saturation handling (added 2026-12-13, not yet run on the robot):** `wheel_desat` scales
  both wheel targets together, so the curvature is kept (see section 3). Before that each wheel
  saturated on its own. The factor k is published in `/motor_vel` `velocity[2]`.
- **The 0.20 s PWM low-pass acts as actuator lag** on top of the motor's own time constant. Any
  model-based controller (NMPC) must model it, or it should be shortened or removed.

## 2. How the robot stops (code and datasheet)

- **duty = 0** sets EN low. In DRV8874 PH/EN mode that is **brake (low-side slow decay)**: the motor
  windings are shorted and back-EMF drives a braking current. Each PWM off-period is also braking.
  So "0 PWM" is dynamic braking, not coasting. Coasting would need PMODE high (see the commented-out
  `mbot_motor_free_spin` in `motor.h`).
- **duty < 0 while the wheel still turns forward** puts the supply in series with the back-EMF
  (plugging). **This brakes harder than duty = 0.**
- **In velocity mode the robot stops through the PID.** When the target falls faster than the
  wheel, `pwm_ff` drops at once, the PID error goes negative, and the output can reach -1, which is
  full reverse (plugging).
  - So the hardest stops come from a **velocity step to 0 with no deceleration ramp.**
    - In Checkpoint 1, unlimited braking from 0.8 m/s tipped the robot over.
    - The RTR controller has slewed braking ever since (`max_lin_decel`, default 0.6 m/s^2).
  - This, not "0 PWM", is the most likely mechanism of that tip-over (inferred, not measured
    separately).
  - The PWM low-pass softens it somewhat.

## 3. Measured characteristics

Data is in `~/mbot_ros_labs/Competition/imu_cal/`, firmware `mbot_classic_ros_mag_rv_20261213.uf2`.

### Top speed and saturation (2026-12-13, battery 9.8 V)
- Commanded 0.8 m/s straight. The wheels plateaued at **L 0.65 m/s, R 0.62 m/s** (the PWM was
  presumably at its +-1 limit; PWM wasn't logged).
- **The right wheel is about 5% weaker at saturation.** The robot therefore turned right at
  **-10 to -18 deg/s**. Over 2 m that gave a **28-45 deg heading error and 70-90 cm of lateral
  error.**
- Odometry and the gyro agreed while it was happening (for example -29.3 vs -29.4 deg): **it was
  real motion, not a sensing error.**
- **Top speed depends on battery voltage.** At 9.8 V it's about 0.62 m/s for the weaker wheel. Expect
  more on a full pack (about 11 V); not yet measured.
- **Consequences:**
  - Never command a wheel speed above what the weaker wheel can reach at the current voltage.
  - Or desaturate in firmware: when either wheel target needs |pwm| > 1, scale **both** wheel
    targets by the same factor, which keeps the curvature vx/wz and only slows the robot.
  - **Implemented 2026-12-13** (`src/wheel_desat.c`, host test `tests/host/test_wheel_desat.c`).
    - Top-speed model: w_max(V) = w_ref * (V - v_stall) / (v_ref - v_stall) * 0.95.
    - w_ref is the plateau measured in the saturation runs: L +15.63, R -14.84 rad/s forward
      (0.652 / 0.619 m/s).
    - v_ref = 9.45 V is the **loaded** voltage during those runs (9.8 V at rest sagged to
      9.27-9.56 V). The firmware uses the live battery reading, low-passed with a 0.5 s time constant.
    - **Unverified:** v_stall = 1.0 V is a guess, and the backward top speed is assumed equal to
      forward. The high-speed characterisation should measure both.
    - Below 6 V (USB power only) the reading is ignored and v_ref is used.
    - Example: commanding 0.8 m/s straight at 9.45 V gives k = 0.735, i.e. 0.588 m/s, still straight.
  - **Verified on the robot 2026-12-13 20:03** (`fw_drive_check.py`, 0.8 m/s commanded, 2 m, battery
    9.72-9.94 V under load; data `~/mbot_ros_labs/Competition/fw_checks/20261213_200324_v0.8_d2`):
    - k = 0.764, against 0.766 predicted for 9.8 V, so the voltage scaling holds at a second voltage;
    - wheels **L 0.602 / R 0.602 m/s** while limited, with a median wheel yaw rate of 0.00 deg/s;
    - odometry after 2 m: heading -0.66 deg, lateral -1.6 cm (before: -28 to -45 deg and 70-90 cm);
    - **margin:** the right wheel needed duty 0.95 (max 0.97) at steady speed, the left 0.91. While
      accelerating at 1 m/s^2, the right wheel briefly asked for 1.056, i.e. it saturated for about 5
      samples. Race mode should reduce acceleration near the top speed, or use margin 0.92;
    - `/motor_pwm` is the low-passed FF+PID sum **before** the driver clamps it, so values above 1 mean
      saturation;
    - 1 m/s^2 ramped stop: 1.4 cm past the target, as before.
  - Without that, any feedback controller loses heading authority exactly when it's going fastest.

### Unsaturated straight driving (2026-12-13, about 9.9 V)
- 0.3 m/s (accel/decel 0.5 m/s^2) and 0.6 m/s (accel/decel 1 m/s^2), 2 m each: the robot **curves right about
  1.4 deg/m** in both directions. That's speed-control mismatch, and odometry sees it (-2.0 to
  -2.2 deg against a true -2.8 deg).
- Wheel distance error: -1.4 cm and +0.4 cm over 2 m (within about 0.7%). No sign of slip.

### Spins in place (2026-12-13, about 10.1 V)
- 0.5, 1.5 and 3.0 rad/s, 3 turns each, both directions: **no measurable wheel slip.**
  - Wheel heading error 0.00% systematic, 0.55 deg/turn random.
  - Within poster accuracy.
- The robot drifts **5-9 mm forward-left over 3 turns.** Odometry measures it too: small left/right
  speed mismatch, larger at low speed.

### Braking limits
- 1 m/s^2 deceleration from 0.6 m/s: clean, no slip.
- **3 m/s^2 from 0.6 m/s (2026-12-13, 9.76 V, wheels at 0.59 m/s, just under saturation): no measurable
  slip.**
  - Wheel distance under-read by 1.4 cm over 2.07 m, the same as the gentle 0.3 m/s run.
  - The robot pitched forward briefly (pitch rate peak about 70 deg/s, onto the nub) and didn't tip.
  - Heading disturbance during the stop: wheels -0.45 deg, gyro +0.25 deg, so at most about
    0.7 deg of yaw slip. The gyro ended closer to the truth (-0.5 vs -1.0 deg).
  - **It stopped 5-7 cm past the 2.0 m target.** The wheels counted it too, so it's late braking,
    not slip.
    - At 1 m/s^2 the overshoot was 1-2 cm.
    - Cause: command/feedback latency (odom about 17 Hz, PWM low-pass 0.2 s) against a stopping
      distance of only 6 cm.
    - **Hard braking needs the stop point predicted ahead of time (latency compensation).**
- The 0.8 m/s / 3 m/s^2 runs of 2026-12-13 were stopped by hand: no braking data.
- Anti-tip nub fitted on the front (December 2026).

### Odometry calibration (2026-11-10, Checkpoint 1)
- Loop-timing fix plus radius calibration: wheel radius 0.04183 -> 0.04172 m, base radius
  0.085 -> 0.08695 m.
- 1 m square: about 4-5 cm and +7 deg end error (before the IMU work).

## 4. Known firmware issues

- **RCLib PID saturation bug (fixed 2026-11, commits acadb9b, 44afc1d).** `rc_filter_march` stored
  the clamped output in its history, so with ki > 0 the clipped part was lost. That gave a slow
  climb, a reverse kick, and wheels that kept turning on a zero command. Replaced by `wheel_pid`;
  host tests are in `tests/host/`.
- **Silent hang seen in November:** still unexplained.
- **Loop timing jitter:** the IMU FIFO is read in a GPIO interrupt that delays the 100 Hz loop.
  Encoder `delta_time` ticks more than 200 us off nominal: 8.5% (no magnetometer), 15-24% (with the
  magnetometer). Velocity uses the measured dt, so it's handled.
- **Publish-rate ceiling:** about 70-75 Hz total of micro-ROS messages, so `/odom` reaches only
  about 17-19 Hz (nominal 25).

## 5. What this means for the path controller

- **Inputs are bounded per wheel, not per body axis:**
  |vx +- B*wz| <= v_wheel_max(V_batt), with the weaker wheel setting the limit.
  - NMPC: put this in as a polytope constraint on (vx, wz).
  - Pure pursuit / RPP: scale v down so the wheel bound holds for the commanded curvature.
- **Actuator dynamics:** PWM low-pass 0.20 s plus the motor time constant (to be measured).
  - A model with a first-order lag per wheel is the minimum for NMPC.
- **Brake and accelerate within verified limits:** braking at 3 m/s^2 from 0.6 m/s is verified slip-free.
  Plan the stop ahead to allow for latency.
- **Speed limit for accuracy runs: at most about 0.5 m/s** until desaturation is verified on the robot.

## 6. Characterisation still to do

1. **Per-wheel step response:** PWM steps at several duties, wheels on the floor and lifted, giving
   the time constant, deadband, and steady-state speed against PWM. Repeat at about 11 V and about
   9.8 V.
2. **Top speed against battery voltage**, per wheel.
3. **Deceleration:** 3 m/s^2 from 0.6 m/s is done (no slip). Still to do: a velocity step to 0 (full
   reverse PWM), and braking from the top speed on a full battery.
4. **PWM logging:** `/motor_pwm` (applied duty, every 2nd publish tick) was added on 2026-12-13, uncommitted on
   `atman`. Saturation then shows directly as |pwm| = 1.
   - **Don't flash `~/fw_backup/mbot_classic_ros_pwm_20261213.uf2`.** Its publisher init passed `&node`
     (an `rcl_node_t**`) instead of `node`, which would most likely fail micro-ROS init and halt.
     The compiler warned about it. Fixed 2026-12-13 and included in `mbot_classic_ros_hf_desat_20261213.uf2`.
