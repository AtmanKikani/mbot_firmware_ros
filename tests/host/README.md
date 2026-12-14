# Host tests (wheel_pid, wheel_desat, heading filter replay)

Runs on the Pi or any Linux machine with `gcc`. It isn't built for the Pico.

```bash
tests/host/build_host_test.sh
```

It checks that `wheel_pid` matches `rc_filter_pid` to float precision when nothing saturates, then
prints both controllers on two saturating sequences. Expected output:

- Unsaturated equivalence: worst relative difference at most 1e-5.
- PI step: RCLib falls away from 1 (`1, 1, 1, 0.804, 0.716, 0.322, 0.227, -0.072, ...`); `wheel_pid` stays at 1.
- PID with constant e = 10: RCLib goes to -1 (`1, -0.8, -1, -1, ...`); `wheel_pid` stays at 1.

`build_host_test.sh` also builds `test_wheel_desat.c`. It checks that both wheel targets are scaled
together, that a straight stays straight and an arc keeps its radius, that the limit follows battery
voltage, and that a USB-only reading (< 6 V) doesn't stop the robot. Expected: `all passed`.

## Heading filter replay (`heading_filter_replay.py`)

```bash
python3 tests/host/heading_filter_replay.py [--data ~/mbot_ros_labs/Competition/imu_cal]
```

This compiles `src/heading_filter.c` into a shared library and steps it with the 2026-12-13 recordings:
the gyro increments of `/gyrodom` (raw gyro integrated in firmware at 100 Hz) and wheel stillness from
`/motor_vel`. The filter never sees ground truth; it's scored afterwards against the spin poster, the
tape straights and the static run.

Results on 2026-12-13:
- **Spins:** error per turn mean -0.02, std 0.05 deg (in-sample); leave-one-out std 0.07, max 0.11.
  - That's within the poster reading accuracy (+-1-2 deg over 3 turns).
  - Raw gyro: -1.27 +- 0.51; wheel odometry: 0.00 +- 0.55.
- **Per-direction scale matters:** one shared scale leaves +-0.25 deg/turn of opposite errors CCW/CW.
- **Straights:** filter heading errors -0.05 and -0.67 deg; wheel odometry +0.63 and -1.03 deg
  (truth +-0.8 deg).
- **Static 300 s:** raw gyro drifts -3.9 deg; the filter holds 0.000 deg.
  - With 120 s of simulated driving after learning the bias, the drift was 0.01-0.69 deg, inside the
    filter's own 1-sigma of 1.8 deg (so the uncertainty it reports is conservative).
