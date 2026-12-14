# Characterisation strategy: setting up a new or modified MBot

How to measure the per-robot constants the firmware needs, quickly and without a tape measure,
on a new robot, a cloned repo, or a modified chassis. Written 2026-12-13 (team 5 AM).

**Short version (about 10 minutes, one command):**
```bash
ros2 launch mbot_bringup mbot_bringup.launch.py &          # micro-ROS agent + lidar
python3 ~/mbot_firmware_ros/tools/characterisation/robot_characterise.py --apply
cd ~/mbot_firmware_ros/build && cmake .. && make -j4 mbot_classic_ros
sudo mbot-upload-firmware flash ~/mbot_firmware_ros/build/mbot_classic_ros.uf2
python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py      # verify: goes straight at 0.8 m/s
```

## 1. Why per-robot constants matter
Two MBots built from the same parts differ by a few tenths of a percent in wheel size, wheelbase
and gyro scale, and by about 5% in motor strength. On our robot (2026-12-13):
- The gyro under-read rotation by 0.41% CCW and 0.26% CW. Uncorrected, that's about 1.2 deg per turn.
- The right motor was about 5% weaker than the left. Above about 0.62 m/s it saturated and the robot
  veered right at 10-18 deg/s.
- Wheel odometry read distance 0.69% short.

The firmware corrects all of this, but only with the robot's own numbers.

## 2. What is per robot, and how it is measured
Per-robot constants live in **`include/config/robots/<hostname>.h`**.
- CMake picks the profile by the Pi's hostname. Override it with `cmake -DMBOT_ROBOT=<name> ..`.
- Each robot's Pi builds its own firmware, so all profiles can be committed side by side.
- Without a profile, the build warns and uses the defaults, which were measured on `mbot-AM-team5-aukikani`.

| Constant | Used for | Measured by (automatic) | Truth source |
|---|---|---|---|
| `MBOT_HF_SCALE_CCW`, `_CW` | gyro scale per turn direction (heading filter) | 5 turns each way at 1.5 rad/s | lidar scan matching between stationary scans before and after |
| `DIFF_BASE_RADIUS` | wheel odometry turning | the same spins, encoders | the same scan match |
| `DIFF_WHEEL_RADIUS` | odometry distance | 1 m forward and back at 0.25 m/s | scan matching (translation) |
| `MBOT_DESAT_W_REF_{L,R}_{POS,NEG}`, `_V_REF`, `_V_STALL` | each wheel's top speed against battery voltage (wheel desaturation) | open-loop duty sweep 0.3 to 1.0, spinning in place, both directions | encoders and battery ADC |

**Not per robot** (kept as defaults in `src/heading_filter.c`):
- Gyro noise (ARW 2.6e-4 rad/sqrt(s)) and bias random walk: properties of the BHI160 part.
- Stillness thresholds (0.25 s, 0.02 rad/s).
- The desaturation margin (0.95).

Re-measure these only for a different IMU (the static Allan-deviation run on the `characterisation-testing` branch).

**Separate one-time steps, not covered here:**
- The upstream motor calibration (`mbot_calibrate_classic`: motor and encoder polarity, feedforward slope and intercept, stored in FRAM).
- Wheel PID gains (`ros2 param set`).

Do those first on a brand-new board.

## 3. When to run it
- **A new robot, or a fresh clone on another robot:** the full run.
- **A modified chassis** (forklift mounted, mass added, wheels or motors changed, IMU board moved): the full run.
  - Mass mainly changes the top speed.
  - Wheels change both radii.
  - Moving the IMU board can change the gyro scale.
- **Before a competition:** at least `--only spin,topspeed --straight 0` (about 4 minutes).
  - It confirms nothing has drifted.
  - The report also shows the current firmware's heading error per turn, which should be about 0.
- **Battery state doesn't require a re-run.** The top speed is modelled against voltage. Avoid running below about 9.6 V, though: the top-speed readings sag.

## 4. Space and scene
- **Spins and top speed:** a clear circle about 1 m across. The robot spins in place, at up to about 7 rad/s during the duty sweep.
- **Straight:** a clear lane of `--straight` + 0.5 m ahead (default 1.0 m each way, so 1.5 m). Use `--straight 0` to skip it if there's no room; the wheel radius then stays as it was.
- **Lidar scene:** static structure 0.5-5 m away in several directions (walls, furniture, boxes).
  - Avoid open halls and featureless corridors.
  - Nobody walking within about 2 m during the stationary scans (about 2 s each).
- **Battery:** charged, ideally above 10 V.

## 5. What the script does (`tools/characterisation/robot_characterise.py`)
1. **still (15 s):** gyro bias, and a check that the heading filter holds the heading while still.
2. **spin:** CCW then CW, `--turns` turns (default 5) at `--spin-rate` (1.5 rad/s).
   - It takes 2 s of stationary scans before and after each spin.
   - Point-to-line ICP between them gives the leftover angle, and the gyro supplies the whole turns.
   - That's the truth for gyro scale and base radius.
3. **topspeed:**
   - Detects each motor's PWM sign with a small duty.
   - Spins in place at duties 0.3-1.0 in both directions.
   - Fits wheel speed = K * (duty * V_battery - V_stall) per wheel and direction.
   - The top speeds are expressed at a common loaded voltage `V_REF`.
   - Afterwards it calls `/reset_odometry`: above 250 deg/s the gyro clips, so the heading is meaningless until reset.
4. **straight:** drives forward and back.
   - Scan matching between stationary scans gives the true distance; the ratio to the encoder distance gives the wheel radius.
5. **Analysis:** writes `report.txt` and `summary.json` to `~/mbot_characterisation/<robot>_<time>/` along with the raw data (`raw.npz`, `events.json`).
   - With `--apply`, it writes the profile header, but only for values that passed the gates.
   - `--analyse <run folder>` re-runs the analysis on saved data without the robot.

**Quality gates** (a value that fails is reported but not applied):

| Gate | Threshold |
|---|---|
| Scan match | RMS < 2 cm, inliers > 50%, converged |
| Gyro scale | within 0.97-1.03; repeats agree within 0.2% |
| Base radius change | < 5% |
| Wheel radius change | < 3% |
| Top speed | 8-25 rad/s; needs duty 1.0 in both directions |

**Accuracy (checked 2026-12-13):**
- Scan matching between independent stationary clouds from our robot's lidar: 0.002 deg with the same ray sampling, at most 0.06 deg with different sampling.
- That's about 0.003% of a 5-turn spin, against effects of 0.1-0.4%.
- On a synthetic run with known answers, the analysis recovered gyro scales and base radius to about 0.015%, and top speeds and V_stall exactly.

## 6. Verify after flashing
- `fw_drive_check.py --dist 0 --still 30`: `/odom` heading holds (0.000 deg), and the bias is plausible (about -0.1 to -1 mrad/s).
- `fw_drive_check.py` (0.8 m/s, 2 m; needs 3 m clear):
  - desat factor k < 1;
  - both wheels at the same speed;
  - yaw rate a few deg/s at most;
  - a few cm of lateral error.
- `robot_characterise.py --only spin --straight 0`: the "current firmware /odom heading error" should now be about 0 deg/turn.

## 7. Caveats and known limits
- **Top speed measured while spinning** loads the wheels slightly differently from driving straight (caster and tyre scrub).
  - On our robot the straight-line plateau was L 15.63 / R 14.84 rad/s at 9.45 V.
  - Compare the two on the first run; the 0.95 margin covers a few percent.
- **The 0.95 margin is thin while accelerating** near the top speed: the weaker wheel briefly saturated at 1 m/s^2 (2026-12-13). The path controller's speed profile should stay below the top speed (`MOTOR_MODEL.md`).
- **Lidar increment:** `sllidar_ros2` reports 1080 rays with an increment of 2pi/1079, so the reported angles span 360.33 deg.
  - The scan match only measures leftover angles of a few degrees, so this costs about 0.01 deg here.
  - Whether the real ray spacing is 2pi/1080 is unverified. That matters for SLAM at the 1 cm level at 5 m.
- **Truth from the gyro whole-turn count:** if the gyro scale were off by more than about 7% (it isn't on any BHI160), the turn count could round wrong. The ICP search window is +-25 deg.
- **The heading filter treats very slow rotation with still wheels as bias** (for example, slow handling by hand). After handling or power-up, leave the robot still for 15-20 s before a run.

## 8. History: the manual procedure this replaces
On 2026-12-13 the same numbers came from `imu_calibration.py` and `analyze_imu.py` (branch `characterisation-testing` of `mbot_ros_labs`). That needed:
- a yaw poster read by eye;
- tape marks measured by hand;
- terminal prompts.

It took about two hours. The data and conclusions are in `~/mbot_ros_labs/Competition/imu_cal/`.

The automated run reproduces the parts the firmware needs. The noise and slip studies (Allan deviation, brake slip, compass) were one-offs and aren't repeated.
