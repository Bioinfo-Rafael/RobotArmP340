# ultraArm P340 joint range notes

Date: 2026-07-13

These notes are based on this robot, this USB connection, and operator visual checks. They are not official mechanical limits.

Common test settings:

```text
port: /dev/cu.usbserial-110
pymycobot: 4.0.6
baudrate: 115200
speed: 50
cycles: 1
motion script: scripts/joint_sweep.py
execution flow: power_on() -> go_zero() -> joint sweep
```

For 0.1 degree practical boundary checks, use:

```text
scripts/joint_range_probe.py
```

This probes one target at a time and asks the operator for `OK`, `BAD`, or `STOP` after each target.

Important safety note:

- `get_angles_info()` can report a requested target even when the physical pose may not be trustworthy.
- If the arm pushes against a limit, makes continuous abnormal noise, collides, or snags a cable, turn off robot power.
- Do not treat these notes as permission to run unattended.

## Installed API limits

From installed `pymycobot.robot_info.RobotLimit["ultraArmP340"]`:

```text
J1: -150..170
J2: -20..90
J3: -5..110
J4: -179..179
```

## Observed results

### Joint 1

Result:

```text
J1 path: -140 -> 160 -> -140 -> 0
speed: 50
status: reached during final known-range sweep
```

Notes:

- Earlier physical observations suggested a possible mismatch between API angle and physical pose near the right rotation side.
- Use caution before repeating wide J1 motion.
- A narrower J1 range is preferred for repeat tests.

Suggested conservative J1 command:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 1 \
  --j1-min -130 \
  --j1-max 70 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

### Joint 2

Result:

```text
J2 path 0 -> 50 -> 0 -> 20: success
J2 path 0 -> 60 -> 0 -> 20: success
J2 path 0 -> 65 -> 0 -> 20: success
J2 path 0 -> 65.1 -> 0 -> 20: success
```

Failed or inconclusive exploratory results:

```text
requested 0..68: aborted before J2 body due to go_zero timeout
requested 0..70: aborted before J2 body due to go_zero timeout
requested 0..80: aborted before J2 body due to go_zero timeout
full sweep J2 -10 -> 80: timed out waiting for J2 80
```

Interpretation:

```text
Confirmed working J2 upper target: 65.1 deg
Suspected practical boundary: somewhere above 65.1 and below/around 68 deg
J2 80 deg: not safe on this setup; timeout observed
J2 120 deg: rejected by installed API limits
```

Important nuance:

- The 68/70/80 single-joint tests timed out during mandatory `go_zero()` before the J2 sweep body started, so the logs alone do not prove J2 itself failed at those exact targets.
- The operator observation still suggests the practical J2 upper range is around 65..68 deg on this setup.

Current recommended J2 range:

```text
0..65 deg
```

Recommended J2 command:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 2 \
  --j2-min 0 \
  --j2-max 65 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

## Joint 3 test plan

J3 installed API range is `-5..110`, but do not start near those endpoints.

Existing J3 observations:

```text
20..50: success
15..60: success
5..80: interrupted by operator while moving toward 80
```

Current confirmed J3 range:

```text
15..60 deg
```

Operator note:

```text
J3 15..60 was visually/mechanically OK.
```

Use the same single-joint pattern:

```text
go_zero -> neutral [0, 20, 20] -> J3 min -> J3 max -> J3 min -> J3 neutral 20
```

Start with a conservative range:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 3 \
  --j3-min 20 \
  --j3-max 50 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

If that succeeds visually and mechanically, increase gradually:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 3 \
  --j3-min 20 \
  --j3-max 60 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 3 \
  --j3-min 20 \
  --j3-max 70 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

Then tighten in smaller steps near the first warning sign:

```text
20..75
20..80
20..85
```

Only expand the lower side after the upper side is understood:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 3 \
  --j3-min 10 \
  --j3-max 70 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

Stop conditions:

- Continuous abnormal sound.
- Physical contact with a hard stop.
- Arm continues pushing after reaching a visible limit.
- Cable snag or collision risk.
- `go_zero()` takes more than about 45 seconds and aborts.

## 0.1 degree probing commands

Use `joint_range_probe.py` when you want to find the practical boundary to one decimal place. It homes once, moves one target at a time, and asks for operator feedback after each target.

Dry-run example:

```bash
python scripts/joint_range_probe.py \
  --port /dev/cu.usbserial-110 \
  --joint 2 \
  --start 65.2 \
  --stop 68.0 \
  --step 0.1
```

Execute J2 upper-side probe:

```bash
python scripts/joint_range_probe.py \
  --port /dev/cu.usbserial-110 \
  --joint 2 \
  --start 65.2 \
  --stop 68.0 \
  --step 0.1 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

Execute J3 upper-side probe after known-safe 15..60:

```bash
python scripts/joint_range_probe.py \
  --port /dev/cu.usbserial-110 \
  --joint 3 \
  --start 60.1 \
  --stop 80.0 \
  --step 1.0 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

After the first warning sign, tighten to `0.1` degree steps around the last OK target and first BAD/STOP target.

Example J3 fine probe:

```bash
python scripts/joint_range_probe.py \
  --port /dev/cu.usbserial-110 \
  --joint 3 \
  --start 70.1 \
  --stop 75.0 \
  --step 0.1 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

## Known-range sweep command

This command moves only the currently known practical ranges for J1, J2, and J3.

Retained final log:

```text
logs/joint_sweep_20260713-035303.jsonl
```

Known ranges used here:

```text
J1: -140..160  # log reached, but use caution near right rotation side
J2: 0..65.1
J3: 15..60
```

Run one cycle:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 1 2 3 \
  --j1-min -140 \
  --j1-max 160 \
  --j2-min 0 \
  --j2-max 65.1 \
  --j3-min 15 \
  --j3-max 60 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

Repeat three cycles only if the single cycle is physically clean:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 3 \
  --joints 1 2 3 \
  --j1-min -140 \
  --j1-max 160 \
  --j2-min 0 \
  --j2-max 65.1 \
  --j3-min 15 \
  --j3-max 60 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

## Simultaneous J1-J3 known-range motion

Use `scripts/known_range_combo_motion.py` to move J1, J2, and J3 together with `set_angles()`. This is not a range search; it only sends fixed poses inside the currently known practical ranges.

Pose sequence:

```text
[0.0, 20.0, 20.0]
[-140.0, 0.0, 15.0]
[160.0, 65.1, 60.0]
[-140.0, 0.0, 15.0]
[0.0, 20.0, 20.0]
```

Dry-run:

```bash
python scripts/known_range_combo_motion.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 50
```

Execute:

```bash
python scripts/known_range_combo_motion.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

Stop immediately if the path looks like it will collide, snag a cable, or push into a physical limit.
