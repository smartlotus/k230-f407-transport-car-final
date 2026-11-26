# m1-8-prep brief: odometry calibration parameters and tool

Repository `~/Desktop/other/k230-f407-transport-car-final`, branch `ops/m1-8-prep` (checked out
and claimed by the lead; no `.ops/tools/ops.py` command, no push, no branch switch, leave
`.ops/tasks/m1-8-prep.json` alone). Commit in logical steps.

## Why

Runbook RB-3 (chassis calibration on the real car) ends with "fit the parameters and write them
back", but two of the four parameters it measures have nowhere to go in the firmware (lateral
scale of the mecanum wheels, gyro scale), and the fitting tool does not exist. After this task a
person only drives the seven drills, measures the final pose with a tape, and runs one command.

## Part A: two calibration parameters in the core

1. `MecanumConfig.lateral_scale` (float, 1.0 = ideal): real sideways travel per ideal sideways
   travel. `Mecanum_Forward`: `dx` (body +X, sideways) is multiplied by it. `Mecanum_Inverse` and
   `Mecanum_DeltaToPulses`: the sideways component is divided by it. Valid range 0.5..1.5
   (`Mecanum_ConfigValid`). Config leaf `vehicle.wheels.lateral_scale`, value 1.0, source
   `ASSUMED`, note "RB-3 step 3".
2. Gyro scale: `LocalizerConfig.gyro_scale` (float, 1.0 = ideal), applied to the yaw rate where the
   localizer integrates it (bias is removed first, then the scale). Valid range 0.9..1.1. Config
   leaf `vehicle.imu.gyro_scale`, value 1.0, `ASSUMED`, note "RB-3 step 4".
3. Both reach the car through `firmware/board/car_config.c` and `firmware/host/host_car.c`
   (`Host_Configure` keys `wheels.lateral_scale`, `localizer.gyro_scale`). Defaults must leave
   every existing result bit-identical: the six `sim audit` timings and all suites are the guard.
4. Kin plant: it already has `lateral_eff` and IMU model options. Check that a plant
   `lateral_eff = k` with core `lateral_scale = k` gives the same closure as the ideal pair, and
   the same for a gyro scale error in the IMU model (add the IMU model option if missing).

Tests (firmware suite): forward/inverse round trip with a non-unit lateral scale; C against a
hand-computed vector; invalid ranges rejected; localizer integrates `scale * (rate - bias)`.
Mutation checks: scale applied to the wrong axis; inverse multiplying instead of dividing;
scale applied before bias removal.

## Part B: `host/tools/calib_odometry.py`

```text
python -B -m host.tools.calib_odometry runs.json [--output patch.json] [--json report.json]
```

`runs.json`:
```json
{"runs": [{"tlm": "drill1-a.tlm", "measured": {"x_mm": 4.0, "y_mm": 987.0, "yaw_deg": 0.6}}]}
```
`measured` is the tape-measured final pose of the car relative to its start pose, in the start
frame (x right, y forward, yaw counter-clockwise), for one drill run recorded at telemetry level
2. Relative `tlm` paths resolve against the JSON file.

Method (same idea as `host/tools/calib_latency.py`, reuse its replay machinery): for a candidate
parameter vector (wheel radius scale, lateral scale, half-span scale, gyro scale) replay every
record through the real core with the candidate values configured and read the final pose the
estimator believes. Minimise the weighted residual between believed and measured final poses
over all runs (1 mm and 0.2 degree equal weight) with Gauss-Newton on numeric derivatives,
starting from the values in the records' configuration. Report: fitted values, standard
errors from the residual Jacobian, residual per run before and after, RMS before and after.

Identifiability must be explicit: a parameter with no information in the given runs (for
example lateral scale without a sideways drill, or half-span when heading comes from the gyro
alone) is left at its current value and listed under `not_estimated` with the reason; the tool
never returns a number for it. Fewer than two runs per estimated parameter: refuse.

Output patch (format of the other calibration tools, source `CALIBRATED`):
`vehicle.wheels.radius_mm`, `vehicle.wheels.lateral_scale`, `vehicle.wheels.track_mm` and
`wheelbase_mm` (both scaled by the half-span factor), `vehicle.imu.gyro_scale`.

Validation in the kin simulation (tests in `host/tests/test_calib_odometry.py`):
1. Plant with radius scale 1.012 on all wheels, `lateral_eff` 0.93, `half_span_scale` 1.02 and a
   gyro scale error of 0.99; record drills 1..7 twice each; `measured` taken from the plant truth.
   The tool recovers radius within 0.1 %, lateral within 0.3 %, gyro within 0.1 %; half-span is
   either recovered within 0.5 % or reported `not_estimated` with the reason (say which and why).
2. Same with tape noise of ±1 mm and ±0.3 degree (seeded): radius within 0.3 %, lateral within
   0.6 %, gyro within 0.3 %.
3. Applying the patch and rerunning drills 6 and 7: closure error (believed final pose against
   truth) drops below 3 mm and 0.3 degree from whatever it was before; print both.
4. Only drill 1 runs given: lateral and gyro are `not_estimated`, radius is fitted.
5. One corrupted record, a record without telemetry level 2, a drill that did not reach DONE:
   clear error naming the file, exit code 2.

## Part C: drill recording helper

`python -B tools/run.py sim kin --drill N --record FILE` already exists if the scenario accepts
`drill`; if it does not, add it. No other simulator changes.

## Not in scope

Runbooks and plan documents (the lead updates RB-3), STM32 port, Blender tree.

## Verification and report

Final gate once: four macOS suites, Linux GCC firmware + host, `gen-config --check` (new
`config_id`; update what pins it), `import_legacy --verify`, lane and edge audits, `sim audit`
six timings unchanged (70340, 76460, 86170, 70310, 70520, 75260), ARM Release build with
FLASH/RAM. Evidence `evidence/m1/m1-8-prep.json` in the usual format, including the recovery
table of test 1 and 2 and the closure numbers of test 3. Report the same, plus open questions.

## Baseline on `main` (420377f)

macOS bare `python3.11`: firmware 375, firmware-legacy 12, k230 115 (3 skipped), host 216
(4 skipped). `config_id` 879e857f (197 values, 28 UNKNOWN). ARM default build FLASH 114240 /
RAM 55456. Six audit timings 70340, 76460, 86170, 70310, 70520, 75260.
