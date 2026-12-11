# Part diagnostics: which reading fields each part type's checks need

`robot_diagnostics.component.PartDiagnostics` (a like_keras component) and the pure core under it, `robot_diagnostics.part`, turn a
robot part's state stream (its `read()`) into that part type's catalog diagnostics. This page is the input for the driver contracts:
for every part type in `catalog.PARTS`, the catalog entries a reading stream can run, and the reading field names each one needs.

## How a reading becomes columns

A reading is a dataclass (robot_msgs `ServoState`) or a mapping. `part.reading_row` turns one into a row of numbers, and
`part.column_of` names each column. The mapping is one table, `part.READING_COLUMNS`:

| Reading field | Column | Unit |
|---|---|---|
| `header.stamp` (or `stamp`) | `t` | s |
| `position` | `q_rad` | rad |
| `velocity` | `qd_rad_s` | rad/s |
| `effort` | `tau_nm` | N.m |
| `temperature` | `temp_c` | Cel |
| `voltage` | `v_bus_v` | V |
| `fault` | `fault` | board code, 0 = none |
| `mode` | `mode` | board control mode (moteus 10 = position) |
| any other name | the same name | the unit its suffix names (`q_target_rad`, `tau_ff_nm`, `width_mm`, `force_n`) |

A field that is `None` is left out, so its column is absent and every check that needs it is `not_run` with code `MissingChannels`,
never a guessed pass. A column must be in every reading of the window to count as present. `name`, `seq` and `truth` (a simulator's
ground truth) are never read as samples. A reading of several servos needs `member=` to pick one.

## Fields each part type's checks need

`part.expected_fields(part_type)` prints this table from the catalog. Field names are the reading's own; where no `READING_COLUMNS`
entry exists, the field must already carry the column's name.

| Part type | Entry | Reading fields it needs |
|---|---|---|
| servo | `servo.tracking_rms`, `servo.tracking_peak` | stamp, position, **q_target_rad** |
| servo | `servo.stop_error` | stamp, position, **q_target_rad**, **qd_target_rad_s** |
| servo | `servo.feedback_share` | stamp, effort, **tau_ff_nm** |
| servo | `servo.coverage` | stamp, position, velocity |
| bldc_driver | `driver.faults`, `driver.saturation` | stamp, fault |
| bldc_driver | `driver.board_temp` | stamp, temperature |
| bldc_driver | `driver.bus_voltage` | stamp, voltage |
| bldc_driver | `driver.loop_rate` | stamp |
| bldc_driver | `driver.ripple` | stamp, effort |
| gearbox | `gearbox.transmission_error` | stamp, position, **q_target_rad** |
| encoder | `encoder.output_agreement` | stamp, position, **q_target_rad** |
| encoder | `encoder.standstill_noise` | stamp, position |
| encoder | `encoder.validity` | stamp, fault |
| camera_rgb | `camera.frame_rate` | stamp |
| camera_rgbd | none (its depth checks take frames of a flat target) | |
| camera_hsi | `hsi.frame_rate` | stamp |
| imu | `imu.static_bias` | stamp, **gyro_rad_s** |
| imu | `imu.rate` | stamp |
| ft_sensor | `ft.zero_drift`, `ft.noise` | stamp, **force_n** |
| ft_sensor | `ft.saturation` | stamp, fault |
| gripper | `gripper.cycle` | stamp, **width_mm**, **width_target_mm** |
| gripper | `gripper.force` | stamp, **force_n**, **force_target_n** |
| gripper | `gripper.compute_time` | stamp, **compute_s** |
| arm | `arm.tool_error_at_stop` | stamp, position, **q_target_rad**, **qd_target_rad_s** |
| arm | `arm.overshoot` | stamp, position, **q_target_rad** |
| arm | `arm.hold_effort` | stamp, effort, **tau_ff_nm** |
| arm | `arm.workspace_coverage` | stamp, position, velocity |
| arm | `arm.closure` | stamp, **closure_um** |
| arm_gripper | `pick.grasp_pose_error` | stamp, position, **q_target_rad**, **qd_target_rad_s** |
| deployment | `rack.host` | stamp, **cpu_temp_c** |

**Bold** = a field robot_msgs `ServoState` (0.34) does not have. So a servo's `read()` alone runs the driver-board checks (faults,
temperature, bus voltage, loop rate, saturation, ripple) and coverage; tracking, stop error and feedback share need the commanded
target and feed-forward beside the reading, and stay `not_run` until a reading carries them (or a host joins the command stream in).

Every other catalog entry is skipped, not judged: it takes inputs a reading stream never carries (repeats of one tape, a twin's
prediction, a known load, a datasheet value, events, frames, a calibration), and `pick.rate` / `rack.throughput` count events, not
readings. `PartDiagnosis.skipped` lists each with what it needs instead.

## What the component adds

Nothing but buffering and wiring. `PartDiagnostics` keeps `window_s` of readings (bounded by `max_readings`), and every `step_s` of
reading time calls `part.diagnose_part` on them. It sends the rollup and then one robot_msgs `DiagnosticRecord` per check on its
`diagnostics` port (one per step), sets its `health` from the rollup, and logs each changed verdict once as the coded event
`diagnostics.verdict`. Its `read` port is typed `control/ServoState`; `PartDiagnostics.reading(type)` makes the same component for
another part's read type.
