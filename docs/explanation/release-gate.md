# Release gate

```mermaid
flowchart LR
  clean([clean environment, no device]) --> api[tests/test_api.py: every API promise]
  clean --> suite[full suite, twice in a row]
  api --> gate{both pass?}
  suite --> gate
  gate -->|yes| released([v0.1 released])
  gate -->|no| blocked([not released])
```

robot_diagnostics v0.1 is released when two things hold, from a clean environment (`VIRTUAL_ENV` cleared, no device opened):

1. every promise on the [API](../reference/api.md) page passes its own test in `tests/test_api.py`;
2. the full suite is green, twice in a row.

Rerun the gate from a fresh shell:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock python -m pytest -q tests/test_api.py
```

The full suite (about 3 minutes; tests that need the rack's recorded runs, OpenCV or SciPy skip and name what is missing):

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock python -m pytest -q
```

`tests/test_api.py` uses public imports only, no network, no device and no rig data: every input is built in the test from
numbers whose answer is known. The `stock` extra must be installed (robot-metrics and sim2real come from their local
checkouts, `[tool.uv.sources]` in `pyproject.toml`).

## The promises

| promise | test (`tests/test_api.py::…`) |
|---|---|
| `Limits`, `judge`: pass / warn / fail / not_run, a bound is inside | `test_judge_gives_pass_warn_fail_or_not_run_against_limits` |
| `worst`: fail over not_run over warn over pass | `test_worst_ranks_fail_over_not_run_over_warn_over_pass` |
| `Result`: not a pass means it carries a code; no NaN headline | `test_a_result_that_is_not_a_pass_must_carry_a_code` |
| `evaluate` runs a check, stamps name and subject (the API page example) | `test_evaluate_runs_a_check_and_stamps_its_name_and_subject` |
| `evaluate(..., None)` is not_run `NoData` for every check | `test_evaluate_with_no_data_is_not_run_never_a_pass` |
| wrong config type `TypeError`, unknown name `KeyError` | `test_evaluate_refuses_another_checks_config` |
| `names`, `get`: 35 `stock.*` + 5 `jtc.*`, each config has defaults | `test_the_35_stock_and_5_jtc_checks_are_registered_by_name` |
| `register`, `Spec`: a custom check; a taken name is refused | `test_register_adds_a_custom_check_and_refuses_a_taken_name` |
| `config_from_dict`: plain data in, unknown fields refused | `test_config_from_dict_builds_a_config_from_plain_data_and_refuses_unknown_fields` |
| `load_toml`: `[[diagnostic]]` tables with a `function` | `test_load_toml_registers_the_diagnostic_tables_of_a_file` |
| `load_entry_points`: group `robotdx.diagnostics` | `test_load_entry_points_registers_what_an_installed_package_ships` |
| `to_record` / `from_record`: `diagnostics-record/0`, no loss | `test_a_result_round_trips_through_its_record_without_loss` |
| `rows.result_row`: one row, verdict or level words | `test_result_row_gives_one_table_row_in_either_vocabulary` |
| `stream.windows`, `stream.monitor`: a Result and record per window | `test_monitor_evaluates_every_window_of_a_stream` |
| `Trajectory`: `channel`, `has`, `extra` | `test_a_trajectory_names_each_channel_with_its_unit` |
| `stock.sample_rate` | `test_sample_rate_warns_off_rate_fails_under_half_and_flags_a_dropped_stretch` |
| `stock.fault_codes` | `test_fault_codes_fails_a_hard_fault_and_a_watchdog_timeout` |
| `stock.agreement`, mode `mismatches` | `test_agreement_counts_the_keys_that_differ_from_the_reference` |
| `stock.staleness` | `test_staleness_never_passes_a_gate_without_evidence` |
| `stock.tracking_error`, `stock.stop_error` | `test_tracking_error_and_stop_error_measure_actual_minus_target` |
| `stock.rollup` | `test_rollup_takes_its_verdict_from_its_members_and_names_them` |
| `stock.gate_matrix` | `test_gate_matrix_counts_passing_cells_and_a_missing_cell_is_not_a_pass` |
| `classify_boot`, `BootStamp` (`boot-stamp/1`) | `test_classify_boot_tells_same_boot_rebooted_different_board_and_unknown` |
| `stock.boot_continuity` | `test_boot_continuity_passes_only_on_the_same_boot` |
| `compare_homing`, `HomingStamp.reset` | `test_compare_homing_passes_a_repeat_and_fails_a_moved_zero` |
| `stock.homing_repeatability`, in degrees | `test_homing_repeatability_judges_the_worst_joint_in_degrees` |
| `HomingLog`, `check_and_log` (`homing-stamp/1`) | `test_check_and_log_compares_with_the_log_then_appends` |
| `JtcMonitor.step`: 25 channels per tick | `test_jtc_monitor_gives_25_channels_per_tick` |
| `scan`: the live numbers on a recording, causal | `test_scan_gives_a_recording_the_numbers_the_live_monitor_gave` |
| `jtc.collision` and the four other `jtc.*` checks | `test_jtc_collision_fails_a_run_whose_torque_jumps` |
| `coded_event`, `emit_new_events` | `test_jtc_events_are_coded_for_a_log` |
| catalog: consistent, every entry has a ready config | `test_the_catalog_is_consistent_and_every_entry_has_a_ready_config` |
| catalog: a proposed limit shows but never gates | `test_a_proposed_limit_shows_but_never_gates` |
| version `0.1.0`, no runtime dependencies | `test_the_installed_version_is_the_released_one` |

`stock.box` has no row of its own: it is the check the `evaluate`, record, row, stream, rollup and catalog tests run.

## The gate can fail

Each line below is one deliberate break of the source, the gate run on it, and the file restored (2026-12-10):

| break | the gate said |
|---|---|
| `core.judge`: a value equal to the warn bound trips it (`>` to `>=`) | 1 failed, 34 passed: `test_judge_gives_pass_warn_fail_or_not_run_against_limits` |
| `registry.evaluate`: no data returns a pass | 4 failed, 31 passed: `test_evaluate_with_no_data_is_not_run_never_a_pass`, the no-numpy, rollup and catalog tests |
| `boot.BootDecision.kept_power`: true unless rebooted (unknown no longer fails safe) | 1 failed, 34 passed: `test_classify_boot_tells_same_boot_rebooted_different_board_and_unknown` |
| `jtc.emit_new_events`: the outcome goes before its tick's flags | 1 failed, 34 passed: `test_jtc_events_are_coded_for_a_log` |

Restored: 35 passed.

Full suite, 2026-12-10, twice in a row from a clean environment: 509 passed, 4 skipped (OpenCV and SciPy are not
installed: `tests/test_spec_external_oracles.py`), both runs.

## What this gate does not cover

- **The checks without a row above.** Camera, spectral, ISO 9283, Allan variance, hysteresis, fidelity, coverage, step
  response, share, event interval, stamp delay and the torque truthfulness pair are held by the full suite against their
  own oracles (`tests/test_spec_*.py`, `tests/test_stock.py`, `tests/test_rack_oracle*.py`). Here they are promised only to
  be registered, to have a default config and to answer `not_run` on no data.
- **Threshold numbers.** The defaults in `defaults.py` and the catalog's entry list may change without a version bump;
  only the rule "a proposed limit never gates" is promised.
- **The rig adapters.** `adapters.rack_npz` and `adapters.bam_homed` read one rig's files and are not part of the release.
  Read on the live archive today, `python -m robot_diagnostics.adapters.bam_homed verdict` says `fail` (J1 -36.0° since the
  arm was remounted on 2026-12-03); accepting that as the new baseline is an entry in `bam_homed.ACCEPTED` that the arm's
  owner adds, not something this release decided.
- **Reading a board.** Every check takes data someone else read. There is no stock check that asks a moteus board for its
  identity, firmware version or stored config; see below.

## What a bring-up tree can use today

Recorded for the Milestone 2 bring-up tree (CheckComms, CheckConfig); nothing here was built for it.

| question | stock check | what the caller must supply |
|---|---|---|
| is it the same board, and did it keep power? | `stock.boot_continuity` / `classify_boot` | two `BootStamp`s (board uuid + uptime counter), read by the driver |
| is it answering at the expected rate? | `stock.sample_rate` | the reply time stamps |
| is the link losing replies? | `stock.share` (catalog `driver.link_loss`, proposed limit) | one `Event` per query: answered or not |
| is it faulted or timed out? | `stock.fault_codes` (moteus code table) | a `Trajectory` with `mode` and `fault` |
| does the stored config equal the config of record? firmware of record? | `stock.agreement`, mode `mismatches` (catalog `driver.config`, proposed limit: shows, does not gate) | one `Pair(stored, expected, key)` per key; the firmware version is one more pair |
| is the evidence still fresh after a restart or replug? | `stock.staleness` | `(gate, stamp)` pairs and the reset time |
| did the homing repeat? | `stock.homing_repeatability` / `check_and_log` | a `HomingStamp` per homing |

Missing: a check named for identity or firmware. The comparison exists (`stock.agreement`); the reads (uuid, firmware
version, config dump) and the config of record belong to the driver and the deployment.

## Tests

Moved here from the README (Zach, 2026-12-11: README is a card).

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --group dev --extra test --extra analysis python -m pytest -q
```

The examples (the docs gallery) and the docs site, built strictly:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --group dev --group docs mkdocs build --strict
```

Tests that need the rack's recorded runs, OpenCV or SciPy skip, naming what is missing.

## In short

v0.1 is released when every promise in [API](../reference/api.md) passes its test and the full suite is green twice from a clean environment.
The promise by promise table, the evidence that the gate can fail and what it does not cover:
this page. Rerun the gate:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra analysis python -m pytest -q tests/test_api.py
```
