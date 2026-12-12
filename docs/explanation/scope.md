# Scope

What this package does, and what it leaves to others. Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"); the docs home includes the marked section.

<!-- --8<-- [start:scope] -->
**In scope:**

- A part's live health from its own readings: a standard spec per robot_msgs reading type (servo, camera, RGBD camera, IMU,
  CAN bus, computer), extended per part, aggregated on every read and judged when published.
- Offline checks over recorded runs: a diagnostic = a metric + a threshold, with a registry, a catalog of part types and their
  default limits, records (RobotDx's `diagnostics-record/0`) and roll-ups.

**Out of scope, and where to look instead:**

- The component that holds `dx_state` and publishes on a tick: yours, or [robot_components](https://github.com/zacharyyamaoka/robot_components)' `PartComponent` (like_keras).
- Reading a driver, the message types: [robot_msgs](https://github.com/zacharyyamaoka/robot_msgs), the drivers.
- A dashboard of the records: io-diagnostics (RobotDx).
- The metric formulas the offline checks share: robot_metrics, sim2real.
<!-- --8<-- [end:scope] -->
