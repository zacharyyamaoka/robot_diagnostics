# Standard specs

Each robot_msgs reading type's standard live spec, read from `robot_diagnostics.live.specs` when the docs are built
(`tools/mkdocs_hooks/spec_tables.py`), so a default changed in the code shows here on the next build. *Reads* is the metric's
`source`: a path into the reading or a getter. *Window* is `window_s` split into that many buckets; *latest* metrics are the
newest value. *Gates* are the spec's gates block, each `reading: bounds`. *Set by*: `his` / `his code` = Zach's number;
`agent` / `proposed` = nobody has confirmed it, so it warns and never fails; `contract` = the reading type's own definition
(robot_msgs: "0 = no fault"). A metric with no gate is tracked and shown, never rolled up.

Change any gate with `spec.with_gates({...})` ([how-to](../how-to/change-thresholds.md)); extend a type by subclassing
([how-to](../how-to/extend-a-spec.md)).

<!-- spec-tables -->
