# Standard specs

Each robot_msgs reading type's standard live spec, read from `robot_diagnostics.live.specs` when the docs are built
(`tools/mkdocs_hooks/spec_tables.py`), so a default changed in the code shows here on the next build. *Reads* is the task's
`source`: a path into the reading or a getter. *Window* is `window_s` split into that many buckets; *latest* tasks judge the
newest value. *Limits from*: `his` / `his code` = Zach's number; `agent` / `proposed` = nobody has confirmed it, so it warns
and never fails; `contract` = the reading type's own definition (robot_msgs: "0 = no fault"); `none` = a reading, not judged.

Change any of them with `dataclasses.replace` ([how-to](../how-to/change-thresholds.md)); extend a type by subclassing
([how-to](../how-to/extend-a-spec.md)).

<!-- spec-tables -->
