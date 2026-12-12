# Provenance

```mermaid
flowchart LR
  old[io-diagnostics: robotdx.diagnostics] -->|split at b64d85a, history kept| pkg[robot_diagnostics]
  old -->|now depends on| pkg
```

Moved here from the README (Zach, 2026-12-11: README is a card).

Split out of io-diagnostics (the RobotDx app, where it was the `robotdx.diagnostics` package) at io-diagnostics commit `b64d85a`, with
its history kept (`git filter-repo`). The app now depends on this package. `robotdx.diagnostics` stays the record `source` and the entry
point group, so records written before the split read the same.
