# Integration diagnostics, not experiment evidence

`interactive_pilot/` inside raw_logs.zip contains the first two unbounded-floor trials. Both were invalidated: the robot retreated beyond the finite floor and subsequent falling/rigid-body motion corrupted results. Do not count these as planner collision outcomes. The revised suite uses a longer floor and identical observable end boundaries for both planners.

`yandex_smoke_empty/` validates that the new approximate rover drive reaches the goal: 19.584 s, no collision. It uses historical empty-scene monitoring width and is not part of the responsive comparison. Original snapshots/logs remain local; source snapshots and raw numeric logs are archived here.

`../webots_interactive_pilot/` is the subsequent bounded DEVELOPMENT pilot. It has a separate protocol, measured trial archive and audits.
