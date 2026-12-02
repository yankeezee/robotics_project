# Archived scripted controls

The HuNavSim study uses interactive pedestrian trajectories as its primary evidence. These three earlier Webots cohorts use scripted trajectories and answer narrower questions. Each cohort keeps its own sampling unit, settings and outcome counts.

| Cohort | Run design | Purpose |
|---|---|---|
| [Fixed-speed release](fixed-speed/) | 8 blocks × 3 observation-release conditions × 2 planners, 48 runs | Isolate the effect of delaying the first observation while holding the crossing speed at 0.70 m/s and keeping the physical scene fixed. |
| [Physical visibility](physical-visibility/) | 12 blocks × 2 physical visibility conditions × 2 planners, 48 runs | Check the effect of an occluding surface of different visual height without changing its collision footprint. |
| [Crossing behavior](supporting-behavior/) | 6 blocks × 3 scripted crossing patterns × 2 planners, 36 runs | Archive the sensitivity to walking style in one geometry. |

The primary scripted control admits native target returns immediately or withholds them until an assigned time. The executable masking layer uses simulator truth to label those returns. The planner uses the resulting LiDAR tracks. The archive retains the unmodified scan and the dropped return indices.

## Reproduce the archived analyses

Extract each `*_raw.zip` beside a separate working directory. Every archive contains the executed source snapshot and its own `reproduce.txt`. The top-level plans, complete trial tables and logs distinguish calibration from the evaluated runs. [SHA-256 checksums](SHA256SUMS)

The archive release substitutes a generic account label in saved Windows paths. [Original archive checksums](ORIGINAL_SHA256SUMS)

With the fixed-speed archive extracted to `reveal`, run the following from this folder.

```sh
python timing-analysis/audit_reveal.py reveal/main-runs reveal_timing_audit.csv --pair-json reveal_command_comparison.json
python timing-analysis/summarize_reveal.py fixed-speed/frozen_reveal_plan.json reveal_timing_audit.csv reveal_paired_effects.json
```

In the release check, this reproduced the three archived analysis files byte for byte and verified 22,031 frames across all 48 controlled runs. Scripts require Python 3 and the plotting scripts additionally require Matplotlib.

[Original project proposal](initial-project-proposal.tex)

## Independent check of the primary HuNavSim trajectories

The independent verification script recomputes swept clearance from the robot and pedestrian positions, checks scan widths and counts, and pairs strategy contrasts within each frozen block. In the group case it also identifies the pedestrian that overlaps the rover, measures the rover's stationary time from recorded timestamps, and checks when that pedestrian last had a supported track. An all-no-return scan can retain valid scan shape.

```sh
python verify_hunav_runs.py ../study/runs independent-crossing-audit.json
python verify_hunav_runs.py ../study/oncoming-runs independent-oncoming-audit.json
```

The release passed this check for all 128 eligible trials and 45,767 recorded LiDAR frames. [Side-opening audit](independent-crossing-audit.json) · [Oncoming-group audit](independent-oncoming-audit.json)
