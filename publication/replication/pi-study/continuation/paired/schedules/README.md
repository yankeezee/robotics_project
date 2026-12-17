# Paired response-delay replay

[Ten schedules](schedules.json) contain 105 positive integer delays each. Every value is the ceiling of a recorded end-to-end response time divided by the 32 ms physics step. The unit of indexing is an issued image request. The arrays have no scene labels, outcomes or policy-specific branches.

## Measured timing

Two earlier live sessions used one persistent SSH process each, at most one outstanding image request and a 192 ms request period. These figures cover the eight common pedestrian starts per session. The three extra static or empty checks in the first session are excluded.

| Earlier live series | rgb-live | rgb-edge-live |
|---|---:|---:|
| Image requests | 609 | 589 |
| Late replies | 106 (17.4%) | 111 (18.8%) |
| Unsent opportunities while busy | 136 | 148 |
| Round trip median / 95th / max, ms | 132.76 / 381.02 / 562.66 | 132.01 / 476.16 / 683.07 |
| Board median / 95th / max, ms | 111.07 / 119.63 / 165.28 | 111.25 / 121.34 / 161.62 |
| Vision median / 95th, ms | 109.33 / 117.58 | 109.54 / 119.52 |
| Board time outside vision median / 95th, ms | 1.78 / 2.19 | 1.78 / 2.23 |
| Round trip minus board timer median / 95th, ms | 19.94 / 270.12 | 19.45 / 359.37 |
| Round trips over 400 ms | 30 | 31 |

All 217 late replies had a measured board interval below 192 ms. The timers cover different intervals. The host starts timing before preparing the JPEG. The board starts after reading and decoding the request JSON and stops before writing the reply. Their difference includes host work, serialization, OS scheduling, transport, queueing and response handling. These logs do not identify SSH, Wi-Fi or processor frequency as the cause. The p95 values come from separate distributions.

Late replies occurred in 90 singletons and 8 runs of two in the first session, and 97 singletons and 7 runs of two in the second. Four image requests after a late one, the next considered reply was late in 42/100 and 44/106 comparisons. Four requests after an on-time one the corresponding figures were 60/477 and 60/451. Pearson correlations of the binary late flag at request lag four were 0.292 and 0.284. At lag one they were −0.119 and −0.157. All pairs lie within one trial. This exploratory recurrence motivated retaining order. Four requests do not correspond to a fixed wall-clock interval because the sender skips busy slots.

## Provenance and boundaries

Each input is `runs/<series>/<trial>/responses.jsonl` relative to the continuation directory. Input order is the trial order in `progress.jsonl`, checked against strictly increasing start times and board message IDs. The series have separate ID spaces. IDs include reset handshakes, which are excluded. The common starts are cross511, cross512, oncoming511 and oncoming512 with both rollout settings.

No single common trial contains 105 requests. The longest contains 86. We use 105 consecutive **image measurements** in session order per array. A boundary between starts is explicitly retained in this provenance, with no interpolation or generated delay for the reset. These are stitched request histories, not uninterrupted 20.16 s recordings. Each source row occurs at most once. The last 84 and 64 common requests respectively could not form another full array and were left out. A repeated schedule across controllers is an intentional block, not a new independent measurement.

| Array | First–last ID | Source rows in order, inclusive and one-based | Late in 105 | Sent / late if all 630 ticks run |
|---|---:|---|---:|---:|
| live01 | 251–356 | cross511-p0 1–78, cross511-p1 1–27 | 19 | 88 / 15 |
| live02 | 357–462 | cross511-p1 28–78, oncoming511-p1 1–54 | 16 | 89 / 12 |
| live03 | 463–569 | oncoming511-p1 55–71, oncoming511-p0 1–70, oncoming512-p0 1–18 | 15 | 86 / 13 |
| live04 | 570–675 | oncoming512-p0 19–76, oncoming512-p1 1–47 | 18 | 88 / 15 |
| live05 | 676–781 | oncoming512-p1 48–71, cross512-p1 1–81 | 22 | 83 / 16 |
| edge01 | 2–107 | cross511-p0 1–86, cross511-p1 1–19 | 16 | 86 / 13 |
| edge02 | 108–213 | cross511-p1 20–86, oncoming511-p1 1–38 | 15 | 90 / 11 |
| edge03 | 214–319 | oncoming511-p1 39–81, oncoming511-p0 1–62 | 23 | 83 / 17 |
| edge04 | 320–426 | oncoming511-p0 63–74, oncoming512-p0 1–15, oncoming512-p1 1–78 | 27 | 74 / 21 |
| edge05 | 427–533 | oncoming512-p1 79, cross512-p1 1–86, cross512-p0 1–18 | 16 | 89 / 14 |

SHA-256 of the eight common response files concatenated in acquisition order with CRLF normalized to LF.

- rgb-live `218d2989025deef36a5d7fc3295187d04bb05aebb4e285442bfbe1dfbeec1056`
- rgb-edge-live `afc51317b813d038b4ec9c53687ce00b40c61fc9b52347e8fa30a968c657548c`

## Scheduling contract

At the start of tick j, release a pending response due at j. Reject it if its lag exceeds six ticks. Next send at j divisible by six only when no request is pending. A busy tick consumes no delay entry. An accepted reply can still expire under the separate age-of-observation rule. A reply received at or after termination cannot command a completed run. The final column counts late designations for the sent requests regardless of whether a final response would be enacted.

The stored `lag_steps` matched `ceil(rtt / 0.032)` for 598/609 and 578/589 common requests. The live controller polled at simulator ticks with OS jitter, then drained pending messages at termination. For example rgb-live ID 699 recorded one tick at a terminal drain with RTT 306.39 ms. The rounded lag is ten and the reply was marked late. Using integer ticks from wall time reproduces every logged late flag across all 1,444 responses, including the three extra checks. It reproduces all 1,182 within-trial send intervals across the common starts. This does not imply identical application times at sub-tick precision.

## Fair controls

Cross the same scene and delay array with every policy. Treat each scene and array as a block. Compare cumulative late and missed requests on the common prefix and keep goal failures in the denominator. The virtual time axis follows the array even if the replay implementation memoizes identical images or waits on real hardware. Actual host runtime in such a run is not fresh latency data. A policy can change future observations, but it cannot select a different delay for the same request index.

A useful next design keeps capture, tracking and action selection on the Pi with a one-frame latest-only buffer and independent asynchronous telemetry. Preserve action expiry measured from image exposure through the end of each commanded physics interval. Compare the recorded round-trip schedules to fixed five-tick service, same-index board-only durations rounded up, and an order-shuffled control preserving the delay histogram. A direct fresh, uncached bench comparison must include capture age, transport and command publication. The board-only replay omits those costs. It is an optimistic diagnostic.

## Reproduction

Run from this directory. The first command verifies the saved arrays and prints source rows, checksums and statistics. The second regenerates only the JSON file.

```powershell
python -B build.py --check --sources --audit
python -B build.py
```

[Builder and event iterator](build.py) · [Earlier sender](../../transfer/camera.py) · [Edge sender](../../edge/camera.py)

After extraction the two input logs are available as `../../runs/rgb-live/progress.jsonl` and `../../runs/rgb-edge-live/progress.jsonl` relative to this directory.
