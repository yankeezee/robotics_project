# Additional HuNavSim paths for the Pi replay

The ten JSON files hold archived walker centre positions from the local **camera-only Webots study, Nav2 baseline**. Each file contains a single JSON array of [x, y] points in world metres. The initial rover is near (0, 0), facing +x. Array element j is sampled at j × 0.032 s. Source timestamps were checked at every sample. Extraction preserves all points, including rests and returns, without mirroring, trimming, rescaling or smoothing. Each JSON name identifies its family and seed. The seed number alone is ambiguous.

The earlier four Pi replays used the same field and frame convention. The new files were absent from those closed-loop Pi trials. They have appeared in the source navigation study and earlier offline analysis. These are additional replay cases, not unseen pedestrian populations or ten independent physical trials. In the source system HuNavSim responded to the **original** robot. During replay the walker follows recorded positions irrespective of the new controller.

## Time support

Use `points[min(j, len(points) - 1)]` for physics step j. Files end at the last measured sample. Additional time at a constant final position belongs to the replay protocol and is not observed walking. The final column is the maximum hold if a trial lasts 20.16 s. Earlier termination shortens or removes that interval. Some walks return close to the start, including cross514, which ends near (0.84, 0.07). Do not interpret that endpoint as evidence of a cleared route. Report whether a failure or minimum gap occurred during the held tail if it matters to an outcome.

| File stem | Original width, m | Points | Last recorded time, s | Max hold, s |
|---|---:|---:|---:|---:|
| cross514 | 2.4 | 382 | 12.192 | 7.968 |
| diagonal711 | 4.2 | 402 | 12.832 | 7.328 |
| diagonal712 | 4.2 | 375 | 11.968 | 8.192 |
| diagonal713 | 2.4 | 405 | 12.928 | 7.232 |
| diagonal714 | 2.4 | 386 | 12.320 | 7.840 |
| oncoming513 | 2.4 | 374 | 11.936 | 8.224 |
| oncoming514 | 2.4 | 371 | 11.840 | 8.320 |
| oncoming515 | 4.2 | 329 | 10.496 | 9.664 |
| oncoming516 | 4.2 | 337 | 10.752 | 9.408 |
| oncoming517 | 2.4 | 347 | 11.072 | 9.088 |

Original width describes the environment where the walk was generated. Replaying all cases in a common 4.2 m corridor changes the environment of six paths. The original HuNavSim agent radius is 0.20 m. A 0.30 m evaluation disc is a separate geometric convention. The new set has only one lateral crossing, four diagonal and five oncoming paths. Report by family and avoid claiming a balanced design.

## Identity and provenance

- [Manifest](manifest.csv) gives relative source paths, SHA-256 digests of the logs and JSON files, times, start and end coordinates, nominal speeds, original widths and agent radii.
- [Inventory](inventory.csv) covers all 17 main-layout Nav2 logs in output/mono/runs. Four earlier Pi paths, the previously used cross513 numerical case, the pilot and a 45 s oncoming log were excluded. The extracted logs match the SHA-256 source manifest, the original project checkout and the local Team19-Mono-HuNavSim ZIP byte for byte. Copies count once. Other controller branches and archives have different source configurations and are outside this selection.
- [Pairwise audit](pairwise.csv) covers the 45 pairs among the new paths and the 40 pairs with older Pi paths. None is a duplicate. There are only five distinct initial coordinates among the ten new paths. For paths sharing an initial position the first 12 samples match and the first difference occurs at 0.384 s. The closest two new pairs, oncoming513/515 and oncoming514/516, diverge by only about 1.9 cm by 0.992 s, 6 cm by 1.984 s and at most 14.1 cm over their shared recording. Oncoming517 also tracks the previous oncoming511 closely. Treat these as related starts when interpreting variability.

## Public replication

Run **python -B check_sources.py** from this folder after extracting the replication archives. This checks all 17 simulation trace hashes and compares every position in the 14 replay paths. The original **extract.py** is provenance code for the development checkout. Its original full upstream archive, workspace backup and source manifest are outside this release.
