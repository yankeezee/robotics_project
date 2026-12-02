# Controlled first-detection delay in HuNavSim

Three tall-screen scenes from the independent-walker oncoming cohort each run six times. The controllers are the original predictive velocity sampler without an explicit side-yield policy, the early side trigger with local release, and the trajectory-ranked side policy. The matched observations are native admission and a hold of seven 64 ms steps from the first native scan frame with at least three actor-attributed beams. The beam locator is identical to the fixed-speed Webots control. The world, starting states, behavior trees, and 35 s deadline remain fixed within each block. HuNavSim actors can respond differently after the robot changes its motion.

The measured first supported track was delayed by 0.448 s in all nine comparisons. The baseline overlaps in all six runs. Early lateral yielding with local release reaches the goal in all six runs. Its median minimum gap changes from 26.1 cm with native detection to 23.5 cm with held detection. Trajectory-ranked passing reaches two of three goals under native detection. All three held trials overlap, with no side target selected. The small cohort tests sensitivity under matched HuNavSim scenes.

## Reproduce

Extract the original fixed-speed source snapshot to obtain `pedestrian_navigation/navigation/controlled_reveal.py` with the checksum in the frozen plan. From the publication directory, run `python passing/prepare_hunav_reveal.py study PATH_TO_CONTROLLED_REVEAL_PY PROJECT RUNS`. Use the Docker image and mounts in the [passing instructions](../conflict_results/) and execute `bash /study/run.sh hunav-reveal 4` with `STUDY_TREE=waypoints`.

Run `python passing/analyze_hunav_reveal.py RUNS/hunav-reveal OUTPUT`. The [archive](traces.zip) includes the case inputs, native and withheld beam-index logs, measurements, and timing traces. Extract it and supply its root to reproduce the summary and CSV.
