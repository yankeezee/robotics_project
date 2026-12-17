# Motivation and related work

## How much time does a forecast leave the robot to act?

A pedestrian steps through a doorway into the path of a delivery robot. If the person will cross before the robot arrives, braking may waste time. If the person is coming straight towards the robot, braking in the middle of the passage can leave both on the same line. A forecast is useful only if it changes the command while the robot can still execute a better manoeuvre. A differential-drive base needs space to turn and move forward before it can create lateral separation.

Our original question was whether short-horizon prediction improves efficiency without increasing contact or close passes. In the first paired Webots experiment, both planners completed all 60 encounters with simulator-provided positions. The predictive planner showed no median travel-time advantage in any of the three encounter families. A shared speed limit and passing guidance may have reduced the scope for different decisions. That experiment did not isolate their effects. It did motivate a more specific question.

**At what point does a short motion forecast stop changing the outcome of an encounter, and when can a robot still turn that forecast into a pass with measurable clearance?**

We address three distinct sources of lost time. Before the first observation there is no track to extrapolate. After a missed observation, the controller has a past position but may be wrong about how the person moved. After a late reply, the controller may have made a suitable decision for a situation that has already changed. We vary these conditions separately and follow their effects through to the robot's motion. We report goal attainment, geometric overlap, timeout and body clearance separately. This follows the distinction between task performance and human experience in the evaluation guidelines of Francis et al. [1]. A measured gap alone cannot establish that a person felt comfortable.

## Planning with a visible pedestrian

The Dynamic Window Approach searches velocities reachable under the robot's motion constraints and considers whether it can stop along a candidate path [2]. Our planners borrow velocity sampling and short forward simulation. Their scoring and fallback rules vary across experiments, so the original method's admissibility conditions cannot be assumed. The controlled comparison changes one calculation inside a rollout. At a future time offset, the planner compares the simulated robot footprint with either the person's latest position or the position reached by continuing the estimated velocity for that same interval. Two paths can intersect on a map while the travellers pass through the intersection seconds apart.

Gravina et al. [3] combine a Dijkstra search over connected regions with local model predictive control (MPC). Their TIAGo uses LiDAR and RGB-D sensing, with Kalman-filtered estimates supporting constant-velocity forecasts. Trepella et al. [4] put social-force dynamics inside nonlinear MPC so candidate robot motion and pedestrian responses evolve together. These systems illustrate two different assumptions about people. The simpler constant-velocity model lets us change the forecast without changing the estimator or pedestrian script. It cannot anticipate a turn driven by intent or predict how a person will respond to a particular robot command. The final Raspberry Pi controller samples velocities and adds explicit passing rules. The separate MPC prototype has its own evidence.

## What the sensors can establish

In the doorway experiment of Mora et al. [5, Fig. 30], the robot detects a person after emerging from a room and replans around their personal space. Firoozi et al. [6] address the period before detection by computing regions that unseen agents could reach and incorporating those regions into constrained planning. Our fixed-speed LiDAR test controls when the first track becomes available. The later ideal-coordinate tests also vary first acquisition without changing the pedestrian's motion. These interventions measure the consequence of missing early evidence. The robot does not infer a hidden pedestrian's trajectory, and our approach-speed limit has no reachability guarantee.

Choi et al. [7] use a monocular image to identify a person, associate the detection with a planar laser scan, and mark a body model in a Nav2 costmap. With stationary people and a physical robot, they report mean minimum centre distances increasing from 0.499 to 0.739 m in the open environment and from 0.584 to 0.717 m in the narrow one. These are centre distances. Our later clearance metric subtracts the dimensions of both bodies. In our first closed-loop Webots reconstruction, no seed completed both navigation modes in either corridor. The apparent benefit in a narrow-corridor snapshot therefore did not establish a benefit in executed motion. This discrepancy led us to examine which laser returns had been associated with the person and what happened when a person moved away from an object.

The available physical prototype had a single RGB camera. Monocular localisation must recover scale from additional assumptions. Niu et al. [8] use calibration and a surveyed ground surface to recover foot and head locations. Our simpler projection assumes a level virtual camera, a flat floor and a visible lower edge of the person's bounding box. A cropped box can identify a person while failing to establish the contact point with the floor. We distinguish a usable position, evidence about the central strip and an unresolved view. The strip check depends on the uniform floor in Webots. On the separate physical camera recording, the view shifted during acquisition, so the forecasting analysis reports image errors in pixels. That recording provides no calibrated measure of passing clearance.

## Which pedestrian does the experiment test?

HuNavSim combines social-force motion with configurable reactions to a robot [9]. Its later version expands the behaviours that can be composed using behaviour trees [10]. We use interactive agents in the earlier Webots study and archived HuNavSim coordinates in the later timing tests. The latter design holds the walk fixed when comparing controller decisions. SocNavBench [11] similarly makes encounters repeatable through replay, using trajectories recorded from real people. Our replay trajectories came from a simulator. The original HuNavSim agent reacted to the original robot and cannot react again to the alternative controller.

The choice matters. In PEDS, Nguyen et al. [12] report that varying the pedestrian model can change the ranking of navigation policies. Chang et al. [13] distinguish contact caused by the robot's own movement from contact with a stationary robot under trajectory replay. A person following a fixed path can walk into a robot that has already stopped. We count that overlap and retain the motion trace. This makes the failure visible without assigning blame to the robot or assuming a real pedestrian would behave the same way.

Lateral positioning also has precedent. In a study with 42 participants, Shiba et al. [14] found that people rated an early lateral move favourably in a frontal hallway encounter. The blind-corner comparison produced no clear preference. We therefore separate oncoming and crossing encounters. Our tests concern the conditions for starting a turn, keeping the chosen side and resuming progress. They do not measure perceived politeness.

## From a planned command to an applied command

Real-time systems research distinguishes the execution time of one task from the age of information propagated through a chain of tasks [15]. Zhu et al. [16] compensate for delayed pedestrian observations and adapt speed and objective weights to risk in a corridor MPC simulation. Their main experiment uses fixed observation delays of 0, 0.3, 0.6 and 1.0 s. Ji and Li [17] adjust computation across perception and planning to meet a cycle budget. These studies motivate measuring timing alongside navigation outcomes.

We ask a narrower question about an already computed command. Should a reply that missed its 192 ms slot still influence the wheels? We replay measured delay sequences across controllers. Each run renders its own images as the robot moves, and an outstanding request blocks the next transmission. A reply received at 224 ms can still support at most five 32 ms physics steps if its evidence was fresh at capture. An older supporting observation can shorten that interval. Comparing the strict and age-only modes isolates the revised expiry rule. Comparing age-only and adaptive control tests the combined effect of edge handling and side commitment. It cannot separate those two behaviours. The matched replay estimates consequences under specified schedules. Separate uncached runs measure observed wall-clock performance.

## Contribution and limits

The contribution is a sequence of paired tests that locates where a forecast loses practical value. In the controlled first-acquisition experiment, prediction added 28 finishes over a fixed rollout with continuous visibility and seven with 1.152 s of nominal lead. All 60 starts still reached the first observation in the latter condition. The reduction therefore occurred even when every trial had an opportunity to use a measurement. The nominal event differs by encounter family, so 1.152 s is a test setting and has no universal meaning as time to collision.

The hardware-in-the-loop tests expose a second limit. On ten additional simulated paths under two delay schedules, adaptive control finished 15 of 20 runs and the original controller finished 10. All seven gains occurred on oncoming paths. Two previous successes were lost elsewhere. Requiring a finish under both schedules gave six paths versus three. Requiring at least 5 cm clearance on both finishes reduced the result to three paths for each controller, and at 20 cm each retained only one. The evidence supports a change in the ability to keep moving through these encounters. It gives little basis for a claim of reliably wider passing.

As a point of comparison, the RESONATE preprint [18] reports 320 physical trials with independent trajectory measurements and participant assessments. Our executed motions occurred in Webots. The Raspberry Pi supplied computation and a separate camera recording. A test of physical passing would require independent robot and pedestrian poses, calibrated camera geometry, measured actuator response and an evaluation protocol for human participants. The next controlled comparison should independently switch edge handling and side commitment while holding the expiry rule fixed, then repeat the same starts with pedestrians that can respond to the robot.

## Evidence table

| Question | Relevant prior evidence | Team 19 comparison | Limit on interpretation |
|---|---|---|---|
| Does prediction change the command? | Reachable velocity search [2] and online predictive planning [3, 4] | Hold the pedestrian position fixed or advance it within the same candidate rollout | A separate speed or passing rule can still use velocity |
| Can the robot act before it sees anyone? | Doorway replanning [5] and reachable sets for hidden agents [6] | Change the first observation at fixed pedestrian motion and test slowing separately | Controlled release does not model every physical occlusion |
| Where is the person? | Camera and laser association [7] and monocular ground geometry [8] | Compare centre estimates, planned paths and executed clearances separately | Pixel errors do not establish distances in metres |
| Will the person yield? | Reactive agents [9, 10], replay [11] and sensitivity to pedestrian models [12, 13] | Use interactive simulation for behaviour and fixed paths for timing comparisons | Replaying a walk removes reciprocal adaptation |
| Should the robot pass or wait? | Human preference depends on encounter geometry [14] | Compare oncoming, diagonal and crossing outcomes, including stalled trials | Clearance and completion do not measure comfort |
| Is a late command useful? | Data age [15], delay compensation [16] and computation scheduling [17] | Replay identical delay sequences, change acceptance, then change manoeuvre logic | The age-only comparison covers one schedule per path |
| Does the result transfer? | Physical trials and participant assessments [18] | Run perception and control on the Pi with simulated images and wheels | Physical braking and pedestrian response remain untested |

## References

[1] A. Francis, C. Pérez-D’Arpino, C. Li, et al. Principles and guidelines for evaluating social robot navigation algorithms. ACM Transactions on Human-Robot Interaction, 14(2), Article 34, 2025. https://doi.org/10.1145/3700599

[2] D. Fox, W. Burgard and S. Thrun. The dynamic window approach to collision avoidance. IEEE Robotics & Automation Magazine, 4(1), 23–33, 1997. https://doi.org/10.1109/100.580977

[3] G. Gravina, F. D’Orazio, M. Cipriano, T. Belvedere and G. Oriolo. Crowd navigation in a multi-room environment: a model predictive control framework for mobile robots. Frontiers in Robotics and AI, 13, 1812386, 2026. https://doi.org/10.3389/frobt.2026.1812386

[4] S. Trepella, A. Ostuni, M. Martini, P. Pueyo, N. Pérez-Higueras, M. Chiaberge, F. Caballero and L. Merino. Navigating the crowd: non-linear MPC with social forces dynamics for human-aware robot navigation. IROS 2026, accepted manuscript. https://arxiv.org/abs/2607.10374

[5] A. Mora, A. Prados, A. Mendez, R. Barber and S. Garrido. Sensor fusion for social navigation on a mobile robot based on Fast Marching Square and Gaussian Mixture Model. Sensors, 22(22), 8728, 2022. https://doi.org/10.3390/s22228728

[6] R. Firoozi, A. Mir, G. Sznaier Camps and M. Schwager. OA-MPC: Occlusion-aware MPC for guaranteed safe robot navigation with unseen dynamic obstacles. IEEE Transactions on Control Systems Technology, 33(3), 2025. https://doi.org/10.1109/TCST.2024.3520462

[7] W. Choi, J. H. Bong and S. Jeong. Human-aware costmap generation using camera–LiDAR fusion for mobile robot navigation. Sensors, 26(21), 7046, 2026. https://doi.org/10.3390/s26217046

[8] Y. Niu, Z. Xu, E. Xu, G. Li, Y. Huo and W. Sun. Monocular pedestrian 3D localization for social distance monitoring. Sensors, 21(17), 5908, 2021. https://doi.org/10.3390/s21175908

[9] N. Pérez-Higueras, R. Otero, F. Caballero and L. Merino. HuNavSim: A ROS 2 human navigation simulator for benchmarking human-aware robot navigation. IEEE Robotics and Automation Letters, 8(11), 7130–7137, 2023. https://doi.org/10.1109/LRA.2023.3316072

[10] M. Escudero-Jiménez, N. Pérez-Higueras, A. Martínez-Silva, F. Caballero and L. Merino. HuNavSim 2.0: An enhanced human navigation simulator for human-aware robot navigation. ROBOT 2025: Advances in Robotics, LNNS 2044, 340–352. Springer, 2027, first published online 2 September 2026. https://doi.org/10.1007/978-3-032-30156-7_25

[11] A. Biswas, A. Wang, G. Silvera, A. Steinfeld and H. Admoni. SocNavBench: A grounded simulation testing framework for evaluating social navigation. ACM Transactions on Human-Robot Interaction, 11(3), Article 26, 2022. https://doi.org/10.1145/3476413

[12] D. T. Nguyen, V. Shcherbyna, A. Do Duc, Z. Shen and L. Kästner. PEDS: Closed-loop benchmarking of social navigation across pedestrian behavior models. IEEE Robotics and Automation Letters, accepted manuscript, 2026. https://arena-rosnav.org/pedsral26/

[13] Y.-J. Chang, W.-H. Cheng and H.-H. Liu. Adding navigation layers does not monotonically improve safety: a simulation ablation with scripted and recorded pedestrians. Frontiers in Robotics and AI, 13, 1973389, 2026. https://doi.org/10.3389/frobt.2026.1973389

[14] A. Shiba, M. Obata, N. Kau, Z. Beck, R. Shah, M. Sudano and S. Lee. Look further: Socially-compliant navigation system in residential buildings. ACM/IEEE International Conference on Human-Robot Interaction, 2025. https://doi.org/10.1109/HRI61500.2025.10973828

[15] M. Günzel, H. Teper, K.-H. Chen, G. von der Brüggen and J.-J. Chen. On the equivalence of maximum reaction time and maximum data age for cause-effect chains. 35th Euromicro Conference on Real-Time Systems, Article 10, 2023. https://doi.org/10.4230/LIPIcs.ECRTS.2023.10

[16] N. Zhu, J. Luo, Y. Pan, Y. Geng, H. Cui and Z. Yang. Delay-aware risk-adaptive model predictive control for delivery robot navigation in pedestrian corridors. Actuators, 15(11), 562, 2026. https://doi.org/10.3390/act15110562

[17] H. Ji and Y. Li. LATNAV: A latency-aware real-time navigation framework for robots in dynamic human environments. Mathematics, 14(22), 4122, 2026. https://doi.org/10.3390/math14224122

[18] S. Trepella, A. Ostuni, M. Martini, I. Borgini and M. Chiaberge. RESONATE: A real social navigation testbed for autonomous service robots. Preprint, arXiv:2611.02937, 2026. https://arxiv.org/abs/2611.02937
