# Team 19's seven-minute defense

**Anastasiia Ianke, 0:00–3:20.** Research question, Webots scenarios, reactive baseline and logging.

**Sophia Olsson, 3:20–7:00.** Prediction, planner integration and paired analysis.

The proposal describes the two roles without assigning names. The project history confirms the match. The sections are speaking assignments. Present in Slide Show mode and advance at the marked times. Bracketed directions are silent. Leave the references on screen for questions.

## 0:00–0:21 · Slide 1 · Anastasiia

Hi, we’re Anastasiia Ianke and Sophia Olsson, Team Nineteen. We studied a delivery rover that has to get past people in a shared corridor. Our question was simple: how much does a short motion forecast help when the rover only sees a person late?

## 0:21–0:47 · Slide 2 · Anastasiia

[Point to the two scenes.]

The screen can hide a person as they approach from the side or from the other end of the corridor. By the time the rover has enough LiDAR observations to estimate velocity, it may have very little room left to act. We measure the closest gap and whether it reaches its goal.

## 0:47–1:10 · Slide 3 · Anastasiia

Mora and colleagues showed this visibility problem in a physical doorway experiment. Their robot detected the person and replanned once it had a view of the corridor. We wanted to measure the effect of timing alone, so in our scripted test we kept the scene and walking speed fixed.

## 1:10–1:29 · Slide 4 · Anastasiia

Gravina and colleagues showed how a physical robot can update its local path using a pedestrian forecast. That motivated us to compare the rover’s position and the pedestrian’s position at the same future time along each candidate path.

## 1:29–2:02 · Slide 5 · Anastasiia

Our proposal compared two controllers with the same motion limits. The reactive baseline used the current pedestrian position. The predictive version estimated velocity from recent observations. Both completed all sixty initial trials when given simulator positions. That led us to test what happens when the robot has to build a track from LiDAR and can lose sight of people.

## 2:02–2:28 · Slide 6 · Anastasiia

[Let the camera GIF play for about four seconds.]

Webots simulates the rover and its LiDAR. These are frames from the rover’s camera with a low and a tall screen. The camera helps us see the encounter. The controller uses LiDAR. Our logs record the first supported track, the minimum gap, and how the run ends.

## 2:28–2:53 · Slide 7 · Anastasiia

Our first timing test used a scripted pedestrian moving at zero point seven meters per second. We delayed the first usable track by about four tenths of a second. The predictive planner’s average clearance gain over the reactive one fell from four point one centimeters to less than one millimeter.

## 2:53–3:20 · Slide 8 · Anastasiia

We then used HuNavSim to make pedestrians respond to the scene and the rover. Before adding a side maneuver, all sixty-four side-opening runs reached the goal. All sixty-four oncoming runs ended in geometric overlap. A stopped rover still occupied the passage. Sophia will explain how we made it move aside.

## 3:20–4:03 · Slide 9 · Sophia

[Point to the four panels in reading order.]

The dashed line is the A-star route through the static map. Green shows where the rover actually drove. At four point eight seconds it gets a usable track. At five point zero six it picks the purple side point because a pedestrian is closing near the constriction. It reaches the point at ten point seven five seconds. At fifteen point seven four the departure check releases it. The rover curves back toward the route and reaches the goal at thirty-two point two seconds.

## 4:03–4:23 · Slide 10 · Sophia

The rover considers a side path if the current or predicted gap is too small, or if an oncoming person is closing near a narrowing. For a crossing conflict it can brake when the forecast shows enough space for the person to pass.

## 4:23–4:45 · Slide 11 · Sophia

We sample nine targets on either side. Each approach respects the rover’s turning and speed limits. We reject paths that clip the map or come too close to a forecast pedestrian position at the same time. The score favors clearance and some forward progress.

## 4:45–5:14 · Slide 12 · Sophia

[Point to the release rule above the GIF.]

After moving aside, the rover checks the path it can travel in the next three seconds. It rejoins after that segment stays clear for one second. In a separate set of twenty-four matched cases, checking the whole remaining route produced twenty-four timeouts. The local check produced twenty-four goals. Both groups had zero geometric overlaps.

## 5:14–5:30 · Slide 13 · Sophia

[Let the GIF play for about four seconds.]

We repeated the scripted timing test with passing enabled. Late detection still reduced clearance. Adding a way to move aside did not recover the time lost before tracking.

## 5:30–6:19 · Slide 14 · Sophia

[Point to the table, then give the paired GIF about five seconds.]

In HuNavSim we tested three scene blocks with three controllers and two detection timings. Within each pair, the delayed arm withheld the pedestrian returns for an extra zero point four four eight seconds. The original controller reached zero of three goals at either timing. Early side yielding with local release reached all three at both timings. Forecast-triggered passing dropped from two of three to zero of three. In the example below, the delayed rover never commits to a side point before overlap.

## 6:19–6:38 · Slide 15 · Sophia

The consistent finding across these comparisons is that late detection leaves less time to act, even when the rover can move aside. The strongest result in our tested corridor was the improvement in goal attainment when we changed the release rule.

## 6:38–7:00 · Slides 16–17 · Sophia

In practice, the map can flag blind zones so the rover slows before it sees anyone. Timed checks help evaluate a side move once there is a track. A local check can release the rover back toward its goal. These are simulation results. Thank you.

[Advance to the references for questions.]
