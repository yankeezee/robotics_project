# When does pedestrian prediction help?

Seven-minute defense script for the 25-slide ME4670J deck. The text below is meant to be spoken. Directions in brackets are silent cues. Start in Slide Show mode so the GIFs animate. Use slides 9, 17, and 21 for short visual excerpts. Advance through slide 19 after one sentence, and leave the references on screen for questions. The two speakers can hand over at slide 12 if presenting together.

## 0:00–0:48 · Slides 1–3 · Question and context

[Advance to the occlusion image on slide 2 and point to the screen.]

A delivery robot approaches a blind corner. A pedestrian steps out. Should the robot brake, move aside, or keep going? Prediction could give it time to react, but a LiDAR tracker needs observations before it can estimate where the person is moving.

We asked how much that forecast helps when the first observation arrives late, and whether a different maneuver can preserve progress. We compared controllers that use the latest measured pedestrian position with controllers that extrapolate its motion. Both use the same local planner. That lets us ask what changes when we give the robot a forecast.

## 0:48–1:31 · Slides 4–6 · Why these methods

[Point to the robot and planned path in each published example.]

Mora and colleagues showed how a robot can replan through a narrow doorway. Gravina and colleagues used model predictive control to avoid a moving person on a physical TIAGo robot. These studies motivated two pieces of our design: a geometric route through the known map and a local controller that considers where people could be by the time the robot gets there.

Our proposal compared reactive and predictive control under favorable sensing. Both completed all sixty runs. We kept that comparison and added occlusion to see where prediction stops helping.

## 1:31–2:16 · Slides 7–9 · First experiment in Webots

[Give the slide 9 GIF about five seconds.]

We followed three steps: first, isolate detection timing. Second, introduce pedestrians whose behavior responds to the scene. Third, add a passing maneuver and repeat the timing comparison.

Webots simulates the rover, its two-dimensional LiDAR, and the corridor. In the first experiment, we held the scripted pedestrian speed at zero point seven meters per second and delayed the first supported track by about four tenths of a second. The predictive controller’s mean minimum-clearance advantage fell from four point one centimeters to less than one millimeter. That gave us a reason to test tougher encounters.

## 2:16–3:01 · Slides 10–12 · HuNavSim and the passing problem

[Use slide 11 to distinguish the side-opening and oncoming layouts. Optional speaker handover at slide 12.]

HuNavSim generates pedestrian behavior through ROS 2. Webots still handles the rover and its sensors. The pedestrians can respond as the encounter evolves, so paired runs share initial conditions but can diverge once the robot acts.

Before adding passing, the rover reached the goal in all sixty-four side-opening trials. All sixty-four oncoming trials produced geometric overlap. Stopping in the corridor could still leave the robot in the pedestrian’s path. We kept the original controller as a baseline and tested two ways to start a side move: early yielding and forecast-triggered yielding.

## 3:01–4:16 · Slides 13–16 · Follow one recorded run

[On slide 13, point to the upper left, upper right, lower left, and lower right panels in that order.]

The dashed line is the A-star route. Green shows what the rover drove. At four point eight seconds, LiDAR picks up the pedestrian. The rover is still on its original route. The person is closing near the constriction, so at five point zero six seconds the rover selects the purple side point. It arrives at ten point seven five seconds and yields.

At fifteen point seven four seconds, the departure check releases the rover. It curves back toward the route and reaches the goal at thirty-two point two seconds.

[Advance through the trigger, ranking, and release diagrams.]

Side search is triggered by close clearance, a predicted conflict, or a closing pedestrian at a constriction. The controller checks eighteen approaches against the static map and compares rover and pedestrian positions at matching future times. To leave the side point, it checks the next three seconds of travel and requires one continuous second of clearance.

## 4:16–5:47 · Slides 17–21 · What changed in the results

[Give slide 17 about five seconds. On slide 21, give the two arms about seven seconds.]

The release rule made the biggest difference in the oncoming trials. Checking the entire remaining route left all twenty-four runs waiting until timeout. Checking only the next three seconds let all twenty-four reach the goal. Both groups had zero geometric overlaps.

We also repeated the scripted timing test with passing. Its clearance advantage still shrank as detection came later.

Finally, we ran eighteen controlled HuNavSim trials: three scene blocks, three controllers, and two detection timings. Within each pair, the delayed arm withheld the pedestrian returns for an extra zero point four four eight seconds. Without passing, neither timing reached a goal. Early side yielding with local release reached all three goals at each timing. Forecast-triggered passing reached two of three with native detection and zero of three after the delay.

Here is the same block we traced earlier. With native detection, the rover moves aside and finishes. After the delay, the controller never commits to a side point before overlap.

## 5:47–7:00 · Slides 22–25 · Conclusion and use

[On slide 22, point to the detection and release rows. Pause at the QR codes, then advance to the references.]

The forecast needs enough lead time for the rover to act. We saw that with scripted and responsive pedestrians. The release rule matters too: a successful yield still leaves the rover with a goal to reach.

Early side yielding with local release performed best in these corridor trials. A map-based slow zone can buy time before a person is detected. Once there is a track, a planner can use the forecast to compare candidate paths.

Our controlled HuNavSim pilot used three scene blocks, and all results came from simulation. The QR codes link to the project, the recorded runs, and the interactive demo. Thank you.
