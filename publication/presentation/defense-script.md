# Team 19's seven-minute defense

**Anastasiia Ianke, 0:00–3:20.** Research question, Webots scenarios, reactive baseline and logging.

**Sophia Olsson, 3:20–7:00.** Prediction, planner integration and paired analysis.

Use this script alongside the presentation. Brackets are silent cues. Let the audience look at the clips and figures briefly before advancing. Keep the references on screen for questions.

## 0:00–0:21 · Slide 1 · Anastasiia

Hi, we’re Anastasiia and Sophia from Team Nineteen. Imagine a delivery rover approaching a blind corner. By the time it sees someone coming, it has to decide quickly whether to stop or move aside. We wanted to know how much a forecast helps in that moment.

## 0:21–0:47 · Slide 2 · Anastasiia

[Point to the two scenes.]

On the left, someone comes out from the side. On the right, two people approach head-on. A screen can hide a person in either case. We measured how much room the rover left around people and whether it reached its goal.

## 0:47–1:10 · Slide 3 · Anastasiia

In Mora’s doorway experiment, the robot saw the pedestrian once it had a view of the corridor. That inspired our test. Keep the person’s speed and path fixed. Change when the rover can start tracking them.

## 1:10–1:29 · Slide 4 · Anastasiia

Gravina’s team showed how a physical robot can update its path as a person moves. The timing matters. Two paths can cross on a map if the robot and pedestrian get there at different times.

## 1:29–2:02 · Slide 5 · Anastasiia

Our proposal started with two controllers. The reactive one plans around where the person is right now. The predictive one also estimates where they’ll be in a moment. We gave both the same motion limits, and both finished every trial when we supplied positions directly from the simulator. The next question was what would happen if the rover had to find the person for itself.

## 2:02–2:28 · Slide 6 · Anastasiia

[Let the camera GIF play for a few seconds. Point out the two screen heights.]

This is the rover’s camera in Webots. The taller screen hides more of the approach. The controller tracks pedestrians with LiDAR. We log when it gets a usable track, how close it comes to the pedestrian, and whether it finishes.

## 2:28–2:53 · Slide 7 · Anastasiia

With normal detection, prediction gave the rover a few extra centimeters of clearance on average. A delay of less than half a second cut that gain by a factor of more than fifty. The person was walking exactly as before. The rover simply had less time to do something about it.

## 2:53–3:20 · Slide 8 · Anastasiia

Next we used HuNavSim so pedestrians could react to the scene and the rover. The side crossings went well. Head-on, every baseline run ended in overlap. The rover often stopped, but it was still taking up space where people needed to walk. Sophia will show how we tackled that.

## 3:20–4:03 · Slide 9 · Sophia

[Give the audience time to follow the four panels in order.]

Follow the green line. At first it stays close to the dashed A-star route. Then LiDAR picks up someone coming the other way. The rover sees a conflict at the narrowing and switches to the purple waypoint. It pulls aside and waits for the person to pass. Once the way out is clear, it curves back toward its original route and heads for the goal.

## 4:03–4:23 · Slide 10 · Sophia

The rover considers a detour if the gap is already small, if the person is on course to come too close, or if they’re closing in at a narrowing. Braking is enough when it leaves room for the person to cross.

## 4:23–4:45 · Slide 11 · Sophia

When it needs to move aside, the rover tries several points on both sides. It checks whether it can actually turn and drive there, then compares each approach with the pedestrian’s predicted motion. Among the feasible paths, it favors extra clearance and some progress toward the goal.

## 4:45–5:14 · Slide 12 · Sophia

[Point to the departure rule, then let the GIF play briefly.]

Getting out of the way was only half the problem. When we checked the entire remaining route, someone far ahead could keep the rover waiting until timeout. When we checked just the stretch it could drive next, every matched run finished. Neither rule had an overlap in that comparison. The improvement was that the rover could finally get going again.

## 5:14–5:30 · Slide 13 · Sophia

[Let the GIF play for a few seconds.]

We repeated the scripted crossing with passing enabled. Late detection still reduced the gap. A side move gives the rover another option, but the rover needs time to use it.

## 5:30–6:19 · Slide 14 · Sophia

[Point to each row as you describe it, then pause on the paired GIF.]

We tested each controller with normal detection and with a short delay. The original controller never made it through. Moving aside early and checking the local path worked every time. The forecast-triggered version went from reaching the goal in most trials to reaching it in none. The clip shows what happened. On the left the rover moves aside. On the right it sees the person later and runs out of time to choose a waypoint.

## 6:19–6:38 · Slide 15 · Sophia

Prediction helps when there’s time to act. In our narrow corridors, making space early worked more consistently. Checking the path just ahead let the rover get going again after yielding.

## 6:38–7:00 · Slides 16–17 · Sophia

For a delivery robot, a map can flag blind spots before LiDAR sees anyone. Once the rover has a track, it can use the forecast to compare maneuvers and keep checking as it rejoins. We tested this in simulation. The site has the recorded runs. Thank you.

[Advance to the references for questions.]
