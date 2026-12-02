(() => {
  "use strict";

  const $ = id => document.getElementById(`play-${id}`);
  const canvas = $("map");
  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  const world = { width: 8.6, half: 1.65 };
  const robotRadius = 0.28;
  const personRadius = 0.21;
  const desiredGap = 0.20;
  const decisionGap = 0.30;
  const range = 4;
  const maneuverTime = 6;
  const rolloutStep = 0.10;
  const cruise = 0.56;
  const slowSpeed = 0.23;
  const acceleration = 0.72;
  const goal = { x: 7.94, y: 0 };
  const origin = { x: 0.68, y: 0, yaw: 0, speed: 0 };
  const colors = {
    wall: "#385666", grid: "#254150", mint: "#78ebc6", pink: "#f28da5",
    amber: "#ffc278", orange: "#fc9164", neutral: "#9bb4c2", white: "#e1edf0"
  };
  const scenes = {
    corner: {
      tip: "Start tucked behind the screen. Wait, then move up across the dashed route.",
      person: { x: 3.78, y: -1.31 },
      rectangles: [{ x: 2.85, y: -1.16, w: 0.68, h: 0.77 }],
      occluder: true,
      speedZone: [1.32, 4.22]
    },
    headOn: {
      tip: "Move left toward the robot to see it compare lateral approaches before the narrowing.",
      person: { x: 4.44, y: 0 },
      rectangles: [{ x: 3.25, y: 0.94, w: 1.17, h: 0.71 }, { x: 3.5, y: -1.65, w: 1.1, h: 0.59 }],
      constriction: [3.25, 4.60]
    },
    away: {
      tip: "Move right along the upper lane. A visible pedestrian can leave the route clear.",
      person: { x: 3.18, y: 0.85 },
      rectangles: [{ x: 4.24, y: -1.65, w: 1.05, h: 0.44 }]
    }
  };
  const keys = new Map([
    ["arrowup", "up"], ["w", "up"], ["arrowdown", "down"], ["s", "down"],
    ["arrowleft", "left"], ["a", "left"], ["arrowright", "right"], ["d", "right"]
  ]);
  const directions = { up: [0, 1], down: [0, -1], left: [-1, 0], right: [1, 0] };
  const inputs = new Map();
  const buttons = [...document.querySelectorAll(".play-pad button")];
  const labels = {
    ready: ["Ready", "Start the simulation or move the pedestrian."],
    cruise: ["Following route", "The observed motion leaves enough space to continue."],
    untracked: ["Following route", "The robot has no pedestrian track to forecast."],
    slow: ["Slowing at opening", "The map marks a blind approach where the speed cap applies."],
    brake: ["Braking", "Continuing would close the gap. Slowing leaves room to yield."],
    yield: ["Moving aside", "This approach has the best score among the feasible paths."],
    hold: ["Waiting off route", "The robot checks the next three seconds before moving back."],
    rejoin: ["Rejoining", "The local route has stayed clear for one second."],
    blocked: ["No feasible side path", "The robot brakes because the candidate approaches fail a clearance or reachability check."],
    goal: ["Goal reached", "Reset or choose another scene to try a different encounter."],
    contact: ["Contact", "The simulated footprints touch. Try changing when you approach or when you step out."],
    timeout: ["Time limit reached", "The robot has 40 seconds to reach the goal. Reset to try a different encounter."]
  };

  let state;
  let view;
  let lastFrame;
  let lastDraw = 0;
  let dragPointer = null;
  const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const moveToward = (x, y, limit) => clamp(y, x - limit, x + limit);
  const wrappingAngle = angle => Math.atan2(Math.sin(angle), Math.cos(angle));

  function reset() {
    const scene = scenes[$("scene").value];
    inputs.clear();
    dragPointer = null;
    state = {
      scene, robot: { ...origin }, person: { ...scene.person }, time: 0, history: [],
      robotTrail: [origin], personTrail: [scene.person], mode: "route", decision: "ready",
      planAt: 0, trailAt: 0, active: false, outcome: "", minGap: Infinity,
      target: null, rejoinTarget: null, track: null, trackState: "No track",
      candidates: [], aim: null, clearSince: null
    };
    $("slow").disabled = !scene.speedZone;
    $("scene-help").textContent = scene.tip;
    updateUi();
    draw();
  }

  function viewForCanvas() {
    const box = canvas.getBoundingClientRect();
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(1, Math.round(box.width * pixelRatio));
    const height = Math.max(1, Math.round(box.height * pixelRatio));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const scale = Math.min((box.width - 22) / world.width, (box.height - 32) / (world.half * 2));
    return { box, scale, pixelRatio,
      left: (box.width - scale * world.width) / 2,
      center: box.height / 2 };
  }

  function inFreeSpace(point, radius) {
    if (point.x < radius || point.x > world.width - radius || Math.abs(point.y) > world.half - radius) {
      return false;
    }
    return state.scene.rectangles.every(rect => {
      const nearestX = clamp(point.x, rect.x, rect.x + rect.w);
      const nearestY = clamp(point.y, rect.y, rect.y + rect.h);
      return Math.hypot(point.x - nearestX, point.y - nearestY) >= radius;
    });
  }

  function blockedLine(from, to) {
    return state.scene.rectangles.some(rect => {
      let start = 0;
      let end = 1;
      for (const [pos, delta, low, high] of [
        [from.x, to.x - from.x, rect.x, rect.x + rect.w],
        [from.y, to.y - from.y, rect.y, rect.y + rect.h]
      ]) {
        if (Math.abs(delta) < 1e-8) {
          if (pos < low || pos > high) return false;
        } else {
          const first = (low - pos) / delta;
          const last = (high - pos) / delta;
          start = Math.max(start, Math.min(first, last));
          end = Math.min(end, Math.max(first, last));
          if (start > end) return false;
        }
      }
      return true;
    });
  }

  function observe() {
    const { robot, person, time } = state;
    const dx = person.x - robot.x;
    const dy = person.y - robot.y;
    const screened = blockedLine(robot, person);
    if (Math.hypot(dx, dy) > range || dx * Math.cos(robot.yaw) + dy * Math.sin(robot.yaw) < -0.12 ||
        screened) {
      state.history = [];
      state.track = null;
      state.trackState = screened ? "Screen blocks view" : "Outside lidar view";
      return;
    }
    state.history.push({ ...person, time });
    state.history = state.history.filter(point => time - point.time <= 0.64);
    const first = state.history[0];
    const duration = time - first.time;
    const ready = duration >= 0.24;
    const vx = ready ? (person.x - first.x) / duration : 0;
    const vy = ready ? (person.y - first.y) / duration : 0;
    state.track = { ...person, vx, vy, ready };
    state.trackState = ready ? "Tracked" : "Acquiring motion";
  }

  function advance(pose, target, dt, maxSpeed) {
    const remaining = target ? distance(pose, target) : 0;
    let turn = 0;
    let wanted = 0;
    if (remaining > 0.075) {
      const angle = wrappingAngle(Math.atan2(target.y - pose.y, target.x - pose.x) - pose.yaw);
      turn = clamp(angle * 2.7, -2.7, 2.7);
      wanted = Math.min(maxSpeed, Math.sqrt(2 * acceleration * Math.max(0, remaining - 0.05))) *
               Math.max(0, Math.cos(angle)) ** 4;
    }
    const speed = moveToward(pose.speed, wanted, acceleration * dt);
    const yaw = wrappingAngle(pose.yaw + turn * dt);
    return { x: pose.x + Math.cos(yaw) * speed * dt, y: pose.y + Math.sin(yaw) * speed * dt, yaw, speed };
  }

  function rollout(target, seconds, maxSpeed = cruise) {
    const path = [state.robot];
    for (let i = 1; i <= Math.round(seconds / rolloutStep); i++) {
      path.push(advance(path[i - 1], target, rolloutStep, maxSpeed));
    }
    return path;
  }

  function clearance(path, track) {
    if (!track) return Infinity;
    let smallest = Infinity;
    let previous;
    path.forEach((point, index) => {
      const time = index * rolloutStep;
      const x = point.x - track.x - track.vx * time;
      const y = point.y - track.y - track.vy * time;
      if (previous) {
        const dx = x - previous.x;
        const dy = y - previous.y;
        const length2 = dx * dx + dy * dy;
        const fraction = length2 ? clamp(-(previous.x * dx + previous.y * dy) / length2, 0, 1) : 0;
        smallest = Math.min(smallest, Math.hypot(previous.x + fraction * dx, previous.y + fraction * dy));
      }
      previous = { x, y };
    });
    return smallest - robotRadius - personRadius;
  }

  function rankApproaches(track, currentGap) {
    const choices = [];
    for (const side of [-1, 1]) {
      for (let i = 0; i < 9; i++) {
        const forward = 1.60 - 0.25 * i;
        const target = { x: state.robot.x + forward, y: 1.045 * side };
        const path = rollout(target, maneuverTime);
        const gap = clearance(path, track);
        const reached = distance(path[path.length - 1], target) < 0.14;
        const valid = inFreeSpace(target, robotRadius + 0.10) &&
          path.every(point => inFreeSpace(point, robotRadius + 0.10));
        const status = !valid || !reached ? "map" : gap < clamp(currentGap, 0, desiredGap) - 1e-6 ? "pedestrian" : "valid";
        const score = Math.min(gap, 1) + 0.25 * forward;
        choices.push({ target, path, status, score });
      }
    }
    return choices;
  }

  function routeSpeed() {
    const zone = state.scene.speedZone;
    return $("slow").checked && zone && state.mode === "route" &&
      state.robot.x >= zone[0] && state.robot.x <= zone[1] ? slowSpeed : cruise;
  }

  function decide() {
    const { track, robot } = state;
    const speed = routeSpeed();
    state.driveTo = null;
    if (state.mode === "aside") {
      if (distance(robot, state.target) <= 0.13) {
        state.mode = "hold";
        state.clearSince = null;
      } else {
        const nextGap = clearance(rollout(state.target, 1.30), track);
        const stoppedGap = clearance(rollout(null, 1.30), track);
        state.decision = nextGap < 0.12 && stoppedGap > nextGap ? "brake" : "yield";
        state.driveTo = state.decision === "yield" ? state.target : null;
        return;
      }
    }
    if (state.mode === "hold") {
      state.decision = "hold";
      const release = [0.75, 0.40, 0, -0.35].map(dx => ({
        x: clamp(robot.x + dx, robotRadius + 0.04, goal.x), y: 0
      })).find(target => {
        const path = rollout(target, 3);
        return path.every(point => inFreeSpace(point, robotRadius + 0.03)) &&
          clearance(path, track) >= decisionGap;
      });
      if (release) {
        state.clearSince ??= state.time;
        if (state.time - state.clearSince >= 1) {
          state.mode = "rejoin";
          state.rejoinTarget = release;
        }
      } else {
        state.clearSince = null;
      }
      if (state.mode === "hold") return;
    }
    if (state.mode === "rejoin" && Math.abs(robot.y) < 0.14) {
      state.mode = "route";
      state.candidates = [];
      state.target = null;
      state.rejoinTarget = null;
    }
    const waypoint = state.rejoinTarget || goal;
    if (!track) {
      state.decision = state.mode === "rejoin" ? "rejoin" : speed < cruise ? "slow" : "untracked";
      state.driveTo = waypoint;
      return;
    }
    const currentGap = distance(robot, track) - robotRadius - personRadius;
    const directGap = clearance(rollout(waypoint, maneuverTime, speed), track);
    const brakeGap = clearance(rollout(null, maneuverTime), track);
    const constriction = state.scene.constriction;
    const ahead = track.x - robot.x;
    const oncoming = constriction && robot.x < constriction[1] && track.x > constriction[0] - 0.35 &&
      ahead > 0 && ahead <= maneuverTime * (cruise - track.vx) && track.vx < -0.10 &&
      Math.abs(track.y) < 0.95;
    if (state.mode !== "rejoin") state.candidates = [];
    if (directGap >= decisionGap && currentGap >= desiredGap && !oncoming) {
      state.decision = state.mode === "rejoin" ? "rejoin" : speed < cruise ? "slow" : "cruise";
      state.driveTo = waypoint;
      return;
    }
    if (state.mode === "rejoin" || (!oncoming && brakeGap >= decisionGap)) {
      state.decision = "brake";
      return;
    }
    state.candidates = rankApproaches(track, currentGap);
    const best = state.candidates.reduce((winner, candidate) =>
      candidate.status === "valid" && (!winner || candidate.score > winner.score) ? candidate : winner, null);
    if (!best) {
      state.decision = "blocked";
      return;
    }
    state.mode = "aside";
    state.target = best.target;
    state.driveTo = best.target;
    state.decision = "yield";
  }

  function movePerson(dt) {
    const { person, aim } = state;
    let dx = 0;
    let dy = 0;
    for (const direction of new Set(inputs.values())) {
      dx += directions[direction][0];
      dy += directions[direction][1];
    }
    if (aim && !inputs.size) {
      dx = aim.x - person.x;
      dy = aim.y - person.y;
      if (Math.hypot(dx, dy) < 0.065) {
        state.aim = null;
        return;
      }
    }
    const length = Math.hypot(dx, dy);
    if (!length) return;
    const step = Math.min(dt * 0.90, length);
    const movedX = { x: person.x + dx / length * step, y: person.y };
    if (inFreeSpace(movedX, personRadius)) person.x = movedX.x;
    const movedY = { x: person.x, y: person.y + dy / length * step };
    if (inFreeSpace(movedY, personRadius)) person.y = movedY.y;
  }

  function step(dt) {
    state.time += dt;
    movePerson(dt);
    if (state.time >= state.planAt) {
      observe();
      decide();
      state.planAt = state.time + 0.08;
    }
    const proposed = advance(state.robot, state.driveTo, dt, routeSpeed());
    if (inFreeSpace(proposed, robotRadius + 0.015)) state.robot = proposed;
    else state.robot = { ...state.robot, yaw: proposed.yaw, speed: 0 };
    if (state.time >= state.trailAt) {
      state.robotTrail.push({ ...state.robot });
      state.personTrail.push({ ...state.person });
      if (state.robotTrail.length > 255) {
        state.robotTrail.shift();
        state.personTrail.shift();
      }
      state.trailAt = state.time + 0.13;
    }
    const gap = distance(state.robot, state.person) - robotRadius - personRadius;
    state.minGap = Math.min(state.minGap, gap);
    if (gap <= 0 || distance(state.robot, goal) < 0.15 || state.time >= 40) {
      state.outcome = gap <= 0 ? "contact" : distance(state.robot, goal) < 0.15 ? "goal" : "timeout";
      state.decision = state.outcome;
      state.active = false;
      state.aim = null;
      inputs.clear();
    }
  }

  function screen(point) {
    return [view.left + point.x * view.scale, view.center - point.y * view.scale];
  }

  function line(points, color, width = 1, dash = []) {
    if (points.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(...screen(points[0]));
    for (const point of points.slice(1)) ctx.lineTo(...screen(point));
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function icon(point, radius, stroke, fill) {
    const [x, y] = screen(point);
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, Math.PI * 2);
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1.6;
    ctx.stroke();
  }

  function tag(point, text, color, offset = 0) {
    const [x, y] = screen(point);
    ctx.font = "600 11px Segoe UI, sans-serif";
    ctx.textAlign = "center";
    ctx.fillStyle = color;
    ctx.fillText(text, x, y + offset);
  }

  function draw() {
    view = viewForCanvas();
    const { box, pixelRatio, scale } = view;
    ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
    ctx.fillStyle = "#102633";
    ctx.fillRect(0, 0, box.width, box.height);
    if (scale <= 0) return;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    for (let x = 0; x < world.width; x++) {
      line([{ x, y: -world.half }, { x, y: world.half }], colors.grid);
    }
    for (let y = -1; y <= 1; y++) line([{ x: 0, y }, { x: world.width, y }], colors.grid);
    for (const y of [-world.half, world.half]) line([{ x: 0, y }, { x: world.width, y }], colors.wall, 2);
    const zone = state.scene.speedZone;
    if (zone && $("slow").checked) {
      const [x, y] = screen({ x: zone[0], y: world.half });
      ctx.fillStyle = "#0077662b";
      ctx.fillRect(x, y, (zone[1] - zone[0]) * scale, world.half * 2 * scale);
      tag({ x: (zone[0] + zone[1]) / 2, y: -world.half }, "Slow zone", colors.mint, -7);
    }
    for (const rect of state.scene.rectangles) {
      const [x, y] = screen({ x: rect.x, y: rect.y + rect.h });
      ctx.fillStyle = colors.wall;
      ctx.fillRect(x, y, rect.w * scale, rect.h * scale);
      ctx.strokeStyle = colors.neutral;
      ctx.lineWidth = 1;
      ctx.strokeRect(x, y, rect.w * scale, rect.h * scale);
    }
    if (state.scene.occluder) tag({ x: 3.19, y: -0.77 }, "Screen", colors.white, 3);
    line([origin, goal], "#82a4b77a", 1.3, [5, 6]);
    if (state.rejoinTarget) line([state.robot, state.rejoinTarget, goal], "#78ebc6a0", 1.4, [5, 5]);
    line(state.robotTrail, colors.mint, 2);
    line(state.personTrail, colors.pink, 1.6, [4, 3]);
    if ($("candidates").checked) {
      for (const candidate of state.candidates) {
        if (candidate.target === state.target) {
          line(candidate.path, colors.mint, 3);
        } else if (candidate.status !== "map") {
          const color = candidate.status === "valid" ? "#98bcc39a" : "#fc91649d";
          line(candidate.path, color, 1.1, [4, 4]);
        }
        icon(candidate.target, 2.25, candidate.status === "pedestrian" ? colors.orange : "#9bb4c275");
      }
    }
    if (state.target) {
      icon(state.target, Math.max(5, scale * 0.105), colors.mint, "#00776699");
      tag(state.target, "Selected", colors.mint, state.target.y > 0 ? -8 : 13);
    }
    const { track, person, robot, aim } = state;
    if (track) {
      line([robot, track], "#ffc27872", 1.1, [3, 5]);
      const future = [0, 2, 4, 6].map(t => ({
        x: track.x + track.vx * t,
        y: track.y + track.vy * t
      }));
      if (distance(future[0], future[3]) > 0.08) {
        ctx.save();
        ctx.beginPath();
        ctx.rect(view.left, view.center - world.half * scale, world.width * scale, 2 * world.half * scale);
        ctx.clip();
        line(future, colors.amber, 1.8, [6, 4]);
        for (const point of future.slice(1)) icon(point, 2.7, colors.amber, "#102633");
        ctx.restore();
      }
      icon(track, Math.max(7, scale * personRadius + 3), colors.amber);
    } else {
      line([robot, person], "#869ca66b", 1, [3, 6]);
    }
    if (aim) {
      line([person, aim], "#f28da580", 1, [2, 5]);
      icon(aim, 4, colors.pink);
    }
    icon(goal, Math.max(5, scale * 0.14), colors.mint, "#173d41");
    tag(goal, "Goal", colors.mint, -13);
    icon(person, Math.max(6, scale * personRadius), colors.pink, "#9a3e61");
    tag(person, "You", colors.pink, -Math.max(9, scale * personRadius + 6));
    icon(robot, Math.max(7, scale * robotRadius), colors.mint, "#176854");
    line([robot, { x: robot.x + Math.cos(robot.yaw) * robotRadius, y: robot.y + Math.sin(robot.yaw) * robotRadius }], colors.mint, 2);
    tag(robot, "Robot", colors.mint, -Math.max(11, scale * robotRadius + 6));
    if (box.width < 620) {
      ctx.font = "650 11px Segoe UI, sans-serif";
      ctx.textAlign = "left";
      ctx.fillStyle = colors.white;
      ctx.fillText(labels[state.decision][0], 12, box.height - 7);
    }
  }

  function changeText(node, value) {
    if (node.textContent !== value) node.textContent = value;
  }

  function updateUi() {
    const [title, reason] = labels[state.decision];
    changeText($("decision"), title);
    changeText($("reason"), reason);
    changeText($("track"), state.trackState);
    changeText($("gap"), Number.isFinite(state.minGap) ? `${state.minGap.toFixed(2)} m` : "—");
    changeText($("time"), `${state.time.toFixed(1)} s`);
    const feasible = state.candidates.filter(candidate => candidate.status === "valid").length;
    changeText($("ranking"), state.candidates.length ? `${feasible} of ${state.candidates.length} feasible` : "—");
    const run = $("run");
    changeText(run, state.outcome ? "Run again" : state.active ? "Pause" : state.time ? "Resume" : "Start");
    run.setAttribute("aria-pressed", String(state.active));
    for (const button of buttons) {
      button.toggleAttribute("data-active", [...inputs.values()].includes(button.dataset.direction));
    }
  }

  function frame(now) {
    const elapsed = lastFrame ? Math.min((now - lastFrame) / 1000, 0.05) : 0;
    lastFrame = now;
    if (state.active && elapsed) {
      const pieces = Math.ceil(elapsed / 0.016);
      for (let i = 0; i < pieces && state.active; i++) step(elapsed / pieces);
      if (now - lastDraw >= 28 || !state.active) {
        draw();
        updateUi();
        lastDraw = now;
      }
    }
    requestAnimationFrame(frame);
  }

  function start() {
    if (state.outcome) reset();
    state.active = true;
    updateUi();
  }

  $("scene").addEventListener("change", reset);
  $("reset").addEventListener("click", reset);
  $("run").addEventListener("click", () => {
    if (!state.active) start();
    else {
      state.active = false;
      inputs.clear();
      updateUi();
    }
  });
  for (const id of ["candidates", "slow"]) $(id).addEventListener("change", draw);
  window.addEventListener("resize", draw);
  window.addEventListener("blur", () => {
    inputs.clear();
    updateUi();
  });

  function inputDown(id, direction) {
    if (!state.active) start();
    state.aim = null;
    inputs.set(id, direction);
    updateUi();
  }

  function inputUp(id) {
    inputs.delete(id);
    updateUi();
  }

  window.addEventListener("keydown", event => {
    const direction = keys.get(event.key.toLowerCase());
    if (!direction || event.metaKey || event.ctrlKey || event.altKey || /SELECT|INPUT|TEXTAREA/.test(event.target.tagName)) return;
    event.preventDefault();
    if (!event.repeat) inputDown(event.code, direction);
  });
  window.addEventListener("keyup", event => {
    if (inputs.has(event.code)) inputUp(event.code);
  });
  for (const button of buttons) {
    button.addEventListener("pointerdown", event => {
      if (event.button !== 0) return;
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      inputDown(event.pointerId, button.dataset.direction);
    });
    for (const event of ["pointerup", "pointercancel", "lostpointercapture"]) {
      button.addEventListener(event, pointer => inputUp(pointer.pointerId));
    }
    button.addEventListener("keydown", event => {
      if ((event.code === "Space" || event.code === "Enter") && !event.repeat) {
        event.preventDefault();
        inputDown(event.code, button.dataset.direction);
      }
    });
    button.addEventListener("keyup", event => {
      if (inputs.has(event.code)) {
        event.preventDefault();
        inputUp(event.code);
      }
    });
  }

  function setAim(event) {
    if (!state.active) start();
    const box = canvas.getBoundingClientRect();
    state.aim = {
      x: clamp((event.clientX - box.left - view.left) / view.scale, personRadius, world.width - personRadius),
      y: clamp((view.center - (event.clientY - box.top)) / view.scale, -world.half + personRadius, world.half - personRadius)
    };
  }

  canvas.addEventListener("pointerdown", event => {
    if (event.button !== 0 || dragPointer !== null) return;
    event.preventDefault();
    setAim(event);
    dragPointer = event.pointerId;
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", event => {
    if (event.pointerId === dragPointer) setAim(event);
  });
  for (const event of ["pointerup", "pointercancel", "lostpointercapture"]) {
    canvas.addEventListener(event, pointer => {
      if (pointer.pointerId === dragPointer) dragPointer = null;
    });
  }

  reset();
  requestAnimationFrame(frame);
})();
