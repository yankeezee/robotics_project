(() => {
  const catalog = window.PASSING_CATALOG;
  const byId = id => document.getElementById(id);
  const status = byId("replay-status");
  if (!catalog) {
    status.textContent = "The replay catalog could not be loaded.";
    return;
  }
  window.PASSING_REPLAYS = {};
  const profile = byId("profile"), block = byId("block"), visibility = byId("visibility");
  const slider = byId("time"), play = byId("play"), panels = byId("passing-panels");
  const stateNames = {
    following_route: "Following route", moving_aside: "Moving aside", checking_passage: "Checking departure",
    rejoining: "Continuing toward goal", success: "Goal reached", timeout: "Time limit",
    pedestrian_collision: "Pedestrian overlap", obstacle_collision: "Obstacle overlap",
  };
  const outcomes = document.createElement("div");
  const profileTotals = catalog.report.profiles;
  const oncoming = Object.entries(profileTotals).filter(([name]) => name !== "moving-away").map(([, row]) => row);
  const count = (rows, mode, outcome) => rows.reduce((sum, row) => sum + (row.cells[mode].outcomes[outcome] || 0), 0);
  const total = oncoming.reduce((sum, row) => sum + row.cells["broad-local"].runs, 0);
  const controls = profileTotals["moving-away"].cells;
  for (const text of [
    `Local release changed goal attainment from ${count(oncoming, "broad-full", "success")}/${total} to ${count(oncoming, "broad-local", "success")}/${total} with the same early side trigger. The rover can resume when its nearby route clears and lets the local planner reassess as it goes.`,
    `In the walking-away controls, the forecast trigger reduced side maneuvers from ${controls["broad-local"].maneuvers}/${controls["broad-local"].runs} to ${controls["conflict-local"].maneuvers}/${controls["conflict-local"].runs}. In the oncoming trials with local release, the forecast trigger produced ${count(oncoming, "conflict-local", "pedestrian_collision")}/${total} overlaps. The side maneuver needs enough lead time to finish.`,
  ]) {
    const paragraph = document.createElement("p");
    paragraph.textContent = text;
    outcomes.append(paragraph);
  }
  byId("passing-findings").append(outcomes);
  const labels = new Map(catalog.groups.map(group => [group.profile, group.label]));
  for (const [value, label] of labels) profile.add(new Option(label, value));
  for (const value of [...new Set(catalog.groups.map(group => group.block))].sort((a, b) => a - b)) {
    block.add(new Option(String(value).padStart(2, "0"), value));
  }
  const query = new URLSearchParams(location.search);
  if (labels.has(query.get("profile"))) profile.value = query.get("profile");
  if ([...block.options].some(option => option.value === query.get("block"))) block.value = query.get("block");
  if (query.get("screen") === "late") visibility.value = "late";
  for (const clip of catalog.clips) {
    const article = document.createElement("article");
    const title = document.createElement("h3");
    title.textContent = clip.title;
    article.append(title);
    if (clip.mp4) {
      const video = document.createElement("video");
      Object.assign(video, {src: clip.mp4, poster: clip.png, controls: true, playsInline: true, preload: "none"});
      video.setAttribute("aria-label", clip.title + " synchronized replay");
      article.append(video);
    } else {
      const image = new Image();
      Object.assign(image, {src: clip.png, alt: clip.title + " replay still", loading: "lazy"});
      article.append(image);
    }
    const downloads = document.createElement("p");
    downloads.className = "passing-downloads";
    for (const [label, path] of [["GIF", clip.gif], ["Still", clip.png], ["MP4", clip.mp4]]) {
      if (!path) continue;
      const link = document.createElement("a");
      Object.assign(link, {href: path, download: "", textContent: label});
      downloads.append(link);
    }
    article.append(downloads);
    byId("passing-clips").append(article);
  }
  let runs = [], cards = [], animation = null, version = 0;
  const num = value => Number(value).toFixed(2);
  const dx = x => 40 + (x + 4.5) * 50;
  const dy = y => 114 - y * 50;
  const xy = point => `${num(dx(point[0]))},${num(dy(point[1]))}`;
  const line = (points, color, width, dash = "") => points.length < 2 ? "" :
    `<polyline points="${points.map(xy).join(" ")}" fill="none" stroke="${color}" stroke-width="${width}" stroke-dasharray="${dash}" stroke-linejoin="round"/>`;
  const circle = (x, y, radius, stroke, fill = "none", weight = 1.6) =>
    `<circle cx="${num(dx(x))}" cy="${num(dy(y))}" r="${num(radius * 50)}" fill="${fill}" stroke="${stroke}" stroke-width="${weight}"/>`;
  function content(run, index) {
    const history = run.frames.slice(0, index + 1), frame = history[index];
    let markup = '<path d="M40 34H490M40 194H490" stroke="#8aaabc" stroke-width="1"/>';
    for (let x = -4; x <= 4; x++) markup += `<path d="M${dx(x)} 34v160" stroke="#315060"/>`;
    markup += line(run.route, "#a9c2cf", 1.6, "3 4");
    markup += circle(...run.goal.slice(0, 2), 0.12, "#dce9f2");
    for (const [x, y, radius] of run.obstacles) markup += circle(x, y, radius, "#eca976", "#865644");
    markup += line(history.map(entry => entry.robot), "#7ef0c8", 3);
    for (const [id, x, y, radius] of frame.pedestrians) {
      markup += line(history.flatMap(entry => entry.pedestrians.filter(actor => actor[0] === id).map(actor => actor.slice(1, 3))),
                     "#ff95ae", 2, "4 3");
      markup += circle(x, y, radius, "#ff95ae", "#6a4356");
    }
    for (const [id, x, y, radius] of frame.tracks || []) {
      markup += circle(x, y, radius, "#ffba75", "none");
      const estimate = (frame.velocities || []).find(item => item[0] === id);
      if (estimate) markup += line([[x, y], [x + 2 * estimate[1], y + 2 * estimate[2]]], "#ffba75", 1.8, "3 3");
    }
    const [x, y, yaw] = frame.robot;
    markup += circle(x, y, run.robot_radius, "#7ef0c8", "#155645", 2);
    markup += line([[x, y], [x + run.robot_radius * Math.cos(yaw), y + run.robot_radius * Math.sin(yaw)]], "#7ef0c8", 2);
    if (frame.waypoint && frame.yield_state !== "following_route") {
      markup += circle(frame.waypoint[0], frame.waypoint[1], 0.065, "#d0f0aa");
    }
    return markup + '<path d="M48 211h50" stroke="#dce9f2"/><text x="105" y="214" fill="#dce9f2" font-size="10">1 m</text>';
  }

  function draw() {
    const time = Number(slider.value);
    byId("clock").textContent = num(time) + " s";
    for (const [i, run] of runs.entries()) {
      const after = run.frames.findIndex(frame => frame.t > time);
      const index = after < 0 ? run.frames.length - 1 : Math.max(0, after - 1);
      const frame = run.frames[index], card = cards[i], decision = frame.passing || {};
      card.map.innerHTML = content(run, index);
      const state = time >= run.elapsed_s ? stateNames[run.outcome] :
        decision.decision === "brake_for_crossing" ? "Braking to yield" : stateNames[frame.yield_state];
      card.fact.textContent = `${state} · gap ${num(frame.gap)} m · ${frame.tracks.length} track(s)`;
      const diagnostics = [
        ["Continue forecast", decision.drive_gap_m], ["Brake forecast", decision.brake_gap_m],
        ["Local release forecast", decision.release_gap_m],
      ].filter(([, value]) => Number.isFinite(value));
      card.diagnostics.textContent = diagnostics.length
        ? diagnostics.map(([label, value]) => `${label} ${num(value)} m`).join(" · ")
        : `Final result: ${stateNames[run.outcome].toLowerCase()} at ${num(run.elapsed_s)} s`;
    }
  }

  function stop() {
    if (animation !== null) cancelAnimationFrame(animation);
    animation = null;
    play.textContent = "Play";
  }

  function loadReplay(group) {
    if (window.PASSING_REPLAYS[group.key]) return Promise.resolve(window.PASSING_REPLAYS[group.key]);
    return new Promise((resolve, reject) => {
      const script = document.createElement("script");
      script.src = group.path;
      script.onload = () => resolve(window.PASSING_REPLAYS[group.key]);
      script.onerror = reject;
      document.head.append(script);
    });
  }

  async function select() {
    stop();
    const turn = ++version;
    const group = catalog.groups.find(item => item.profile === profile.value && item.block === Number(block.value) &&
      item.visibility === visibility.value);
    play.disabled = true;
    slider.disabled = true;
    status.textContent = "Loading recorded trajectories…";
    try {
      const fetched = await loadReplay(group);
      if (turn !== version) return;
      if (!Array.isArray(fetched) || fetched.length !== 4) throw new Error("Missing controller data");
      runs = fetched;
      panels.replaceChildren();
      cards = runs.map((run, i) => {
        const element = document.createElement("article");
        const header = document.createElement("h3");
        header.textContent = catalog.labels[i];
        const map = document.createElementNS("http://www.w3.org/2000/svg", "svg");
        map.setAttribute("viewBox", "0 0 510 222");
        map.setAttribute("role", "img");
        map.setAttribute("aria-label", catalog.labels[i] + " rover and pedestrian trajectories");
        const fact = document.createElement("p"), diagnostics = document.createElement("p");
        diagnostics.className = "passing-diagnostic";
        element.append(header, map, fact, diagnostics);
        panels.append(element);
        return {map, fact, diagnostics};
      });
      slider.max = Math.max(...runs.map(run => run.elapsed_s));
      slider.value = 0;
      status.textContent = "";
      draw();
      play.disabled = false;
      slider.disabled = false;
    } catch (error) {
      if (turn === version) status.textContent = "This replay could not be loaded.";
    }
  }

  for (const control of [profile, block, visibility]) control.addEventListener("change", select);
  slider.addEventListener("input", () => { stop(); draw(); });
  play.addEventListener("click", () => {
    if (animation !== null) { stop(); return; }
    if (Number(slider.value) >= Number(slider.max) - 0.03) slider.value = 0;
    const baseTime = Number(slider.value), start = performance.now();
    play.textContent = "Pause";
    const tick = now => {
      const time = Math.min(Number(slider.max), baseTime + (now - start) / 1000 * 1.5);
      slider.value = time;
      draw();
      if (time >= Number(slider.max)) stop();
      else animation = requestAnimationFrame(tick);
    };
    animation = requestAnimationFrame(tick);
  });
  select();
})();
