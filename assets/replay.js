(() => {
  "use strict";
  const data = window.STUDY_DATA;
  if (!data || !data.cohorts.length) return;
  const $ = (selector) => document.querySelector(selector);
  const colors = {
    map: "#142f3e", grid: "#254653", robot: "#7ef0c8", truth: "#ff95ae",
    track: "#ffba75", route: "#a6c1d5", obstacle: "#678394", mapText: "#e7f2f6",
    reactive: "#485f9b", predictive: "#00856e", chartGrid: "#dae4ea", text: "#435d6a",
  };
  const controls = {
    cohort: $("#cohort"), family: $("#family"), block: $("#block"), visibility: $("#visibility"),
    slowing: $("#slowing"), seek: $("#seek"), clock: $("#clock"), play: $("#play"),
    restart: $("#restart"),
  };
  const panels = Array.from(document.querySelectorAll(".run"));
  const visibilityRank = {early: 0, natural: 0, middle: 1, mid: 1, late: 2};
  let selected = [];
  let time = 0;
  let end = 0;
  let playing = false;
  let previousTick = null;
  let raf = 0;
  let selection = 0;
  const replayRequests = new Map();
  window.STUDY_REPLAYS = {};

  const title = (text) => String(text).replace(/[_-]/g, " ").replace(/^./, c => c.toUpperCase());
  const finite = value => typeof value === "number" && Number.isFinite(value);
  const fmt = (value, units, digits = 2) => finite(value) ? `${value.toFixed(digits)} ${units}` : "—";
  const gain = (value) => {
    const sign = value > 0 ? "+" : value < 0 ? "−" : "";
    const absolute = Math.abs(value);
    if (absolute > 1e-8 && absolute < 0.01) return `${sign}${(1000 * absolute).toFixed(2)} mm`;
    return `${sign}${(100 * absolute).toFixed(2)} cm`;
  };
  const treatment = run => run.intervention ?? run.forecast;

  function options(select, choices, defaultValue) {
    const old = select.value;
    select.replaceChildren(...choices.map(([value, name]) => new Option(name, value)));
    if (choices.some(([value]) => value === old)) select.value = old;
    else if (choices.some(([value]) => value === defaultValue)) select.value = defaultValue;
    select.disabled = choices.length < 2;
  }

  function grouping() {
    return data.cohorts.find(item => item.id === controls.cohort.value);
  }

  function loadReplay(pair) {
    const [{id, replay}] = pair;
    if (!replay) return Promise.resolve(pair);
    if (!replayRequests.has(replay)) {
      const request = new Promise((resolve, reject) => {
        const script = document.createElement("script");
        script.src = `${replay}?v=5`;
        script.onload = () => {
          script.remove();
          const frames = window.STUDY_REPLAYS[id];
          delete window.STUDY_REPLAYS[id];
          if (pair.every(run => frames?.[run.id]?.length)) resolve(frames);
          else reject(new Error("Replay data is missing."));
        };
        script.onerror = () => {
          script.remove();
          reject(new Error("Replay file could not be opened."));
        };
        document.head.append(script);
      }).catch(error => {
        replayRequests.delete(replay);
        throw error;
      });
      replayRequests.set(replay, request);
    }
    return replayRequests.get(replay).then(frames => pair.map(run => ({...run, frames: frames[run.id]})));
  }

  async function configure(from) {
    stop();
    const requested = ++selection;
    const cohort = grouping();
    const families = [...new Set(cohort.runs.map(run => run.family))];
    if (from === "cohort") options(controls.family, families.map(name => [name, title(name)]));
    const scene = cohort.runs.filter(run => run.family === controls.family.value);
    const cases = [...new Set(scene.map(run => run.block))].sort((a, b) => Number(a) - Number(b));
    options(controls.block, cases.map(id => [id, `Case ${id.padStart(2, "0")}`]), cohort.default_block);
    const block = controls.block.value;
    const caseRuns = scene.filter(run => run.block === block);
    const visibilities = [...new Map(caseRuns.map(run => [run.visibility, run.visibility_label || title(run.visibility)]))];
    visibilities.sort((a, b) => (visibilityRank[a[0]] ?? 4) - (visibilityRank[b[0]] ?? 4));
    if (from !== "slowing") options(controls.visibility, visibilities);
    const visible = caseRuns.filter(run => run.visibility === controls.visibility.value);
    const policies = [...new Set(visible.map(run => Boolean(run.slowing)))].sort();
    options(controls.slowing, policies.map(on => [String(on), on ? "Map-aware slowing" : "Standard approach"]));
    $("#slowing-wrap").hidden = cohort.id !== "hunav";
    const labels = cohort.comparison || ["Reactive", "Predictive"];
    panels.forEach((panel, index) => { panel.querySelector("h3").textContent = labels[index]; });
    const pair = visible.filter(run => String(Boolean(run.slowing)) === controls.slowing.value)
      .sort((a, b) => Number(treatment(a)) - Number(treatment(b)));
    const status = $("#replay-status");
    $("#cohort-note").textContent = `${cohort.description} ${cases.length} recorded ${cases.length === 1 ? "case" : "cases"} in this scene.`;
    controls.play.disabled = controls.restart.disabled = controls.seek.disabled = true;
    status.hidden = false;
    status.textContent = "Loading recorded trajectories…";
    selected = [];
    time = end = 0;
    draw();
    let active;
    try {
      if (pair.length !== 2) throw new Error("No matched pair is available.");
      active = await loadReplay(pair);
    } catch (error) {
      if (requested === selection) status.textContent = `${error.message} Select a case to try again.`;
      return;
    }
    if (requested !== selection) return;
    selected = active;
    status.hidden = true;
    end = Math.max(0, ...active.map(run => run.frames.at(-1).t));
    const starts = active.map(run => run.first_track).filter(finite);
    time = starts.length ? Math.max(0, Math.min(...starts) - 0.45) : 0;
    controls.seek.max = Math.max(end, .01);
    controls.play.disabled = controls.restart.disabled = controls.seek.disabled = !end;
    draw();
  }

  function target(canvas) {
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (!w || !h) return null;
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    return {ctx, w, h};
  }

  function segment(ctx, points, stroke, weight, dash = []) {
    if (points.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(...points[0]);
    points.slice(1).forEach(p => ctx.lineTo(...p));
    ctx.setLineDash(dash);
    ctx.lineWidth = weight;
    ctx.strokeStyle = stroke;
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function circle(ctx, [x, y], radius, fill, stroke, width = 1.5) {
    ctx.beginPath();
    ctx.arc(x, y, Math.max(radius, 1), 0, Math.PI * 2);
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width;
      ctx.stroke();
    }
  }

  function frameIndex(rows, t) {
    let low = 0;
    let high = rows.length;
    while (low < high) {
      const mid = Math.floor((low + high) / 2);
      if (rows[mid].t <= t + 1e-8) low = mid + 1;
      else high = mid;
    }
    return Math.max(0, low - 1);
  }

  function bounds() {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    function include(x, y, radius = 0) {
      x0 = Math.min(x0, x - radius);
      x1 = Math.max(x1, x + radius);
      y0 = Math.min(y0, y - radius);
      y1 = Math.max(y1, y + radius);
    }
    for (const run of selected.filter(Boolean)) {
      include(...run.start.slice(0, 2));
      include(...run.goal.slice(0, 2));
      run.obstacles.forEach(o => include(o[0], o[1], o[2]));
      if (finite(run.half_width)) {
        y0 = Math.min(y0, -run.half_width);
        y1 = Math.max(y1, run.half_width);
      }
      run.frames.forEach(row => {
        include(row.robot[0], row.robot[1], run.robot_radius);
        row.pedestrians.forEach(p => include(p[1], p[2], p[3]));
      });
    }
    return [x0 - .28, y0 - .28, x1 + .28, y1 + .28];
  }

  function drawMap(panel, run, bbox) {
    const canvas = panel.querySelector("canvas");
    const surface = target(canvas);
    if (!surface) return;
    const {ctx, w, h} = surface;
    const status = panel.querySelector("[data-outcome]");
    const gap = panel.querySelector("[data-gap]");
    const speed = panel.querySelector("[data-speed]");
    const trackState = panel.querySelector("[data-track]");
    ctx.fillStyle = colors.map;
    ctx.fillRect(0, 0, w, h);
    ctx.font = "13px Consolas, monospace";
    if (!run) {
      ctx.fillStyle = colors.mapText;
      ctx.fillText("No recorded arm", 16, 23);
      status.textContent = "Unavailable";
      gap.textContent = speed.textContent = trackState.textContent = "—";
      return;
    }
    const [x0, y0, x1, y1] = bbox;
    const scale = Math.min((w - 30) / (x1 - x0), (h - 36) / (y1 - y0));
    const xy = ([x, y]) => [w / 2 + scale * (x - (x1 + x0) / 2), h / 2 - scale * (y - (y1 + y0) / 2)];
    for (let x = Math.ceil(x0); x <= x1; x++) segment(ctx, [xy([x, y0]), xy([x, y1])], colors.grid, 1);
    for (let y = Math.ceil(y0); y <= y1; y++) segment(ctx, [xy([x0, y]), xy([x1, y])], colors.grid, 1);
    if (run.route.length) segment(ctx, run.route.map(xy), colors.route, 1.7, [6, 6]);
    if (finite(run.half_width)) {
      for (const y of [-run.half_width, run.half_width]) {
        segment(ctx, [xy([x0, y]), xy([x1, y])], colors.obstacle, 1.2);
      }
    }
    run.obstacles.forEach(([x, y, r, z]) => {
      circle(ctx, xy([x, y]), r * scale, finite(z) && z < .75 ? "#2a4655" : "#547384", colors.obstacle);
    });
    const [goalX, goalY] = xy(run.goal);
    circle(ctx, [goalX, goalY], 5, null, colors.route);
    ctx.fillStyle = colors.mapText;
    ctx.fillText("goal", Math.min(w - 43, goalX + 8), goalY - 7);
    const index = frameIndex(run.frames, time);
    const frame = run.frames[index];
    const history = run.frames.slice(0, index + 1);
    segment(ctx, history.map(f => xy(f.robot)), colors.robot, 2.5);
    for (const [id, x, y, radius] of frame.pedestrians) {
      const path = history.map(f => f.pedestrians.find(p => p[0] === id)).filter(Boolean);
      segment(ctx, path.map(p => xy([p[1], p[2]])), colors.truth, 1.65, [5, 4]);
      circle(ctx, xy([x, y]), radius * scale, "#463747", colors.truth, 2);
    }
    for (const [id, x, y, radius] of frame.tracks || []) {
      circle(ctx, xy([x, y]), Math.max(radius * scale, 4) + 2.5, null, colors.track, 2);
      const velocity = frame.velocities?.find(v => v[0] === id);
      if (run.forecast && velocity && finite(run.horizon)) {
        const [_, vx, vy] = velocity;
        if (Math.hypot(vx, vy) > .05) {
          segment(ctx, [xy([x, y]), xy([x + vx * run.horizon, y + vy * run.horizon])], colors.track, 2, [4, 4]);
        }
      }
    }
    for (const path of frame.forecast_paths || []) segment(ctx, path.map(xy), colors.track, 2, [4, 4]);
    const [x, y, heading] = frame.robot;
    const here = xy(frame.robot);
    const ahead = xy([x + run.robot_radius * Math.cos(heading), y + run.robot_radius * Math.sin(heading)]);
    if (frame.waypoint && !run.route.length) segment(ctx, [here, xy(frame.waypoint)], colors.route, 1.5, [3, 5]);
    circle(ctx, here, run.robot_radius * scale, "#115443", colors.robot, 2.4);
    segment(ctx, [here, ahead], colors.robot, 1.8);
    segment(ctx, [[15, h - 16], [15 + scale, h - 16]], colors.route, 2);
    ctx.fillStyle = colors.mapText;
    ctx.fillText("1 m", 18 + scale, h - 12);
    const tracked = (frame.tracks || []).length;
    const ended = time >= run.frames.at(-1).t - .001;
    status.textContent = ended ? title(run.outcome)
      : frame.yield_state ? title(frame.yield_state) : `Final result · ${title(run.outcome)}`;
    gap.textContent = fmt(frame.gap, "m", 3);
    speed.textContent = fmt(frame.speed, "m/s", 2);
    trackState.textContent = !frame.scan_valid ? "Invalid scan" : tracked ? `${tracked} tracked` : "No track";
    if (frame.cap_active) trackState.textContent += " · speed cap";
    const label = panel.querySelector("h3").textContent;
    canvas.setAttribute("aria-label", `${label}. At ${fmt(frame.t, "seconds")}, clearance ${gap.textContent}, ${trackState.textContent}.`);
  }

  function drawChart() {
    const surface = target($("#clearance"));
    if (!surface) return;
    const {ctx, w, h} = surface;
    ctx.fillStyle = "#fff";
    ctx.fillRect(0, 0, w, h);
    const gaps = selected.flatMap(run => run ? run.frames.map(row => row.gap).filter(finite) : []);
    if (gaps.length === 0) return;
    const low = Math.min(-.04, ...gaps);
    const high = Math.max(.25, ...gaps);
    const top = 29, left = 51, right = w - 24, bottom = h - 30;
    const xx = t => left + t * (right - left) / Math.max(end, 1);
    const yy = g => bottom - (g - low) * (bottom - top) / (high - low);
    ctx.font = "12px Consolas, monospace";
    ctx.fillStyle = colors.text;
    ctx.fillText("Clearance (m)", 12, 17);
    for (let i = 0; i <= 4; i++) {
      const value = low + i * (high - low) / 4;
      ctx.fillText(value.toFixed(2), 10, yy(value) + 3);
      segment(ctx, [[left, yy(value)], [right, yy(value)]], colors.chartGrid, 1);
      const t = i * end / 4;
      ctx.fillText(`${t.toFixed(1)} s`, xx(t) - (i ? 12 : 0), h - 11);
    }
    segment(ctx, [[left, yy(0)], [right, yy(0)]], "#ae3a5b", 1, [4, 4]);
    selected.forEach((run, i) => {
      if (!run) return;
      const paint = i ? colors.predictive : colors.reactive;
      const points = run.frames.filter(row => finite(row.gap)).map(row => [xx(row.t), yy(row.gap)]);
      segment(ctx, points, paint, 2, i ? [] : [5, 3]);
      if (finite(run.first_track)) segment(ctx, [[xx(run.first_track), top], [xx(run.first_track), bottom]], paint, 1.4, [2, 4]);
      const now = run.frames[frameIndex(run.frames, time)];
      if (finite(now.gap)) circle(ctx, [xx(now.t), yy(now.gap)], 3, paint);
    });
    segment(ctx, [[xx(time), top], [xx(time), bottom]], "#465f6c", 1.2);
    const [before, after] = panels.map(panel => panel.querySelector("h3").textContent.toLowerCase());
    $("#chart-note").textContent = `Dashed indigo shows ${before}. Solid teal shows ${after}. Dotted vertical lines mark the first supported track when recorded. Zero clearance marks contact.`;
  }

  let cachedBounds = null;
  let cachedPair = null;
  function draw() {
    if (cachedPair !== selected) {
      cachedPair = selected;
      cachedBounds = bounds();
    }
    panels.forEach((panel, i) => drawMap(panel, selected[i], cachedBounds));
    controls.seek.value = time;
    controls.clock.textContent = fmt(time, "s");
    controls.seek.setAttribute("aria-valuetext", fmt(time, "seconds"));
    drawChart();
  }

  function stop() {
    playing = false;
    previousTick = null;
    cancelAnimationFrame(raf);
    controls.play.textContent = "Play";
    controls.play.setAttribute("aria-pressed", "false");
  }

  function tick(now) {
    if (!playing) return;
    if (previousTick !== null) time = Math.min(end, time + (now - previousTick) / 1000);
    previousTick = now;
    draw();
    if (time >= end) stop();
    else raf = requestAnimationFrame(tick);
  }

  function row(elements) {
    const tr = document.createElement("tr");
    elements.forEach((value, i) => {
      const td = document.createElement("td");
      td.textContent = value;
      if (i > elements.length - 4) td.classList.add("number");
      tr.append(td);
    });
    return tr;
  }

  function evidence() {
    $("#legacy-rows").replaceChildren(...data.legacy_rows.map(r => row([r.label, gain(r.mean_gain_m), r.pairs])));
    if (data.behavior) {
      $("#behavior-evidence").hidden = false;
      $("#behavior-rows").replaceChildren(...data.behavior.profiles.map(r => row([
        r.label, r.pairs,
        `${r.baseline_outcomes.pedestrian_collision || 0} / ${r.adaptive_outcomes.pedestrian_collision || 0}`,
        `${r.baseline_outcomes.success || 0} / ${r.adaptive_outcomes.success || 0}`,
        gain(r.median_clearance_delta_m),
        r.runs_with_pedestrian_pair_overlap,
      ])));
      $("#open-behavior").addEventListener("click", () => {
        controls.cohort.value = "behavior";
        configure("cohort");
      });
    }
    if (data.passing) {
      const result = data.passing;
      const [clearanceLow, clearanceHigh] = result.adaptive_clearance_range_m;
      $("#yielding-evidence").hidden = false;
      $("#yielding-result").textContent = `In ${result.validation_trials} matched validation runs, pedestrian-envelope overlap fell from ${result.baseline_overlaps} to ${result.adaptive_overlaps}. Adaptive passing reached the goal in ${result.adaptive_goals} runs and timed out in ${result.adaptive_timeouts} with the original 35 s limit. Minimum pedestrian clearance across runs was ${clearanceLow.toFixed(3)}–${clearanceHigh.toFixed(3)} m.`;
      $("#open-yielding").addEventListener("click", () => {
        controls.cohort.value = "passing";
        configure("cohort");
      });
    } else if (data.yielding) {
      const result = data.yielding;
      const [clearanceLow, clearanceHigh] = result.yielding_clearance_range_m;
      const [timeLow, timeHigh] = result.yielding_elapsed_range_s;
      $("#yielding-evidence").hidden = false;
      $("#yielding-title").textContent = "Yielding at a fixed holding point";
      $("#open-yielding").textContent = "Replay the holding-point comparison";
      $("#yielding-result").textContent = `In ${result.validation_pairs} validation pairs, pedestrian-envelope overlap fell from ${result.baseline_pedestrian_overlaps} to ${result.yielding_pedestrian_overlaps}. All ${result.yielding_goals} yielding trials reached the goal by the 48 s deadline. Minimum clearance was ${clearanceLow.toFixed(3)}–${clearanceHigh.toFixed(3)} m and travel time was ${timeLow.toFixed(2)}–${timeHigh.toFixed(2)} s. None finished within the original 35 s deadline.`;
      $("#open-yielding").addEventListener("click", () => {
        controls.cohort.value = "yield";
        configure("cohort");
      });
    }
    const hunav = data.cohorts.find(c => c.id === "hunav");
    if (!hunav || !data.hunav_rows.length) return;
    $("#hunav-evidence").hidden = false;
    const pairs = data.hunav_rows.reduce((total, result) => total + result.pairs, 0);
    $("#hunav-evidence-note").textContent = `${hunav.trial_count} recorded trials, with ${pairs} complete forecast pairs across scene and approach-speed conditions. A pair shares its scene, visibility assignment, and speed policy.`;
    $("#hunav-rows").replaceChildren(...data.hunav_rows.map(r => row([
      r.family, r.visibility, r.slowing ? "On" : "Off", r.pairs, gain(r.mean_gain_m),
      `${r.reactive_collisions} / ${r.predictive_collisions}`,
      `${r.reactive_goals} / ${r.predictive_goals}`,
      `${r.reactive_margin} / ${r.predictive_margin}`,
    ])));
    if (data.analysis) {
      const forecast = new Map(data.analysis.crossing.map(row => [row.contrast, row.mean]));
      const slowing = (visibility) => 100 * forecast.get(`slowing_gain_${visibility}`);
      const prediction = (visibility) => 100 * forecast.get(`forecast_gain_${visibility}`);
      const time = new Map(data.analysis.travel.map(row => [row.visibility, row.median_on_minus_off_s]));
      const shift = data.analysis.timing.find(row => row.family === "crossing")?.median_late_minus_early;
      if ([slowing("early"), slowing("late"), prediction("early"), prediction("late"), shift].every(finite)) {
        const finding = $("#crossing-finding");
        finding.hidden = false;
        finding.textContent = `The taller screen delayed the first moving track by a median ${shift.toFixed(2)} s at the side opening. Slowing increased mean minimum clearance by ${slowing("early").toFixed(1)} cm with early visibility and ${slowing("late").toFixed(1)} cm with late visibility, while adding a median ${time.get("early").toFixed(2)} s and ${time.get("late").toFixed(2)} s to travel time. Forecasting increased mean clearance by ${prediction("early").toFixed(2)} cm and ${prediction("late").toFixed(2)} cm in the same conditions.`;
      }
    }
    if (data.oncoming_audit) {
      const audit = data.oncoming_audit;
      $("#oncoming-audit").hidden = false;
      $("#oncoming-audit-result").textContent = `All ${audit.contacts} oncoming runs ended in pedestrian contact. At contact the rover was effectively stationary and the preceding forward command was zero in every run. The rover had remained at or below 0.01 m/s for ${audit.min_stationary_s.toFixed(2)}–${audit.max_stationary_s.toFixed(2)} s. The colliding pedestrian had a supported track at contact in ${audit.matched_at_contact} runs.`;
    }
  }

  function downloads() {
    $("#paper-link").hidden = !data.assets.paper_pdf;
    $("#hunav-figure").hidden = !data.assets.hunav_figure;
    $("#hunav-figure-link").hidden = !data.assets.hunav_figure;
    $("#hunav-csv-link").hidden = !data.assets.hunav_csv;
    $("#video").hidden = $("#video-link").hidden = !data.assets.video;
    $("#gif-link").hidden = !data.assets.gif;
    if (data.assets.hunav_figure) $("#hunav-figure img").src = "assets/hunav-results.png";
    const cohort = data.cohorts[0];
    if (cohort.id === "hunav") $("#hero-caption").textContent = "Recorded Webots trajectories with HuNavSim pedestrians.";
    const container = $("#photos");
    for (const p of data.assets.photos) {
      const figure = document.createElement("figure");
      const link = document.createElement("a");
      const image = document.createElement("img");
      const caption = document.createElement("figcaption");
      link.href = p.path;
      image.src = p.path;
      image.alt = p.title;
      image.loading = "lazy";
      caption.textContent = p.caption;
      link.append(image);
      figure.append(link, caption);
      container.append(figure);
    }
    container.hidden = !data.assets.photos.length;
  }

  options(controls.cohort, data.cohorts.map(c => [c.id, c.label]));
  for (const key of ["cohort", "family", "block", "visibility", "slowing"]) {
    controls[key].addEventListener("change", () => configure(key));
  }
  controls.seek.addEventListener("input", () => {
    stop();
    time = Number(controls.seek.value);
    draw();
  });
  controls.play.addEventListener("click", () => {
    if (playing) {
      stop();
      return;
    }
    if (time >= end) time = 0;
    playing = true;
    controls.play.textContent = "Pause";
    controls.play.setAttribute("aria-pressed", "true");
    raf = requestAnimationFrame(tick);
  });
  controls.restart.addEventListener("click", () => {
    stop();
    time = 0;
    draw();
  });
  window.addEventListener("resize", draw);
  evidence();
  downloads();
  configure("cohort");
})();
