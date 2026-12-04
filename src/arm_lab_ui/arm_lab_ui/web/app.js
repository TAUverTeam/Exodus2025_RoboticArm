// Arm Lab UI web UI (vanilla JS, no build step).
// Talks to the backend REST API (/api/...) and receives live state over the /ws WebSocket.
"use strict";

const S = {
  system: null,          // /api/system (module descriptions, actions)
  state: null,           // latest WebSocket "state" snapshot
  tab: null,
  charts: {},
  unit: localStorage.getItem("armlab.unit") || "deg",   // arm angle display unit: "deg" | "rad"
  armDirty: {},          // joint -> pending target [rad] the operator set but has not executed
  armStep: 0.0872665,    // jog step [rad] (5 deg)
  armVel: 0.3,
  armHover: null,        // joint highlighted in the arm view
  gripDirty: null,       // pending gripper opening [%]
  ws: null,
  selectedExp: null,
};
const JOINT_COLORS = ["#4fb3ff", "#3ccf7a", "#f2b84b", "#ff5d5d", "#b48cff", "#5de0e6"];

// ------------------------------------------------------------------ helpers
const $ = (sel, el = document) => el.querySelector(sel);
function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (k === "html") el.innerHTML = v;
    else if (v !== undefined && v !== null && v !== false) el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of children.flat()) {
    if (c === null || c === undefined || c === false) continue;
    el.append(c.nodeType ? c : document.createTextNode(String(c)));
  }
  return el;
}
// toFixed without the confusing "-0.0" for values that round to zero
const fix = (v, d) => { const s = Number(v).toFixed(d); return /^-0(\.0*)?$/.test(s) ? s.slice(1) : s; };
const fmt = (v, d = 3) => (typeof v === "number" && isFinite(v) ? fix(v, d) : "—");
const deg = r => (typeof r === "number" ? fix(r * 180 / Math.PI, 1) + "°" : "");
const timeStr = t => new Date(t * 1000).toLocaleTimeString();

function toast(msg, kind = "") {
  const el = $("#toast");
  el.textContent = msg; el.className = kind; el.style.display = "block";
  clearTimeout(toast._t); toast._t = setTimeout(() => (el.style.display = "none"), kind === "err" ? 6000 : 2500);
}

async function api(method, path, body, isText = false) {
  const opts = { method, headers: {} };
  if (body !== undefined) {
    if (isText) { opts.headers["content-type"] = "text/plain"; opts.body = body; }
    else { opts.headers["content-type"] = "application/json"; opts.body = JSON.stringify(body); }
  }
  const res = await fetch(path, opts);
  const ct = res.headers.get("content-type") || "";
  const data = ct.includes("json") ? await res.json() : await res.text();
  if (!res.ok) throw new Error((data && data.detail) || res.statusText);
  return data;
}

async function act(module, action, args = {}, quiet = false) {
  try {
    const r = await api("POST", `/api/modules/${module}/actions/${action}`, args);
    if (!quiet) toast(`${module}.${action}: OK`, "ok");
    return r.result;
  } catch (e) {
    toast(`${module}.${action}: ${e.message}`, "err");
    throw e;
  }
}

function mod(name) { return S.state && S.state.modules[name]; }
function telem(name) { return (mod(name) || {}).telemetry || {}; }

// ------------------------------------------------------------------ boot
async function init() {
  S.system = await api("GET", "/api/system");
  const sim = S.system.info.sim;
  const badge = $("#simBadge");
  badge.textContent = sim ? "SIMULATION" : "REAL HARDWARE";
  badge.className = "badge " + (sim ? "sim" : "real");
  buildTabs();
  connectWS();
  $("#stopAll").onclick = stopAll;
  document.addEventListener("keydown", e => { if (e.key === "Escape") stopAll(); });
  setInterval(drawCharts, 100);
}

async function stopAll() {
  try { await api("POST", "/api/stop"); toast("STOP sent to all modules", "err"); }
  catch (e) { toast("STOP failed: " + e.message, "err"); }
}

function buildTabs() {
  const nav = $("#tabs"); nav.innerHTML = "";
  const tabs = [...Object.keys(S.system.modules), "experiments", "runs"];
  for (const t of tabs) {
    nav.append(h("button", { onclick: () => showTab(t), "data-tab": t }, t[0].toUpperCase() + t.slice(1)));
  }
  showTab(location.hash.slice(1) && tabs.includes(location.hash.slice(1)) ? location.hash.slice(1) : tabs[0]);
}

function showTab(t) {
  S.tab = t; location.hash = t;
  clearInterval(S.logTimer);
  for (const b of document.querySelectorAll("nav button")) b.classList.toggle("active", b.dataset.tab === t);
  const view = $("#view"); view.innerHTML = ""; S.charts = {};
  if (t === "experiments") renderExperiments(view);
  else if (t === "runs") renderRuns(view);
  else {
    const type = S.system.modules[t].type;
    if (type === "arm") renderArm(view, t);
    else if (type === "drill") renderDrill(view, t);
    else if (type === "launcher") renderLauncher(view, t);
    else renderGenericModule(view, t);
  }
}

// ------------------------------------------------------------------ websocket
function connectWS() {
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  S.ws = ws;
  ws.onopen = () => { $("#conn").textContent = "● live"; $("#conn").className = "conn on"; };
  ws.onclose = () => {
    $("#conn").textContent = "● offline"; $("#conn").className = "conn off";
    setTimeout(connectWS, 1500);
  };
  ws.onmessage = m => {
    const msg = JSON.parse(m.data);
    if (msg.type === "state") onState(msg);
    else if (msg.type === "event") addEvent(msg.event);
    else if (msg.type === "events") { $("#events").innerHTML = ""; msg.events.forEach(addEvent); }
  };
}

function onState(st) {
  S.state = st;
  updatePills();
  refreshOnComeUp(st);
  for (const c of Object.values(S.charts)) c.feed && c.feed(st);
  const t = S.tab;
  if (!t || !S.system) return;
  if (t === "experiments") updateRunnerCard();
  else if (S.system.modules[t]) {
    updateStatusLine(t);
    updateLaunchBanner(t);
    const type = S.system.modules[t].type;
    if (type === "arm") updateArm(t);
    else if (type === "drill") updateDrill(t);
    else if (type === "launcher") updateLauncher(t);
    else updateGeneric(t);
  }
}

// A module that comes up (e.g. the arm after its launch profile started) now knows its joint
// limits / kinematics: reload the descriptions and redraw its tab (unless the operator has
// unsaved slider changes there).
S.lastState = {};
async function refreshOnComeUp(st) {
  for (const [n, m] of Object.entries(st.modules)) {
    const prev = S.lastState[n], now = m.status.state;
    S.lastState[n] = now;
    const down = s => s === "unavailable" || s === "fault";
    if (prev !== undefined && down(prev) && !down(now)) {
      S.system = await api("GET", "/api/system");
      if (S.tab === n && !Object.keys(S.armDirty).length && S.gripDirty === null) showTab(n);
    }
  }
}

function updatePills() {
  const box = $("#modulePills"); box.innerHTML = "";
  for (const [name, m] of Object.entries(S.state.modules)) {
    box.append(h("span", { class: `pill st-${m.status.state}`, title: m.status.message },
      h("span", { class: "dot" }), `${name}: ${m.status.state}`));
  }
  const r = S.state.runner;
  if (r && r.running) box.append(h("span", { class: "pill st-busy" }, h("span", { class: "dot" }),
    `experiment: ${r.name} (${r.step}/${r.total_steps})`));
}

function addEvent(e) {
  const box = $("#events");
  box.append(h("div", { class: `ev ${e.level}` },
    h("span", { class: "t" }, timeStr(e.t) + " "), h("span", { class: "src" }, `[${e.source}] `), e.message));
  while (box.children.length > 400) box.firstChild.remove();
  if ($("#evAuto").checked) box.scrollTop = box.scrollHeight;
}

function statusLine(name) {
  return h("div", { class: "statusline", id: `status-${name}` }, "…");
}
function updateStatusLine(name) {
  const el = document.getElementById(`status-${name}`); const m = mod(name);
  if (!el || !m) return;
  el.className = `statusline ${m.status.state}`;
  el.innerHTML = "";
  el.append(h("b", {}, m.status.state.toUpperCase()), " — ", m.status.message,
    h("div", { class: "checks" }, Object.entries(m.status.checks || {}).map(
      ([k, v]) => h("span", { class: "check" + (v ? " ok" : "") }, (v ? "✔ " : "✖ ") + k))));
}

function drawCharts() { for (const c of Object.values(S.charts)) c.chart && c.chart.draw(); }

function addChart(canvas, key, series, valueFn) {
  const chart = new LiveChart(canvas, { series });
  S.charts[key] = { chart, feed: st => { const v = valueFn(st); if (v) chart.push(st.t, v); } };
}

// ------------------------------------------------------------------ launcher (System tab)
// The lab UI starts the team's own launch files (profiles in config/lab_ui.yaml).
function launcherName() {
  return Object.keys(S.system.modules).find(n => S.system.modules[n].type === "launcher");
}
function procInfo(lname, pid) {
  const m = mod(lname);
  return (m && m.status.processes && m.status.processes[pid]) || {};
}
function rvizToggle(lname, p, id) {
  const d = S.system.modules[lname].describe;
  if (!p.rviz_supported) return null;
  const cb = h("input", { type: "checkbox", id, disabled: !d.display_available });
  cb.checked = d.rviz_default;
  return h("label", { class: "small", title: d.display_available ? "Open RViz with the arm"
    : "No display found (DISPLAY / X11 socket): RViz cannot open" }, cb, " with RViz");
}
async function launchAct(lname, action, pid, rvizId) {
  const cb = rvizId && document.getElementById(rvizId);
  const args = { profile: pid };
  if (cb && action !== "stop") args.rviz = cb.checked && !cb.disabled;
  await act(lname, action, args, true).then(() => toast(`${pid}: ${action} sent`, "ok")).catch(() => {});
}

// Banner on a module's tab while the launch profile that provides it is not running.
function launchBanner(name) {
  const lname = launcherName(); if (!lname) return null;
  const p = S.system.modules[lname].describe.profiles.find(x => x.module === name); if (!p) return null;
  const rid = `banner-rviz-${name}`;
  return h("div", { class: "launch-banner", id: `launch-banner-${name}`, style: "display:none" },
    h("span", { id: `launch-banner-text-${name}` }),
    h("button", { class: "primary", id: `launch-banner-btn-${name}`, onclick: () => launchAct(lname, "start", p.id, rid) },
      `Start ${p.title.toLowerCase()}`),
    rvizToggle(lname, p, rid),
    h("a", { href: `#${lname}`, onclick: () => showTab(lname) }, "System tab"));
}
function updateLaunchBanner(name) {
  const el = document.getElementById(`launch-banner-${name}`); if (!el) return;
  const lname = launcherName();
  const p = S.system.modules[lname].describe.profiles.find(x => x.module === name);
  const info = procInfo(lname, p.id), m = mod(name);
  const up = m && m.status.state !== "unavailable";
  el.style.display = up ? "none" : "flex";
  $(`#launch-banner-btn-${name}`).style.display = info.running ? "none" : "";
  $(`#launch-banner-text-${name}`).textContent = info.running
    ? `${p.title} is starting (pid ${info.pid}, ${Math.round(info.uptime_s)} s)… this takes about 15 s.`
    : `${p.title} is not running.` + (info.exit_code !== null && info.exit_code !== undefined && !info.stopped_by_user
      ? ` It exited on its own (code ${info.exit_code}); see its log in the System tab.` : "");
}

function renderLauncher(view, name) {
  const d = S.system.modules[name].describe;
  view.append(statusLine(name),
    h("div", { class: "help" }, "The lab UI runs the arm team's own launch files. Start / stop them here; ",
      "Stop sends Ctrl+C to the whole launch (escalates if it hangs). The red STOP button only halts motion."),
    h("div", { class: "grid" }, d.profiles.map(p => {
      const rid = `rviz-${p.id}`;
      return h("div", { class: "card", style: "grid-column: 1 / -1" },
        h("h2", {}, p.title, h("span", { class: "small mono", id: `proc-${p.id}` }, "…")),
        h("div", { class: "small" }, p.description),
        h("div", { class: "row" },
          h("button", { class: "primary", id: `start-${p.id}`, onclick: () => launchAct(name, "start", p.id, rid) }, "Start"),
          h("button", { id: `stop-${p.id}`, onclick: () => launchAct(name, "stop", p.id) }, "Stop"),
          h("button", { id: `restart-${p.id}`, onclick: () => launchAct(name, "restart", p.id, rid) }, "Restart"),
          rvizToggle(name, p, rid)),
        h("div", { class: "small mono cmd" }, p.command),
        h("pre", { class: "log", id: `log-${p.id}` }, ""));
    })));
  const poll = async () => {
    for (const p of d.profiles) {
      const pre = document.getElementById(`log-${p.id}`); if (!pre) return;
      try {
        const r = await api("POST", `/api/modules/${name}/actions/logs`, { profile: p.id, lines: 300 });
        const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 5;
        pre.textContent = r.result.lines.join("\n") || "(no output yet)";
        if (atEnd) pre.scrollTop = pre.scrollHeight;
      } catch (e) { /* backend restarting */ }
    }
  };
  poll(); S.logTimer = setInterval(poll, 2000);
  updateLauncher(name);
}
function updateLauncher(name) {
  const d = S.system.modules[name].describe;
  for (const p of d.profiles) {
    const el = document.getElementById(`proc-${p.id}`); if (!el) continue;
    const i = procInfo(name, p.id);
    el.textContent = i.running ? `running · pid ${i.pid} · ${Math.round(i.uptime_s)} s${i.rviz ? " · RViz" : ""}`
      : i.exit_code !== null && i.exit_code !== undefined
        ? (i.stopped_by_user ? `stopped · exit code ${i.exit_code}` : `exited on its own · exit code ${i.exit_code}`)
        : "not started";
    const noDisplay = p.needs_display && !d.display_available;
    const start = $(`#start-${p.id}`);
    start.disabled = !!i.running || noDisplay;
    start.title = noDisplay ? "No display found (DISPLAY / X11 socket): RViz cannot open" : "";
    $(`#stop-${p.id}`).disabled = $(`#restart-${p.id}`).disabled = !i.running;
  }
}

// ------------------------------------------------------------------ generic module UI
function actionForms(name, opts = {}) {
  const specs = S.system.modules[name].actions;
  const wrap = h("div");
  for (const a of specs) {
    if (opts.skip && opts.skip.includes(a.name)) continue;
    const inputs = {};
    const fields = Object.entries(a.params).map(([p, spec]) => {
      let input;
      if (spec.type === "boolean") input = h("input", { type: "checkbox" });
      else if (spec.choices) input = h("select", {}, spec.choices.map(c => h("option", { value: c }, c)));
      else if (spec.type === "object") input = h("input", { type: "text", placeholder: '{"Joint_1": 0.5}', size: 30 });
      else input = h("input", { type: spec.type === "string" ? "text" : "number", step: "any" });
      if (spec.default !== null && spec.default !== undefined) {
        if (spec.type === "boolean") input.checked = !!spec.default; else input.value = spec.default;
      }
      inputs[p] = { input, spec };
      return h("label", { class: "small", title: spec.description },
        `${p}${spec.required ? "*" : ""}${spec.unit ? " [" + spec.unit + "]" : ""} `, input);
    });
    const run = async () => {
      const args = {};
      for (const [p, { input, spec }] of Object.entries(inputs)) {
        if (spec.type === "boolean") args[p] = input.checked;
        else if (input.value === "") continue;
        else if (spec.type === "object") { try { args[p] = JSON.parse(input.value); } catch { return toast(`${p}: invalid JSON`, "err"); } }
        else if (spec.type === "number" || spec.type === "integer") args[p] = Number(input.value);
        else args[p] = input.value;
      }
      const r = await act(name, a.name, args);
      if (r) addEvent({ t: Date.now() / 1000, level: "info", source: name, message: `${a.name} → ${JSON.stringify(r)}` });
    };
    wrap.append(h("div", { class: "action-form" },
      h("div", { class: "row" }, h("button", { class: a.moves_hardware ? "primary" : "", onclick: run }, a.name),
        h("span", { class: "desc" }, a.description)),
      fields.length ? h("div", { class: "row" }, fields) : null));
  }
  return wrap;
}

function renderGenericModule(view, name) {
  view.append(statusLine(name),
    h("div", { class: "grid" },
      h("div", { class: "card" }, h("h2", {}, "Telemetry"), h("div", { class: "kv", id: `kv-${name}` })),
      h("div", { class: "card" }, h("h2", {}, "Actions"), actionForms(name))));
}
function updateGeneric(name) {
  const kv = document.getElementById(`kv-${name}`); if (!kv) return;
  kv.innerHTML = "";
  for (const [k, v] of Object.entries(telem(name))) kv.append(h("div", {}, k), h("div", { class: "mono" }, fmt(v)));
}

// ------------------------------------------------------------------ arm UI
// Angles are stored in radians everywhere (API, telemetry, experiments); S.unit only
// changes what the operator sees and types.
const toU = r => (S.unit === "deg" ? r * 180 / Math.PI : r);
const fromU = v => (S.unit === "deg" ? v * Math.PI / 180 : v);
const decU = () => (S.unit === "deg" ? 2 : 4);      // displayed decimals: 0.01 deg / 0.0001 rad
const fmtU = r => (typeof r === "number" && isFinite(r) ? fix(toU(r), decU()) : "—");
const unitLbl = () => (S.unit === "deg" ? "°" : "rad");
const JOG_STEPS = { deg: [1, 5, 10, 15, 45], rad: [0.02, 0.05, 0.1, 0.25, 0.5] };
const THUMB_PX = 16;   // width of the range-input thumb (see .slwrap input in style.css)

function gripPct(d, q) {
  const g = d.gripper;
  return typeof q === "number" ? Math.max(0, Math.min(100, (q - g.closed) / (g.open - g.closed) * 100)) : NaN;
}
// mm needs a measured calibration (arm_description/config/gripper_heads.yaml); NaN otherwise
const pctToMm = (d, p) => (d.gripper.calibrated ? d.gripper.closed_mm + (d.gripper.open_mm - d.gripper.closed_mm) * p / 100 : NaN);
const mmToPct = (d, mm) => (mm - d.gripper.closed_mm) / (d.gripper.open_mm - d.gripper.closed_mm) * 100;
const mmTxt = (d, p) => (d.gripper.calibrated ? ` · ${fix(pctToMm(d, p), 1)} mm` : "");

// Red tick at the actual value + band to the pending target; hidden when nothing is pending.
function placeDelta(id, cur, pending, lo, hi) {
  const mark = document.getElementById(`mark-${id}`), band = document.getElementById(`band-${id}`);
  if (!mark) return;
  if (typeof cur !== "number" || pending === undefined) { mark.style.display = band.style.display = "none"; return; }
  const frac = v => Math.max(0, Math.min(1, (v - lo) / (hi - lo)));
  const at = f => `calc(${THUMB_PX / 2}px + (100% - ${THUMB_PX}px) * ${f})`;
  const a = Math.min(frac(cur), frac(pending)), b = Math.max(frac(cur), frac(pending));
  mark.style.left = at(frac(cur)); mark.style.display = "block";
  band.style.left = at(a); band.style.width = `calc((100% - ${THUMB_PX}px) * ${b - a})`; band.style.display = "block";
}

function renderArm(view, name) {
  const d = S.system.modules[name].describe;
  const armJoints = d.joints.filter(j => !j.gripper);
  const colorOf = {}; armJoints.forEach((j, i) => (colorOf[j.name] = JOINT_COLORS[i % JOINT_COLORS.length]));

  // --- one row per joint: label | absolute angle slider | angle box | jog -/+ -----------
  const rows = armJoints.map((j, i) => {
    const step = S.unit === "deg" ? 0.5 : 0.01;          // slider drag resolution
    const fine = 10 ** -decU();                           // typed/displayed resolution
    // snap the range to the step grid so typed/dragged values land exactly (e.g. 45.0, not 45.1)
    const lo = Math.ceil(toU(j.lower ?? -Math.PI) / step) * step, hi = Math.floor(toU(j.upper ?? Math.PI) / step) * step;
    const slider = h("input", { type: "range", min: lo, max: hi, step, id: `sl-${j.name}`,
      title: "Target angle (absolute). Drag, then Plan & Execute. Red tick = actual angle." });
    // red tick = actual angle (last executed motion); band = actual -> pending target
    const sliderWrap = h("div", { class: "slwrap", "data-lo": lo, "data-hi": hi },
      h("div", { class: "delta-band", id: `band-${j.name}` }),
      slider,
      h("div", { class: "actual-mark", id: `mark-${j.name}`, title: "actual angle" }));
    const num = h("input", { type: "number", min: lo, max: hi, step: fine, id: `num-${j.name}`,
      title: `Type a precise target (${fine} ${unitLbl()} resolution)` });
    // tol: how close to the actual angle counts as "no change" (half the input's resolution)
    const setTarget = (v, tol) => {
      const cur = telem(name)[`${j.name}.pos`];
      if (typeof cur === "number" && Math.abs(Number(v) - toU(cur)) <= tol / 2 + 1e-9) delete S.armDirty[j.name];
      else S.armDirty[j.name] = fromU(Number(v));
      updateArm(name);
    };
    slider.oninput = () => setTarget(slider.value, step);
    num.onchange = () => setTarget(num.value, fine);
    // −/+ only move the pending target by one step and preview it (plan only, never executes)
    const jog = sign => {
      const cur = telem(name)[`${j.name}.pos`];
      const base = S.armDirty[j.name] ?? cur;
      if (typeof base !== "number") return;
      const lim = [j.lower ?? -Math.PI, j.upper ?? Math.PI];
      setTarget(toU(Math.max(lim[0], Math.min(lim[1], base + sign * S.armStep))), fine);
      if (Object.keys(S.armDirty).length)
        act(name, "move_joints", { positions: { ...S.armDirty }, velocity_scaling: S.armVel, plan_only: true }, true)
          .catch(() => {});   // error already shown as a toast; the target stays pending
      else act(name, "clear_preview", {}, true);
    };
    return h("div", { class: "joint", id: `row-${j.name}`,
        onmouseenter: () => (S.armHover = j.name), onmouseleave: () => (S.armHover = null) },
      h("div", { class: "jname" },
        h("div", { class: "name" }, h("span", { class: "chip", style: `background:${colorOf[j.name]}` }, `J${i + 1}`),
          " ", j.label || j.name),
        h("div", { class: "cur", id: `cur-${j.name}` }, "—")),
      sliderWrap, num,
      h("div", { class: "jog" },
        h("button", { title: "−step: change the pending target and preview it (does not move the arm)", onclick: () => jog(-1) }, "−"),
        h("button", { title: "+step: change the pending target and preview it (does not move the arm)", onclick: () => jog(+1) }, "+"),
        h("button", { class: "undo", id: `undo-${j.name}`, disabled: true,
          title: "Undo this joint's pending change (target back to the actual angle)",
          onclick: () => { delete S.armDirty[j.name]; updateArm(name);
            act(name, "clear_preview", {}, true); } }, "↺")));   // any shown preview is now stale
  });

  const MIN_MOVE_RAD = 0.001;   // MoveIt time parameterization (upstream pipeline) drops smaller changes
  const go = async planOnly => {
    if (!Object.keys(S.armDirty).length) return toast("Nothing to do: drag a slider (or type an angle) first", "err");
    const t = telem(name);
    const tiny = Object.entries(S.armDirty).filter(([jn, v]) => Math.abs(v - (t[`${jn}.pos`] ?? v)) < MIN_MOVE_RAD);
    if (tiny.length === Object.keys(S.armDirty).length)
      return toast(`Change too small: MoveIt (team config) does not execute moves under ${fix(toU(MIN_MOVE_RAD), decU())} ${unitLbl()} per joint`, "err");
    if (tiny.length) toast(`${tiny.map(([jn]) => jn).join(", ")}: change under ${fix(toU(MIN_MOVE_RAD), decU())} ${unitLbl()}, MoveIt may not move it`, "err");
    const r = await act(name, "move_joints", { positions: { ...S.armDirty }, velocity_scaling: S.armVel, plan_only: planOnly }, true);
    if (planOnly) toast("Preview: the green ghost (here: dashed, in RViz: green) shows the target. Plan & Execute to run it.", "ok");
    else { S.armDirty = {}; if (r && r.note) toast(r.note, "err"); else toast("Executed", "ok"); }
  };

  // --- controls -------------------------------------------------------------------
  const unitBtn = u => h("button", { class: S.unit === u ? "primary" : "",
    onclick: () => { S.unit = u; localStorage.setItem("armlab.unit", u); showTab(S.tab); } }, u === "deg" ? "degrees" : "radians");
  const steps = JOG_STEPS[S.unit];
  const curStep = toU(S.armStep);
  const stepSel = h("select", { onchange: e => (S.armStep = fromU(Number(e.target.value))) },
    steps.map(v => h("option", { value: v, selected: Math.abs(v - curStep) < 1e-6 }, `${v} ${unitLbl()}`)));
  if (!steps.some(v => Math.abs(v - curStep) < 1e-6)) { S.armStep = fromU(steps[1]); stepSel.value = steps[1]; }
  const vel = h("input", { type: "range", min: 0.05, max: 1, step: 0.05, value: S.armVel });
  const velLbl = h("span", { class: "mono small" }, `${Math.round(S.armVel * 100)} %`);
  vel.oninput = () => { S.armVel = Number(vel.value); velLbl.textContent = `${Math.round(S.armVel * 100)} %`; };

  const poses = (d.named_poses[d.planning_group] || []).map(p =>
    h("button", { onclick: () => { S.armDirty = {}; act(name, "move_named", { name: p, velocity_scaling: S.armVel }); } }, p));

  // --- gripper: 0 % = closed, 100 % = open; the slider follows the real gripper -----
  // back on the actual opening (within 0.5 %, i.e. half a slider step) = no change
  const setGrip = pct => {
    const actual = gripPct(d, telem(name)[`${d.gripper.joint}.pos`]);
    S.gripDirty = isFinite(actual) && Math.abs(pct - actual) <= 0.5 ? null : pct;
    updateArm(name);
  };
  const gripSlider = h("input", { type: "range", min: 0, max: 100, step: 1, id: "grip-sl",
    oninput: e => setGrip(Number(e.target.value)) });
  const cal = d.gripper.calibrated;
  const mmBox = h("input", { type: "number", id: "grip-mm", step: 0.5, disabled: !cal,
    title: cal ? "Target finger gap" : "Not calibrated: measure the finger gap and add it to arm_description/config/gripper_heads.yaml",
    min: cal ? Math.min(d.gripper.closed_mm, d.gripper.open_mm) : undefined,
    max: cal ? Math.max(d.gripper.closed_mm, d.gripper.open_mm) : undefined,
    onchange: e => setGrip(Math.max(0, Math.min(100, mmToPct(d, Number(e.target.value))))) });
  const gripCmd = (args) => { S.gripDirty = null; act(name, "gripper", args); };
  // gripper head (hot-swappable; list comes from arm_description/config/gripper_heads.yaml)
  const heads = d.gripper.heads || [];
  const headSel = h("select", { disabled: !heads.length, title: heads.length ? "Mounted gripper head" : "No gripper heads configured yet (arm_description/config/gripper_heads.yaml)",
      onchange: async e => {
        try { await act(name, "set_gripper_head", { name: e.target.value }, true); S.gripDirty = null;
          S.system = await api("GET", "/api/system"); showTab(S.tab); toast(`gripper head: ${e.target.value || "default"}`, "ok"); }
        catch (err) { e.target.value = d.gripper.head || ""; } } },
    heads.length ? [h("option", { value: "" }, "— default —"), ...heads.map(n => h("option", { value: n, selected: n === d.gripper.head }, n))]
                 : [h("option", { value: "" }, "")]);

  const armView = h("canvas", { class: "armview", id: "armview" });
  const chartCanvas = h("canvas", { class: "chart" });

  view.append(statusLine(name), launchBanner(name),
    h("div", { class: "help" }, "Sliders show the joint's actual angle. Drag one to set a new target (highlighted), ",
      "then Plan & Execute. MoveIt checks collisions and limits. Esc = STOP."),
    h("div", { class: "grid" },
      h("div", { class: "card", style: "grid-column: 1 / -1" },
        h("h2", {}, "Joints", h("span", { class: "row", style: "margin:0" }, unitBtn("deg"), unitBtn("rad"))),
        rows,
        h("div", { class: "row" },
          h("button", { class: "primary", id: "btn-exec", onclick: () => go(false) }, "Plan & Execute"),
          h("button", { id: "btn-preview", onclick: () => go(true), title: "Plan only; the plan plays in RViz as a green ghost" }, "Preview (plan only)"),
          h("button", { id: "btn-discard", onclick: () => { S.armDirty = {}; updateArm(name); act(name, "clear_preview", {}, true); } }, "Discard changes"),
          h("span", { class: "small", id: "dirty-count" })),
        h("div", { class: "row" },
          h("span", { class: "small" }, "jog step"), stepSel,
          h("span", { class: "small" }, "speed"), vel, velLbl)),
      h("div", { class: "card", style: "grid-column: 1 / -1" },
        h("h2", {}, "Gripper", h("span", { class: "row", style: "margin:0" },
          h("span", { class: "small" }, "head"), headSel,
          h("span", { class: "small mono" }, cal ? `range ${fmt(d.gripper.closed_mm, 1)}–${fmt(d.gripper.open_mm, 1)} mm`
            : "mm: not calibrated"))),
        h("div", { class: "joint", id: "grip-row" },
          h("div", { class: "jname" }, h("div", { class: "name" }, "Opening (closed ↔ open)"),
            h("div", { class: "cur", id: "cur-grip" }, "—")),
          h("div", { class: "slwrap", "data-lo": 0, "data-hi": 100 },
            h("div", { class: "delta-band", id: "band-grip" }), gripSlider,
            h("div", { class: "actual-mark", id: "mark-grip", title: "actual opening" })),
          h("label", { class: "small", title: "Target finger gap" }, mmBox, " mm"),
          h("div", { class: "jog" },
            h("button", { class: "undo", id: "grip-undo", disabled: true, title: "Reset to the actual opening",
              onclick: () => { S.gripDirty = null; updateArm(name); } }, "↺"))),
        h("div", { class: "row" },
          h("button", { id: "grip-set", class: "primary", disabled: true,
            onclick: () => gripCmd({ command: "percent", percent: S.gripDirty }) }, "Set opening"),
          h("button", { onclick: () => gripCmd({ command: "open" }) }, "Open fully"),
          h("button", { onclick: () => gripCmd({ command: "close" }) }, "Close fully"))),
      h("div", { class: "card" }, h("h2", {}, "Arm view", h("span", { class: "small" }, "solid = actual · dashed = pending target")),
        armView,
        h("div", { class: "small" }, "Side view is drawn in the arm's own plane (J1 rotation removed); top view shows J1. Hover a joint row to highlight it.")),
      h("div", { class: "card" }, h("h2", {}, "Named poses (SRDF)"), h("div", { class: "row" }, poses)),
      h("div", { class: "card" }, h("h2", {}, `Joint positions [${S.unit === "deg" ? "deg" : "rad"}]`), chartCanvas),
      h("div", { class: "card", style: "grid-column: 1 / -1" },
        h("details", {}, h("summary", {}, "All arm actions (auto-generated forms, radians)"), actionForms(name)))));

  addChart(chartCanvas, "arm", armJoints.map((j, i) => ({ key: j.name, label: `J${i + 1}`, color: colorOf[j.name] })), st => {
    const t = (st.modules[name] || {}).telemetry || {};
    const v = {}; for (const j of armJoints) v[j.name] = typeof t[`${j.name}.pos`] === "number" ? toU(t[`${j.name}.pos`]) : undefined;
    return v;
  });
  S.charts.armview = { chart: { draw: () => drawArmView(name, colorOf) } };
  updateArm(name);
}

function updateArm(name) {
  const t = telem(name);
  const d = S.system.modules[name].describe;
  for (const j of d.joints) {
    const cur = t[`${j.name}.pos`];
    if (j.gripper) {
      const el = $("#cur-grip"), sl = $("#grip-sl"), mm = $("#grip-mm");
      if (!el) continue;
      const pct = gripPct(d, cur), pend = S.gripDirty;
      el.textContent = isFinite(pct)
        ? `actual ${fix(pct, 0)} %${mmTxt(d, pct)}` +
          (pend !== null ? `  →  target ${fix(pend, 0)} %${mmTxt(d, pend)}` : "")
        : "—";
      const shown = pend !== null ? pend : pct;
      if (isFinite(shown)) {
        if (document.activeElement !== sl) sl.value = shown;
        if (document.activeElement !== mm && d.gripper.calibrated) mm.value = fix(pctToMm(d, shown), 1);
      }
      $("#grip-row").classList.toggle("dirty", pend !== null);
      $("#grip-undo").disabled = $("#grip-set").disabled = pend === null;
      placeDelta("grip", isFinite(pct) ? pct : undefined, pend === null ? undefined : pend, 0, 100);
      continue;
    }
    const row = document.getElementById(`row-${j.name}`);
    if (!row) continue;
    const pending = S.armDirty[j.name];
    const shown = pending !== undefined ? pending : cur;
    $(`#cur-${j.name}`).textContent = `actual ${fmtU(cur)} ${unitLbl()}` + (pending !== undefined ? `  →  ${fmtU(pending)} ${unitLbl()}` : "");
    row.classList.toggle("dirty", pending !== undefined);
    $(`#undo-${j.name}`).disabled = pending === undefined;
    const sl = $(`#sl-${j.name}`), num = $(`#num-${j.name}`);
    if (typeof shown === "number") {
      if (document.activeElement !== sl) sl.value = toU(shown);
      if (document.activeElement !== num) num.value = fix(toU(shown), decU());
    }
    // actual-angle tick + actual->target band: only while this joint has a pending change
    const wrap = sl.parentElement, lo = Number(wrap.dataset.lo), hi = Number(wrap.dataset.hi);
    placeDelta(j.name, cur === undefined ? undefined : toU(cur),
      pending === undefined ? undefined : toU(pending), lo, hi);
  }
  const n = Object.keys(S.armDirty).length;
  const dc = $("#dirty-count");
  if (dc) dc.textContent = n ? `${n} joint(s) with a pending target` : "no pending changes";
  for (const id of ["btn-exec", "btn-preview", "btn-discard"]) { const b = document.getElementById(id); if (b) b.disabled = !n; }
}

// ---- 2-D arm view: forward kinematics from the URDF joints sent by the backend -------
function mat(rpy, xyz) {
  const [r, p, y] = rpy, [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)];
  return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
          [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
          [-sp, cp * sr, cp * cr, xyz[2]], [0, 0, 0, 1]];
}
function axisRot(ax, q) {  // Rodrigues
  const n = Math.hypot(...ax) || 1, [x, y, z] = ax.map(v => v / n), c = Math.cos(q), s = Math.sin(q), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0], [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0],
          [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0], [0, 0, 0, 1]];
}
function mul(A, B) { return A.map((r, i) => B[0].map((_, j) => r.reduce((s, _v, k) => s + A[i][k] * B[k][j], 0))); }
function apply(T, p) { return [0, 1, 2].map(i => T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3]); }

function forwardKinematics(chain, q) {
  const byChild = {}; chain.forEach(j => (byChild[j.child] = j));
  const children = {}; chain.forEach(j => (children[j.parent] = children[j.parent] || []).push(j));
  const root = chain.map(j => j.parent).find(l => !byChild[l]) || "base_link";
  const links = { [root]: mat([0, 0, 0], [0, 0, 0]) }, joints = {};
  const val = j => (j.mimic ? (q[j.mimic.joint] || 0) * j.mimic.multiplier + j.mimic.offset : (q[j.name] || 0));
  const walk = link => (children[link] || []).forEach(j => {
    let T = mul(links[link], mat(j.rpy, j.xyz));
    joints[j.name] = T;
    if (j.type === "revolute" || j.type === "continuous") T = mul(T, axisRot(j.axis, val(j)));
    else if (j.type === "prismatic") T = mul(T, mat([0, 0, 0], j.axis.map(a => a * val(j))));
    links[j.child] = T;
    walk(j.child);
  });
  walk(root);
  return { links, joints };
}

function drawArmView(name, colorOf) {
  const c = $("#armview"); if (!c || !S.system) return;
  const d = S.system.modules[name].describe, chain = d.kinematics || [];
  const dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (!W || !H) return;
  if (c.width !== W * dpr) { c.width = W * dpr; c.height = H * dpr; }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  if (!chain.length) { g.fillStyle = "#8a99a8"; g.fillText("waiting for /robot_description…", 10, 20); return; }

  const armJoints = d.joints.filter(j => !j.gripper).map(j => j.name);
  const t = telem(name), cur = {};
  for (const j of d.joints) cur[j.name] = t[`${j.name}.pos`] || 0;
  const target = { ...cur, ...S.armDirty };
  const hasTarget = Object.keys(S.armDirty).length > 0;

  // path of links from the root to the last arm joint's child, plus the fingers
  const byName = {}; chain.forEach(j => (byName[j.name] = j));
  const lastChild = byName[armJoints[armJoints.length - 1]]?.child;
  const fingers = chain.filter(j => j.parent === lastChild && j.type === "prismatic");
  const FINGER = [[-0.015, 0, -0.02], [-0.015, 0, 0.073]];   // finger link points (mesh extent)
  const TOOL = [0, 0, -0.18];                                  // between the fingers, in the wrist frame

  const geometry = (q, sideView) => {
    const qq = { ...q }; if (sideView) qq[armJoints[0]] = 0;
    const fk = forwardKinematics(chain, qq);
    const pts = [[0, 0, 0], ...armJoints.map(n => apply(fk.joints[n], [0, 0, 0]))];
    const tool = apply(fk.links[lastChild], TOOL);
    const fingerSegs = fingers.map(f => FINGER.map(p => apply(fk.links[f.child], p)));
    return { pts, tool, fingerSegs, wrist: apply(fk.links[lastChild], [0, 0, 0]) };
  };

  // two panels: side (horizontal = -x, vertical = z) and top (horizontal = -x, vertical = -y)
  const panels = [
    { title: "side", x0: 0, w: W * 0.58, proj: p => [-p[0], p[2]], side: true, xr: [-0.35, 1.15], yr: [-0.45, 1.05] },
    { title: "top", x0: W * 0.6, w: W * 0.4, proj: p => [-p[0], -p[1]], side: false, xr: [-1.15, 1.15], yr: [-1.15, 1.15] },
  ];
  for (const P of panels) {
    const s = Math.min((P.w - 16) / (P.xr[1] - P.xr[0]), (H - 26) / (P.yr[1] - P.yr[0]));
    const ox = P.x0 + 8 + (P.w - 16 - s * (P.xr[1] - P.xr[0])) / 2, oy = 18;
    const X = p => ox + (P.proj(p)[0] - P.xr[0]) * s, Y = p => oy + (P.yr[1] - P.proj(p)[1]) * s;
    g.strokeStyle = "#2b3643"; g.lineWidth = 1; g.strokeRect(P.x0 + 4, 4, P.w - 8, H - 8);
    g.fillStyle = "#8a99a8"; g.font = "11px system-ui"; g.fillText(P.title === "side" ? "side view" : "top view", P.x0 + 10, 16);
    if (P.side) { g.strokeStyle = "#3a4654"; g.beginPath(); g.moveTo(X([0.35, 0, 0]), Y([0, 0, 0])); g.lineTo(X([-1.15, 0, 0]), Y([0, 0, 0])); g.stroke(); }
    else { g.strokeStyle = "#3a4654"; g.beginPath(); g.arc(X([0, 0.1, 0]), Y([0, 0.1, 0]), 0.9 * s, 0, 2 * Math.PI); g.stroke(); }

    const drawArm = (q, ghost) => {
      const G = geometry(q, P.side);
      g.setLineDash(ghost ? [5, 4] : []);
      g.lineCap = "round";
      for (let i = 0; i < G.pts.length - 1; i++) {
        g.strokeStyle = ghost ? "#b48cff" : "#9fb3c8"; g.lineWidth = ghost ? 2 : 5;
        g.beginPath(); g.moveTo(X(G.pts[i]), Y(G.pts[i])); g.lineTo(X(G.pts[i + 1]), Y(G.pts[i + 1])); g.stroke();
      }
      g.strokeStyle = ghost ? "#b48cff" : "#9fb3c8"; g.lineWidth = ghost ? 2 : 4;
      const last = G.pts[G.pts.length - 1];
      g.beginPath(); g.moveTo(X(last), Y(last)); g.lineTo(X(G.wrist), Y(G.wrist)); g.lineTo(X(G.tool), Y(G.tool)); g.stroke();
      g.lineWidth = ghost ? 2 : 3; g.strokeStyle = ghost ? "#b48cff" : "#f2b84b";
      for (const [a, b] of G.fingerSegs) { g.beginPath(); g.moveTo(X(a), Y(a)); g.lineTo(X(b), Y(b)); g.stroke(); }
      g.setLineDash([]);
      if (ghost) return;
      armJoints.forEach((n, i) => {
        const p = G.pts[i + 1], hot = S.armHover === n || S.armDirty[n] !== undefined;
        g.fillStyle = colorOf[n]; g.beginPath(); g.arc(X(p), Y(p), hot ? 9 : 6.5, 0, 2 * Math.PI); g.fill();
        if (S.armHover === n) { g.strokeStyle = "#fff"; g.lineWidth = 2; g.stroke(); }
        // labels: alternate sides so close joints (J1/J2, J4/J5) stay readable; top view only labels the hovered joint and J1
        if (!P.side && !(S.armHover === n || i === 0)) return;
        g.fillStyle = "#dfe6ee"; g.font = `${hot ? "bold " : ""}12px system-ui`;
        const left = i % 2 === 0;
        g.fillText(`J${i + 1}`, X(p) + (left ? -30 : 12), Y(p) + (left ? 14 : -8));
      });
    };
    if (hasTarget) drawArm(target, true);
    drawArm(cur, false);
  }
}

// ------------------------------------------------------------------ drill UI
function renderDrill(view, name) {
  const d = S.system.modules[name].describe;
  const yMax = d.y_range_mm[1];
  const tgt = h("input", { type: "number", value: 100, min: 0, max: yMax, step: 1 });
  const spd = h("input", { type: "number", value: 5, min: 0.1, max: d.max_speed_mm_s, step: 0.1 });
  const pct = h("input", { type: "range", min: -100, max: 100, step: 5, value: 0 });
  const pctLbl = h("span", { class: "mono small" }, "0 %");
  pct.oninput = () => (pctLbl.textContent = `${pct.value} %`);
  const depth = h("input", { type: "number", value: 380, min: 0, max: yMax });
  const dspd = h("input", { type: "number", value: 2, min: 0.1, max: d.max_speed_mm_s, step: 0.1 });
  const dpct = h("input", { type: "number", value: 60, min: -100, max: 100 });
  const yCanvas = h("canvas", { class: "chart" }), fCanvas = h("canvas", { class: "chart" });
  const confirmAct = (a, msg) => () => confirm(msg) && act(name, a);

  view.append(statusLine(name),
    h("div", { class: "help" }, d.convention, ". Commands go through the upstream drill_arm_ros_bridge (fake Teensy in simulation)."),
    h("div", { class: "grid" },
      h("div", { class: "card" }, h("h2", {}, "Axis"),
        h("div", { class: "row", style: "align-items:flex-start;gap:18px" },
          h("div", { class: "gauge", title: "Y position (top = 0 mm)" },
            h("div", { class: "bit", id: "dr-bit" }), h("div", { class: "tgt", id: "dr-tgt" })),
          h("div", { class: "kv", id: "dr-kv" }))),
      h("div", { class: "card" }, h("h2", {}, "Commands"),
        h("div", { class: "row" },
          h("button", { onclick: () => act(name, "boot") }, "Boot (home+tare+cal)"),
          h("button", { onclick: () => act(name, "home") }, "Home"),
          h("button", { onclick: () => act(name, "tare") }, "Tare"),
          h("button", { onclick: () => act(name, "clear_fault") }, "Clear fault"),
          h("button", { onclick: confirmAct("set_home", "Declare the CURRENT position as Y=0 without moving?") }, "Set home"),
          h("button", { class: "danger", onclick: () => act(name, "estop") }, "E-STOP")),
        h("div", { class: "row" }, h("span", { class: "small" }, "Move to"), tgt, h("span", { class: "small" }, "mm at"), spd,
          h("span", { class: "small" }, "mm/s"),
          h("button", { class: "primary", onclick: () => act(name, "move_y", { target_mm: Number(tgt.value), speed_mm_s: Number(spd.value) }) }, "Go")),
        h("div", { class: "row" }, h("span", { class: "small" }, "Jog"),
          [-50, -10, -1, 1, 10, 50].map(dm => h("button", { onclick: () => act(name, "move_rel", { delta_mm: dm, speed_mm_s: Number(spd.value) }, true) }, (dm > 0 ? "+" : "") + dm))),
        h("div", { class: "row" }, h("span", { class: "small" }, "Drill"), pct, pctLbl,
          h("button", { onclick: () => act(name, "set_drill", { percent: Number(pct.value) }) }, "Set"),
          h("button", { onclick: () => { pct.value = 0; pctLbl.textContent = "0 %"; act(name, "set_drill", { percent: 0 }); } }, "Off")),
        h("div", { class: "row" }, h("span", { class: "small" }, "Drill to depth"), depth, h("span", { class: "small" }, "mm @"), dspd,
          h("span", { class: "small" }, "mm/s, power"), dpct, h("span", { class: "small" }, "%"),
          h("button", { class: "primary", onclick: () => act(name, "drill_to_depth", { depth_mm: Number(depth.value), speed_mm_s: Number(dspd.value), drill_percent: Number(dpct.value) }) }, "Drill"))),
      h("div", { class: "card" }, h("h2", {}, "Y position [mm]"), yCanvas),
      h("div", { class: "card" }, h("h2", {}, "Force [g]"), fCanvas),
      h("div", { class: "card", style: "grid-column: 1 / -1" },
        h("details", {}, h("summary", {}, "All drill actions (auto-generated forms)"), actionForms(name)))));
  addChart(yCanvas, "dy", [{ key: "y", label: "Y" }, { key: "target", label: "target" }], st => {
    const t = (st.modules[name] || {}).telemetry || {}; return { y: t.y_mm, target: t.target_mm };
  });
  addChart(fCanvas, "df", [{ key: "f", label: "force" }, { key: "d", label: "drill %×100", color: "#f2b84b" }], st => {
    const t = (st.modules[name] || {}).telemetry || {}; return { f: t.force_g, d: (t.drill_pct || 0) * 100 };
  });
}

function updateDrill(name) {
  const t = telem(name), d = S.system.modules[name].describe;
  const yMax = d.y_range_mm[1];
  const bit = $("#dr-bit"), tg = $("#dr-tgt"), kv = $("#dr-kv");
  if (!bit) return;
  bit.style.height = `${Math.max(2, (t.y_mm || 0) / yMax * 100)}%`;
  tg.style.top = `${(t.target_mm || 0) / yMax * 100}%`;
  const faultCode = t.fault | 0;
  const rows = [
    ["Y", `${fmt(t.y_mm, 2)} mm`], ["Target", `${fmt(t.target_mm, 2)} mm`], ["Speed", `${fmt(t.speed_mm_s, 2)} mm/s`],
    ["Drill", `${t.drill_pct ?? "—"} %`], ["Force", `${fmt(t.force_g, 1)} g${t.force_warn ? " ⚠" : ""}`],
    ["ToF", t.tof_valid ? `${t.tof_mm} mm` : "invalid"],
    ["Homed", t.homed ? "yes" : "NO"], ["Moving", t.moving ? "yes" : "no"], ["Top limit", t.limit_top ? "pressed" : "free"],
    ["Calibrating", t.calibrating ? "yes" : "no"],
    ["Fault", t.fault_active ? `${faultCode}: ${d.faults[faultCode] || "?"}` : "none"],
  ];
  kv.innerHTML = "";
  for (const [k, v] of rows) kv.append(h("div", {}, k), h("div", { class: "mono" }, v));
}

// ------------------------------------------------------------------ experiments UI
async function renderExperiments(view) {
  const list = h("tbody");
  const editor = h("textarea", { spellcheck: "false", placeholder: "Select an experiment or write a new one…" });
  const idInput = h("input", { type: "text", placeholder: "my_experiment.yaml", size: 28 });
  const validation = h("div", { class: "small mono", style: "white-space:pre-wrap" });
  const load = async id => {
    S.selectedExp = id; idInput.value = id;
    editor.value = await api("GET", `/api/experiments/${encodeURIComponent(id)}`);
    validation.textContent = "";
  };
  const refresh = async () => {
    const exps = await api("GET", "/api/experiments");
    list.innerHTML = "";
    for (const e of exps) {
      list.append(h("tr", {},
        h("td", {}, h("a", { href: "#experiments", onclick: ev => { ev.preventDefault(); load(e.id); } }, e.name),
          h("div", { class: "small" }, e.id)),
        h("td", { class: "small" }, e.valid ? `${e.steps} steps · needs ${(e.requires || []).join(", ") || "—"}` : h("span", { style: "color:var(--err)" }, e.error)),
        h("td", {}, h("button", { class: "primary", disabled: !e.valid, onclick: () => runExp(e.id) }, "Run"))));
    }
  };
  const validateNow = async () => {
    const r = await api("POST", "/api/experiments/validate", editor.value, true);
    validation.textContent = r.ok ? `✔ valid: "${r.name}", ${r.steps.length} steps:\n` + r.steps.map((s, i) => `  ${i + 1}. [${s.id}] ${s.do} ${JSON.stringify(s.with)}`).join("\n") : `✖ ${r.error}`;
    validation.style.color = r.ok ? "var(--ok)" : "var(--err)";
    return r.ok;
  };
  const save = async () => {
    let id = idInput.value.trim(); if (!id) return toast("give the experiment a file name", "err");
    if (!/\.ya?ml$/.test(id)) id += ".yaml";
    try { await api("PUT", `/api/experiments/${encodeURIComponent(id)}`, editor.value, true); toast("saved", "ok"); idInput.value = id; refresh(); }
    catch (e) { toast(e.message, "err"); }
  };
  view.append(h("div", { class: "help" },
    "An experiment is a YAML list of steps (module actions, wait, mark, repeat). Each run is recorded to runs/<id>/ ",
    "(telemetry.csv, events.jsonl, meta.json). See docs/experiments.md for the format."),
    h("div", { class: "grid" },
      h("div", { class: "card" }, h("h2", {}, "Experiments", h("button", { onclick: refresh }, "↻")),
        h("table", {}, h("thead", {}, h("tr", {}, h("th", {}, "Name"), h("th", {}, "Steps"), h("th", {}, ""))), list),
        h("h2", { style: "margin-top:16px" }, "Runner"), h("div", { id: "runnerCard" }, "idle")),
      h("div", { class: "card" }, h("h2", {}, "Editor"),
        h("div", { class: "row" }, idInput,
          h("button", { onclick: validateNow }, "Validate"), h("button", { onclick: save }, "Save"),
          h("button", { class: "primary", onclick: async () => { if (await validateNow()) { await save(); runExp(idInput.value); } } }, "Save & Run")),
        editor, validation)));
  await refresh();
  if (S.selectedExp) load(S.selectedExp);
}

async function runExp(id) {
  try { const r = await api("POST", `/api/experiments/${encodeURIComponent(id)}/run`); toast(`run started: ${r.run_id}`, "ok"); }
  catch (e) { toast(e.message, "err"); }
}

function updateRunnerCard() {
  const el = $("#runnerCard"); if (!el || !S.state) return;
  const r = S.state.runner || {};
  el.innerHTML = "";
  if (r.running) {
    el.append(h("div", {}, h("b", {}, r.name), " — step ", `${r.step}/${r.total_steps}`),
      h("div", { class: "small mono" }, r.current),
      h("div", { class: "progress", style: "margin:8px 0" }, h("div", { style: `width:${100 * r.step / Math.max(1, r.total_steps)}%` })),
      h("button", { class: "danger", onclick: () => api("POST", "/api/runs/abort") }, "Abort run"));
  } else {
    el.append(h("span", { class: "small" }, "idle"),
      r.last_run_id ? h("div", { class: "small" }, "last: ", h("span", { class: `tag ${r.last_status}` }, r.last_status), " ", r.last_run_id) : null);
  }
}

// ------------------------------------------------------------------ runs UI
async function renderRuns(view) {
  const body = h("tbody"); const detail = h("div");
  const refresh = async () => {
    const runs = await api("GET", "/api/runs");
    body.innerHTML = "";
    for (const r of runs) {
      const files = ["telemetry.csv", "events.jsonl", "meta.json", "experiment.yaml"].map(f =>
        h("a", { href: `/api/runs/${r.run_id}/files/${f}`, style: "margin-right:8px" }, f));
      body.append(h("tr", {},
        h("td", {}, h("a", { href: "#runs", onclick: async e => { e.preventDefault(); showRun(r.run_id, detail); } }, r.name),
          h("div", { class: "small mono" }, r.run_id)),
        h("td", {}, h("span", { class: `tag ${r.status}` }, r.status)),
        h("td", { class: "small" }, timeStr(r.started_at)),
        h("td", { class: "small" }, r.duration_s ? `${r.duration_s.toFixed(1)} s` : "—"),
        h("td", { class: "small" }, files)));
    }
    if (!runs.length) body.append(h("tr", {}, h("td", { colspan: 5, class: "small" }, "No runs yet — start one from the Experiments tab.")));
  };
  view.append(h("div", { class: "card" }, h("h2", {}, "Runs", h("button", { onclick: refresh }, "↻")),
    h("table", {}, h("thead", {}, h("tr", {}, ["Experiment", "Status", "Started", "Duration", "Data"].map(x => h("th", {}, x)))), body)),
    h("div", { style: "height:14px" }), detail);
  refresh();
}

async function showRun(id, el) {
  const m = await api("GET", `/api/runs/${id}`);
  el.innerHTML = "";
  el.append(h("div", { class: "card" }, h("h2", {}, `Run ${m.run_id}`),
    h("div", { class: "kv" }, h("div", {}, "Status"), h("div", {}, m.status), h("div", {}, "Host"), h("div", {}, m.host),
      h("div", {}, "Versions"), h("div", { class: "mono small" }, JSON.stringify(m.versions)),
      m.error ? [h("div", {}, "Error"), h("div", { style: "color:var(--err)" }, m.error)] : null),
    h("table", { style: "margin-top:10px" }, h("thead", {}, h("tr", {}, ["#", "Step", "Args", "Result", "Time"].map(x => h("th", {}, x)))),
      h("tbody", {}, (m.steps || []).map(s => h("tr", {},
        h("td", {}, s.index), h("td", { class: "mono small" }, `[${s.id}] ${s.do}`),
        h("td", { class: "mono small" }, JSON.stringify(s.with)),
        h("td", { class: "mono small", style: s.ok ? "" : "color:var(--err)" }, s.ok ? JSON.stringify(s.result) : s.error),
        h("td", { class: "small" }, `${(s.ended_at - s.started_at).toFixed(2)} s`)))))));
}

init().catch(e => { document.body.prepend(h("pre", { style: "color:#f66" }, "UI init failed: " + e.message)); });
