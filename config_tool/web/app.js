"use strict";

const TOKEN = document.querySelector('meta[name="config-token"]').content;
const POLL_MS = 200;
const STATE_TIMEOUT_MS = 3000;
const REQUEST_TIMEOUT_MS = 30000;
const ARM_MS = 5000; // after confirming a motion, treat it as running until the state shows it
const $ = (id) => document.getElementById(id);

let schema = null;
let state = {};
let server = {};
let unreachable = null; // why the last state request failed
let stopFailed = null;
let notice = null; // why the last request failed
let done = null; // what the last request achieved, when the driver process reports no result for it
let dismissed = ""; // the result that a newer request has replaced
let pending = false; // a request is running: a second one must not start
let pendingSince = 0;
let plan = null; // the operation waiting for confirmation
let stops = 0;
let armedUntil = 0;
let applyAfter = null; // result number before an apply: the edits are cleared when it succeeds
let rows = []; // the settings table
let asked = 0;
let shown = 0; // a late state reply must not replace a newer one
let wasActive = false;
let pickedPort = null; // the port chosen in the list; null until one is chosen there
let fieldsKey = ""; // the mode and ranges the motion fields were built for

// -- helpers ---------------------------------------------------------------------
function el(tag, props = {}, children = []) {
  const node = document.createElement(tag);
  Object.assign(node, props);
  node.append(...children);
  return node;
}

/* Write only what changed, so selections, focus and screen readers are left alone. */
function setText(node, text) {
  if (node.textContent !== text) node.textContent = text;
}

function setList(node, items) {
  const key = JSON.stringify(items);
  if (node.dataset.key === key) return;
  node.dataset.key = key;
  node.replaceChildren(...items.map((item) => {
    const [kind, text] = Array.isArray(item) ? item : ["", item];
    return el("li", { className: kind, textContent: text });
  }));
}

function setOptions(select, options) {
  const key = JSON.stringify(options);
  if (select.dataset.key === key) return false;
  select.dataset.key = key;
  select.replaceChildren(...options.map(([value, label]) => el("option", { value, textContent: label })));
  return true;
}

const fixed = (value, places, unit) => (typeof value === "number" ? `${value.toFixed(places)}${unit}` : "–");
const yesNo = (value) => (value === undefined ? "–" : value ? "yes" : "no");
/* The driver's position counts whole turns; the page shows the angle within one, to 0.1°. */
const withinTurn = (deg) => (((Math.round(deg * 10) % 3600) + 3600) % 3600) / 10;
const resultKey = (r) => (r ? `${r.seq} ${r.action} ${r.message}` : "");

// -- server ----------------------------------------------------------------------
async function api(path, body, timeout = REQUEST_TIMEOUT_MS) {
  const options = { headers: { "X-Config-Token": TOKEN }, signal: AbortSignal.timeout(timeout) };
  if (body !== undefined) {
    options.method = "POST";
    // So a stop still goes out while the page is closing. Not for imports: keepalive bodies are limited.
    options.keepalive = path === "/api/estop" || path === "/api/idle";
    options.headers["Content-Type"] = "application/json";
    options.body = JSON.stringify(body);
  }
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || response.statusText);
  return data;
}

async function refresh() {
  const order = ++asked;
  let data = null;
  let failure = null;
  try {
    schema ||= await api("/api/schema", undefined, STATE_TIMEOUT_MS);
    data = await api("/api/state", undefined, STATE_TIMEOUT_MS);
  } catch (error) {
    failure = error.message;
  }
  if (order < shown) return;
  shown = order;
  unreachable = failure;
  state = data ? data.state : {};
  server = data ? data.server : {};
  render();
}

async function poll() {
  try {
    await refresh();
  } finally {
    setTimeout(poll, POLL_MS); // never let one bad frame end the heartbeat
  }
}

/* One request at a time; resolves to null if it failed or another one is running. */
async function request(path, body, onError) {
  if (pending) return null;
  pending = true;
  pendingSince = Date.now();
  notice = null;
  done = null;
  dismissed = resultKey(state.last_result);
  render();
  try {
    return await api(path, body);
  } catch (error) {
    onError(error.message);
    return null;
  } finally {
    pending = false;
    await refresh();
  }
}

const act = (command, params = {}) => request(`/api/${command}`, params, (text) => { notice = text; });

/* Never waits for other requests. */
function stop(command = "estop") {
  stops += 1;
  armedUntil = 0;
  closeConfirm();
  api(`/api/${command}`, {}, STATE_TIMEOUT_MS)
    .then(() => { stopFailed = null; })
    .catch((error) => { stopFailed = `STOP NOT SENT (${error.message}). DISCONNECT THE BATTERY`; })
    .finally(render);
}

/* Something is moving, or may start to: leaving the page must stop it. */
function inMotion() {
  return Boolean(state.active || state.busy === "calibrate" || state.busy === "activate" || Date.now() < armedUntil);
}

// -- confirmation ----------------------------------------------------------------
async function ask(action, params = {}) {
  const before = stops;
  const prepared = await act("plan", { action, params });
  if (!prepared || stops !== before) return;
  plan = prepared;
  setText($("confirm-title"), plan.title);
  setList($("confirm-calls"), plan.calls);
  setList($("confirm-warnings"), plan.warnings);
  $("confirm-word-row").hidden = !plan.confirm_word;
  setText($("confirm-word"), plan.confirm_word || "");
  $("confirm-typed").value = "";
  setText($("confirm-error"), "");
  $("main").hidden = true;
  $("confirm").hidden = false;
  window.scrollTo(0, 0);
  (plan.confirm_word ? $("confirm-typed") : $("confirm-cancel")).focus();
}

function closeConfirm() {
  plan = null;
  $("confirm").hidden = true;
  $("main").hidden = false;
}

async function confirmPlan() {
  if (!plan || pending) return;
  const { plan_id: id, action } = plan;
  const typed = $("confirm-typed").value.trim();
  const before = state.last_result?.seq ?? 0;
  if (action === "activate" || action === "calibrate") armedUntil = Date.now() + ARM_MS;
  const accepted = await request("/api/confirm", { plan_id: id, typed }, (text) => {
    armedUntil = 0;
    setText($("confirm-error"), text);
  });
  if (!accepted) return;
  if (action === "apply") applyAfter = before;
  if (action === "node_id") $("node-id").value = "";
  if (plan?.plan_id === id) closeConfirm();
}

// -- profiles --------------------------------------------------------------------
function say(text) {
  notice = text;
  render();
}

function download({ filename, text }) {
  const url = URL.createObjectURL(new Blob([text], { type: "application/json" }));
  el("a", { href: url, download: filename }).click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

async function importProfile(event) {
  const file = event.target.files[0];
  event.target.value = ""; // so the same file can be chosen again
  if (!file) return;
  if (file.size > schema.max_profile_bytes) {
    say("That file is too large to be a motor profile.");
    return;
  }
  let text;
  try {
    text = await file.text();
  } catch (error) {
    say(`Cannot read the file: ${error.message}`);
    return;
  }
  const result = await act("import_profile", { text });
  if (!result) return;
  done = `Imported profile ${result.id}.`;
  render();
}

async function exportFile(command, params) {
  const file = await act(command, params);
  if (!file) return;
  download(file);
  done = `Downloaded ${file.filename}.`;
  render();
}

// -- settings --------------------------------------------------------------------
function show(field, value) {
  if (value === undefined || value === null) return "–";
  if (field.kind === "bool") return value ? "yes" : "no";
  if (field.kind === "choice") {
    const choice = field.choices.find(([code]) => code === value);
    return choice ? `${value}: ${choice[1].replace("TYPE_", "")}` : String(value);
  }
  return typeof value === "number" ? String(Number(value.toPrecision(6))) : String(value);
}

function inputFor(field) {
  if (field.kind === "bool" || field.kind === "choice") {
    let options = field.kind === "choice" ? field.choices : [[true, "yes"], [false, "no"]];
    if (field.must_be !== null) options = options.filter(([value]) => value === field.must_be);
    const select = el("select");
    setOptions(select, [["", "keep"],
      ...options.map(([value, label]) => [String(value), String(label).replace("TYPE_", "")])]);
    return select;
  }
  const input = el("input", { type: "number", step: field.kind === "int" ? "1" : "any", placeholder: "keep" });
  if (field.min !== null) input.min = field.min;
  if (field.max !== null) input.max = field.max;
  return input;
}

function buildTable() {
  for (const group of schema.groups) {
    $("settings").append(el("tr", { className: "group" }, [el("th", { colSpan: 4, textContent: group.label })]));
    for (const field of group.fields) {
      const input = inputFor(field);
      input.setAttribute("aria-label", `New ${group.label}, ${field.label}`);
      input.addEventListener("input", render);
      const driver = el("td");
      const wanted = el("td");
      const tr = el("tr", {}, [
        el("td", { textContent: field.unit ? `${field.label} [${field.unit}]` : field.label }),
        driver, wanted, el("td", {}, [input]),
      ]);
      $("settings").append(tr);
      rows.push({ group: group.key, field, input, driver, wanted, tr });
    }
  }
}

const isEdited = (input) => input.value !== "" || Boolean(input.validity?.badInput);

function editedValues() {
  const values = {};
  for (const { group, field, input } of rows) {
    if (!isEdited(input)) continue;
    if (input.validity?.badInput) throw new Error(`${input.getAttribute("aria-label")} is not a number`);
    values[group] ||= { ...state.settings?.[group] };
    const text = input.value;
    values[group][field.key] = text === "true" ? true : text === "false" ? false : Number(text);
  }
  return values;
}

function clearEdits() {
  for (const { input } of rows) input.value = "";
}

// -- motion ----------------------------------------------------------------------
const currentMode = () => schema.modes.find((m) => m.key === $("mode").value);

/* Ranges and defaults depend on the preset; the fields are rebuilt only when they change. */
function buildFields(ranges) {
  $("mode-fields").replaceChildren(...currentMode().params.map((p) => {
    const { min, max, default: start } = ranges[p.key];
    const input = el("input", { type: "number", step: "any", id: `motion-${p.key}`, min, max });
    if (start !== null) input.value = start;
    else if (typeof state.telemetry?.pos_deg === "number") input.value = withinTurn(state.telemetry.pos_deg);
    return el("label", { title: `${min} to ${max}` }, [`${p.label} [${p.unit}] `, input]);
  }));
}

function sendCommand() {
  const mode = currentMode();
  const params = {};
  for (const p of mode.params) {
    const input = $(`motion-${p.key}`);
    if (input.value === "") {
      notice = `Enter a number for ${p.label.toLowerCase()}.`;
      render();
      return;
    }
    params[p.key] = Number(input.value);
  }
  act("motion", { mode: mode.key, params });
}

// -- tabs ------------------------------------------------------------------------
const tabButton = (name) => document.querySelector(`[data-tab="${name}"]`);

function selectTab(name) {
  for (const other of document.querySelectorAll("[data-tab]")) {
    other.setAttribute("aria-pressed", String(other.dataset.tab === name));
  }
  for (const panel of document.querySelectorAll("[data-panel]")) panel.hidden = panel.dataset.panel !== name;
  render();
}

// -- rendering -------------------------------------------------------------------
const READINGS = [
  ["Angle", (t) => (typeof t.pos_deg === "number" ? fixed(withinTurn(t.pos_deg), 1, "°") : "–")],
  ["Turned", (t, live) => (live ? fixed(state.turns_deg, 1, "°") : "–")],
  ["Velocity", (t) => fixed(t.vel_dps, 1, " °/s")],
  ["Torque", (t) => fixed(t.torque_nm, 4, " Nm")],
  ["Current Iq", (t) => fixed(t.iq_a, 2, " A")],
  ["Bus", (t) => fixed(t.bus_v, 2, " V")],
  ["Temperature", (t) => fixed(t.temp_c, 1, " °C")],
  ["Calibrated", (t) => yesNo(t.calibrated)],
  ["Encoder ready", (t) => yesNo(t.encoder_ready)],
  /* Shortened so that the long names fit their cell: "CLOSED LOOP", "ENCODER CAL". */
  ["State", (t) => (t.state_name
    ? t.state_name.replace(/_CONTROL$/, "").replace(/_CALIBRATION$/, "_CAL").replaceAll("_", " ") : "–")],
  ["Error", (t) => (t.error === undefined ? "–" : t.error ? `${t.error} ${t.error_name || ""}` : "none"), "wide"],
];

const readingCells = READINGS.map(([name, , className = ""]) => {
  const value = el("dd", { textContent: "–" });
  $("readings").append(el("div", { className }, [el("dt", { textContent: name }), value]));
  return value;
});

function messages() {
  const list = [];
  if (stopFailed) list.push(["fault", stopFailed]);
  if (unreachable) list.push(["fault", `Cannot reach the tool: ${unreachable}`]);
  if (state.alert) list.push(["fault", state.alert]);
  if (server.notice) list.push([server.notice.includes("DISCONNECT") ? "fault" : "bad", server.notice]);
  const t = state.telemetry || {};
  if (t.error) list.push(["bad", `Driver error ${t.error}: ${t.error_name || "see the log"}`]);
  if (state.comm_error) list.push(["bad", `Communication problem: ${state.comm_error}`]);
  const m = state.motion || {};
  if (state.active) list.push(["warn", `The motor is energized, current limited to ${m.cap_a ?? "?"} A.`]);
  else if (state.connected && m.stopped) list.push(["warn", `Motion stopped: ${m.stopped}`]);
  if (m.restore_pending) list.push(["warn", "Temporary motion limits may still be on the driver. Use Restore limits on the Motion tab."]);
  const r = state.last_result;
  /* A successful activation is already said by the "energized" line. */
  if (r && resultKey(r) !== dismissed && !(r.ok && r.action === "activate")) {
    list.push([r.ok ? "ok" : "bad", `${r.action}: ${r.message}`]);
  }
  if (done) list.push(["ok", done]);
  if (notice) list.push(["bad", notice]);
  return list;
}

function renderHeader() {
  const select = $("port");
  /* The port in use stays listed while it is away, as it is during a reboot. */
  const held = Boolean(state.connected || state.busy);
  if (state.port) { // not before: the first choice must be the port the tool was started with
    const present = server.ports || [];
    const ports = [...new Set(held ? [...present, state.port] : present)].sort();
    setOptions(select, ports.length ? ports.map((p) => [p, p]) : [["", "No serial port found"]]);
    /* Otherwise: the one chosen here, else the one the tool was started with, else any that exists. */
    const wanted = held ? [state.port] : [pickedPort, state.port, ports[0]];
    const value = wanted.find((p) => ports.includes(p)) ?? "";
    if (select.value !== value) select.value = value;
  }
  const noPort = !held && !select.value;
  select.disabled = pending || held || noPort;
  setText($("connect"), state.connected ? "Disconnect" : "Connect");
  $("connect").disabled = pending || Boolean(state.busy) || !state.profiles || noPort;

  let status = "Not connected";
  if (unreachable) status = "No connection to the tool";
  else if (!state.profiles) status = "Driver process starting";
  else if (state.busy) status = `Working: ${state.busy}`;
  else if (state.connected) status = `Node ${state.info?.node}, firmware ${state.info?.firmware}`;
  /* Short requests finish before this, so the text does not flicker. */
  if (pending && !state.busy && Date.now() - pendingSince > 300) status = "Working…";
  setText($("status"), status);
  $("top").classList.toggle("energized", Boolean(state.active));

  const next = unreachable ? null : state.next_step;
  const nextText = next && noPort ? "Plug in the NLink; its serial port will appear in the list." : next?.text;
  setText($("next-text"), nextText ? `Next: ${nextText}` : "");
  const tab = next?.tab;
  $("next-go").hidden = !tab || Boolean(plan) || tabButton(tab).getAttribute("aria-pressed") === "true";
  if (tab) {
    $("next-go").dataset.target = tab;
    setText($("next-go"), `Open ${tabButton(tab).textContent}`);
  }
  setList($("messages"), messages());
}

function render() {
  renderHeader();
  const live = Boolean(state.connected);
  const t = (live && state.telemetry) || {};
  READINGS.forEach(([, value], i) => setText(readingCells[i], value(t, live)));
  $("reset-turns").disabled = !live || pending;
  if (!schema) return;
  if (!rows.length) {
    buildTable();
    setOptions($("mode"), schema.modes.map((m) => [m.key, m.label]));
  }

  const locked = pending || Boolean(state.busy) || !state.profiles;
  const blockers = (name) => state.blockers?.[name] ?? ["not connected"];
  const enable = (id, on) => { $(id).disabled = locked || !on; };
  const m = state.motion || {};

  // settings
  const profiles = state.profiles || [];
  const profile = profiles.find((p) => p.id === state.profile_id);
  if (profiles.length) setOptions($("profile"), profiles.map((p) => [p.id, p.builtin ? p.name : `${p.name} (user)`]));
  if (profile && document.activeElement !== $("profile")) $("profile").value = profile.id;
  $("profile").disabled = $("import").disabled = locked || Boolean(state.active);
  $("export").disabled = locked;
  /* While motion limits are in place, the driver's settings are not its own. */
  const exportable = live && !state.active && !m.restore_pending;
  $("export-name").disabled = !exportable;
  enable("export-driver", exportable && $("export-name").value.trim() !== "");

  if (applyAfter !== null && state.last_result?.seq > applyAfter) {
    if (state.last_result.action === "apply" && state.last_result.ok) clearEdits();
    applyAfter = null;
  }
  for (const row of rows) {
    const { group, field, input } = row;
    const actual = live ? state.settings?.[group]?.[field.key] : undefined;
    const driver = live && state.settings_errors?.[group] ? "unreadable" : show(field, actual);
    const wanted = show(field, profile?.settings[group]?.[field.key]);
    setText(row.driver, driver);
    setText(row.wanted, wanted);
    row.driver.title = state.settings_errors?.[group] || "";
    row.tr.classList.toggle("differs", Boolean(state.differs?.includes(group)) && wanted !== "–" && driver !== wanted);
    row.tr.classList.toggle("edited", isEdited(input));
    input.disabled = locked || actual === undefined;
  }
  enable("apply-edits", !blockers("write").length && rows.some((row) => isEdited(row.input)));
  enable("apply-profile", !blockers("write").length && Boolean(state.differs?.length));
  enable("save", !blockers("save").length);
  enable("erase", !blockers("write").length);
  let why = "";
  if (!live) why = "Connect to read the driver.";
  else if (!state.busy && blockers("save").length) why = `Save is unavailable: ${blockers("save").join("; ")}.`;
  setText($("why"), why);
  setList($("profile-problems"), (state.profile_problems || []).map((text) => `Skipped ${text}`));
  enable("node-id", !blockers("node_id").length);
  /* An empty field must not count: Number("") is 0, a valid node ID. */
  enable("change-node", !blockers("node_id").length && $("node-id").value !== "");

  // calibration
  enable("calibrate", !blockers("calibrate").length);
  enable("cal-save", !blockers("save").length);
  enable("clear-errors", !blockers("link").length);
  const p = state.progress;
  let progress = "";
  if (state.busy === "calibrate") {
    progress = p ? `Running ${p.t.toFixed(1)} s, motor ${p.motor_pos_rot.toFixed(3)} rot, ${p.id_a.toFixed(2)} A`
      : "Checking the driver before starting";
  }
  setText($("cal-progress"), progress);
  setList($("cal-blockers"), live && !state.busy ? blockers("calibrate") : []);

  // motion
  const ranges = state.ranges?.[$("mode").value]; // absent while the tool cannot be reached
  const key = JSON.stringify([$("mode").value, ranges]);
  if (ranges && key !== fieldsKey) {
    fieldsKey = key;
    buildFields(ranges);
  }
  const limits = state.limits;
  if (limits) {
    const values = `up to ${limits.max_speed_dps} °/s and ${limits.max_torque_nm} Nm`;
    setText($("limits"), limits.from_preset ? `Limits from preset ${limits.preset}: ${values}.`
      : `Preset ${limits.preset} has no motion limits, so the defaults apply: ${values}.`);
  }
  const allowed = m.allowed || [];
  for (const option of $("mode").options) {
    option.disabled = live && !allowed.includes(schema.modes.find((x) => x.key === option.value).family);
  }
  /* A fresh activation starts the target at the angle being held, not at an old value. */
  if (state.active && !wasActive && $("motion-angle") && typeof t.pos_deg === "number") {
    $("motion-angle").value = withinTurn(t.pos_deg);
  }
  wasActive = Boolean(state.active);
  enable("activate", !state.active && !blockers("activate").length);
  $("restore").hidden = !m.restore_pending;
  enable("restore", !blockers("restore").length);
  enable("send", Boolean(state.active) && allowed.includes(currentMode().family));
  let reasons = [];
  if (state.active) reasons = m.locked || [];
  else if (!state.busy) {
    reasons = [...new Set([...blockers("activate"), ...(live && allowed.length ? m.locked || [] : [])])];
  }
  setList($("motion-blockers"), reasons);
  setText($("motion-command"), state.active && m.command ? `Last command: ${m.command}` : "");
  setList($("motion-notes"), state.active ? m.notes || [] : []);

  // log: only drawn while it is open
  if ($("log-box").open) {
    setList($("log"), [...(state.log || [])].reverse().map((line) => `${line.t}  ${line.msg}`));
  }
}

// -- events ----------------------------------------------------------------------
const on = (id, event, handler) => $(id).addEventListener(event, handler);

on("estop", "click", () => stop());
on("connect", "click", () => {
  closeConfirm(); // anything waiting for confirmation belongs to the connection that is changing
  clearEdits();
  $("node-id").value = "";
  if (state.connected) act("disconnect");
  else act("connect", { port: $("port").value || undefined });
});
on("port", "change", (event) => { pickedPort = event.target.value; });
on("reset-turns", "click", () => act("reset_turns"));
on("profile", "change", (event) => act("select_profile", { profile_id: event.target.value }));
on("import", "change", importProfile);
on("export", "click", () => exportFile("export_profile", { profile_id: state.profile_id }));
on("export-name", "input", render);
on("export-driver", "click", () => exportFile("export_driver", { name: $("export-name").value.trim() }));
on("apply-edits", "click", () => {
  let values;
  try {
    values = editedValues();
  } catch (error) {
    notice = error.message;
    render();
    return;
  }
  ask("apply", { values });
});
on("apply-profile", "click", () => ask("apply", { use_profile: true }));
on("save", "click", () => ask("save"));
on("cal-save", "click", () => ask("save"));
on("erase", "click", () => ask("erase"));
on("node-id", "input", render);
on("change-node", "click", () => ask("node_id", { node_id: Number($("node-id").value) }));
on("calibrate", "click", () => ask("calibrate"));
on("clear-errors", "click", () => act("clear_errors"));
on("activate", "click", () => ask("activate"));
on("restore", "click", () => ask("restore"));
on("send", "click", sendCommand);
/* Enter in a motion field is the same as Send, and only when Send is enabled. */
on("mode-fields", "keydown", (event) => {
  if (event.key !== "Enter") return;
  event.preventDefault();
  if (!event.repeat && !$("send").disabled) sendCommand();
});
on("stop-motion", "click", () => stop("idle")); // never disabled: a stop must not wait for the page
on("next-go", "click", (event) => {
  selectTab(event.currentTarget.dataset.target);
  window.scrollTo(0, 0);
});
on("mode", "change", render);
on("log-box", "toggle", render);
on("confirm-cancel", "click", closeConfirm);
on("confirm-ok", "click", confirmPlan);
on("confirm-typed", "keydown", (event) => {
  if (event.key === "Enter") confirmPlan();
});

for (const tab of document.querySelectorAll("[data-tab]")) {
  tab.addEventListener("click", () => selectTab(tab.dataset.tab));
}

/* Esc always stops. Space does too, except while typing a profile name with nothing in motion. */
const isStopKey = (event) => event.key === "Escape"
  || (event.code === "Space" && (event.target.id !== "export-name" || inMotion()));
window.addEventListener("keydown", (event) => {
  if (!isStopKey(event)) return;
  event.preventDefault();
  if (!event.repeat) stop();
}, true);
window.addEventListener("keyup", (event) => {
  if (isStopKey(event)) event.preventDefault(); // Space must not also press a focused button
}, true);
document.addEventListener("visibilitychange", () => {
  if (document.hidden && inMotion()) stop("idle");
});
window.addEventListener("pagehide", () => {
  if (inMotion()) stop("idle");
});

poll();
