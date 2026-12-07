import { JOINTS, GRIP, READY, fk, solveIK, clampJoint, clampGrip } from "./kinematics.js";
import { createScene } from "./scene.js";
import { ArmLink, serialSupported } from "./serial.js";

const $ = (id) => document.getElementById(id);
const viewport = $("viewport");
const stage = $("stage");

let scene = null;
try {
  scene = createScene(viewport);
} catch (err) {
  viewport.innerHTML = '<p class="webgl-fail">This browser could not draw the arm. Open the page in Chrome.</p>';
  console.error(err);
}

const state = {
  target: [0, 0, 0, 0, 0, 0],
  shown: [0, 0, 0, 0, 0, 0],
  vel: [0, 0, 0, 0, 0, 0],
  gripTarget: GRIP.home,
  grip: GRIP.home,
  gripVel: 0,
  speed: 70,
  accel: 80,
  estop: false,
  enabled: false,
  volts: null,
  poses: [],
  playing: false,
};

let playToken = 0;
let noteTimer = 0;
const rows = [];

const link = new ArmLink(onLine);

function loadStore() {
  try {
    const raw = localStorage.getItem("fm6-poses");
    if (raw) {
      const data = JSON.parse(raw);
      state.poses = sanitizePoses(data);
      if (Number.isFinite(data.speed)) state.speed = clamp(data.speed, 10, 100);
      if (Number.isFinite(data.accel)) state.accel = clamp(data.accel, 10, 100);
    }
  } catch {
    state.poses = [];
  }
}

function saveStore() {
  try {
    localStorage.setItem(
      "fm6-poses",
      JSON.stringify({ arm: "FM-6", speed: state.speed, accel: state.accel, poses: state.poses })
    );
  } catch {
    /* private mode */
  }
}

function sanitizePoses(data) {
  const list = Array.isArray(data) ? data : data?.poses;
  if (!Array.isArray(list)) return [];
  return list.slice(0, 40).map((p, i) => ({
    name: String(p?.name || `Pose ${i + 1}`).slice(0, 32),
    joints: Array.from({ length: 6 }, (_, j) => clampJoint(j, Number(p?.joints?.[j]) || 0)),
    grip: clampGrip(Number(p?.grip) || GRIP.home),
  }));
}

function clamp(v, lo, hi) {
  return Math.min(hi, Math.max(lo, v));
}

function canMove() {
  if (state.estop) return false;
  if (link.connected && !state.enabled) return false;
  return true;
}

function log(text, kind) {
  const pre = $("log");
  const line = document.createElement("div");
  if (kind) line.className = kind;
  line.textContent = text;
  pre.appendChild(line);
  while (pre.childNodes.length > 80) pre.removeChild(pre.firstChild);
  pre.scrollTop = pre.scrollHeight;
}

function showNote(text) {
  const el = $("note");
  el.hidden = false;
  el.textContent = text;
  clearTimeout(noteTimer);
  noteTimer = setTimeout(() => {
    el.hidden = true;
  }, 2200);
}

function pct(value, lo, hi) {
  return ((value - lo) / (hi - lo)) * 100 + "%";
}

function paintSlider(input, value) {
  input.value = String(value);
  input.style.setProperty("--p", pct(value, Number(input.min), Number(input.max)));
}

function buildJoints() {
  const root = $("joints");
  JOINTS.forEach((joint, i) => {
    const wrap = document.createElement("div");
    wrap.className = "joint";
    wrap.innerHTML = `
      <div class="joint-top">
        <span class="jid">${joint.id}</span>
        <span class="jname">${joint.name}</span>
        <span class="jblurb">${joint.blurb}</span>
      </div>
      <div class="joint-ctrl">
        <span class="lim">${joint.lo}</span>
        <input type="range" min="${joint.lo}" max="${joint.hi}" step="0.5" value="0" aria-label="${joint.name}" />
        <span class="lim">${joint.hi > 0 ? "+" : ""}${joint.hi}</span>
        <input type="number" step="0.5" aria-label="${joint.name} degrees" />
      </div>`;
    const range = wrap.querySelector('input[type="range"]');
    const num = wrap.querySelector('input[type="number"]');
    range.addEventListener("input", () => {
      if (!canMove()) return;
      cancelPlay();
      state.target[i] = clampJoint(i, Number(range.value));
      num.value = state.target[i].toFixed(1);
      paintSlider(range, state.target[i]);
      queueMotion();
    });
    num.addEventListener("change", () => {
      if (!canMove()) return;
      cancelPlay();
      state.target[i] = clampJoint(i, Number(num.value));
      syncWidgets();
      queueMotion();
    });
    root.appendChild(wrap);
    rows.push({ range, num });
  });
}

function syncWidgets() {
  rows.forEach((row, i) => {
    const v = state.target[i];
    paintSlider(row.range, v);
    row.num.value = v.toFixed(1);
  });
  paintSlider($("grip"), state.gripTarget);
  $("gripNum").value = String(Math.round(state.gripTarget));
  paintSlider($("speed"), state.speed);
  paintSlider($("accel"), state.accel);
  $("speedLabel").textContent = `${state.speed}%`;
  $("accelLabel").textContent = `${state.accel}%`;
}

function refresh() {
  const connected = link.connected;
  const move = canMove();
  document.body.classList.toggle("is-estop", state.estop);
  let mode = "sim";
  let label = "Simulation";
  if (state.estop) {
    mode = "estop";
    label = "E-stop";
  } else if (connected && state.enabled) {
    mode = "on";
    label = "Motors on";
  } else if (connected) {
    mode = "live";
    label = "Connected";
  }
  if (connected && state.volts != null && state.volts >= 15 && state.volts <= 30) {
    label += ` · ${state.volts.toFixed(1)} V`;
  }
  document.body.dataset.mode = mode;
  $("statusText").textContent = label;
  $("estop").textContent = state.estop ? "STOPPED" : "E-STOP";
  $("resetBtn").hidden = !state.estop;
  $("enableBtn").hidden = !connected || state.enabled || state.estop;
  $("disableBtn").hidden = !connected || !state.enabled || state.estop;
  $("connectBtn").textContent = connected ? "Disconnect" : "Connect";
  $("banner").hidden = !(connected && !state.enabled && !state.estop);
  $("banner").textContent = "Motors are off. Press Enable before the real arm will move.";
  $("zeroBtn").hidden = !(connected && !state.enabled && !state.estop);
  $("zeroHint").hidden = $("zeroBtn").hidden;
  rows.forEach((row) => {
    row.range.disabled = !move;
    row.num.disabled = !move;
  });
  $("grip").disabled = !move;
  $("gripNum").disabled = !move;
  $("gripOpen").disabled = !move;
  $("gripClose").disabled = !move;
  $("homeBtn").disabled = !move;
  $("readyBtn").disabled = !move;
  document.querySelectorAll(".jog button").forEach((btn) => {
    btn.disabled = !move;
  });
  $("playBtn").hidden = state.playing;
  $("stopPlay").hidden = !state.playing;
  $("playBtn").disabled = !move || state.poses.length === 0;
  $("downloadBtn").disabled = state.poses.length === 0;
  renderPoses();
}

function renderPoses() {
  const list = $("poseList");
  list.innerHTML = "";
  if (!state.poses.length) {
    const li = document.createElement("li");
    li.className = "empty";
    li.textContent = "No poses yet. Move the arm, then save.";
    list.appendChild(li);
    return;
  }
  state.poses.forEach((pose, index) => {
    const li = document.createElement("li");
    const name = document.createElement("span");
    name.textContent = pose.name;
    const go = document.createElement("button");
    go.type = "button";
    go.className = "go";
    go.textContent = "Go";
    go.disabled = !canMove();
    go.addEventListener("click", () => commandAll(pose.joints, pose.grip));
    const del = document.createElement("button");
    del.type = "button";
    del.textContent = "×";
    del.setAttribute("aria-label", `Delete ${pose.name}`);
    del.addEventListener("click", () => {
      state.poses.splice(index, 1);
      saveStore();
      refresh();
    });
    li.append(name, go, del);
    list.appendChild(li);
  });
}

function sendLine(line, quiet) {
  link.send(line);
  if (!quiet) log("→ " + line, "tx");
}

let motionTimer = null;
let motionDirty = false;
function queueMotion() {
  if (!link.connected || !state.enabled) return;
  if (motionTimer) {
    motionDirty = true;
    return;
  }
  sendMotion();
  motionTimer = setTimeout(() => {
    motionTimer = null;
    if (motionDirty) {
      motionDirty = false;
      sendMotion();
    }
  }, 90);
}

function sendMotion() {
  if (!link.connected || !state.enabled) return;
  sendLine("MOVE " + state.target.map((v) => v.toFixed(2)).join(" "));
  sendLine(`GRIP ${state.gripTarget.toFixed(1)}`);
}

function commandAll(joints, grip) {
  if (!canMove()) return;
  cancelPlay();
  state.target = joints.map((v, i) => clampJoint(i, v));
  state.gripTarget = clampGrip(grip);
  syncWidgets();
  queueMotion();
  if (!motionTimer) sendMotion();
}

function stepMotion(dt) {
  if (state.estop) return;
  const sp = state.speed / 100;
  const ap = state.accel / 100;
  for (let i = 0; i < 6; i++) {
    const err = state.target[i] - state.shown[i];
    const vmax = JOINTS[i].vmax * sp;
    const a = Math.max(8, JOINTS[i].accel * ap);
    let v = state.vel[i];
    const stop = (v * v) / (2 * a);
    if (Math.abs(err) < 0.04 && Math.abs(v) < 0.6) {
      v = 0;
      state.shown[i] = state.target[i];
    } else if (err * v < 0) {
      v += -Math.sign(v) * a * dt;
    } else if (Math.abs(err) <= stop) {
      v += -Math.sign(v || err) * a * dt;
    } else {
      const want = Math.sign(err) * vmax;
      if (v < want) v = Math.min(want, v + a * dt);
      else v = Math.max(want, v - a * dt);
    }
    if (v * dt > err && err >= 0) v = err / dt;
    if (v * dt < err && err <= 0) v = err / dt;
    state.vel[i] = v;
    state.shown[i] += v * dt;
  }
  const gerr = state.gripTarget - state.grip;
  const gvmax = GRIP.vmax * sp;
  const ga = Math.max(40, GRIP.accel * ap);
  let gv = state.gripVel;
  if (Math.abs(gerr) < 0.2 && Math.abs(gv) < 2) {
    gv = 0;
    state.grip = state.gripTarget;
  } else {
    const want = Math.sign(gerr) * gvmax;
    if (gv < want) gv = Math.min(want, gv + ga * dt);
    else gv = Math.max(want, gv - ga * dt);
    if (gv * dt > gerr && gerr >= 0) gv = gerr / dt;
    if (gv * dt < gerr && gerr <= 0) gv = gerr / dt;
    state.grip += gv * dt;
  }
  state.gripVel = gv;
}

function settled() {
  for (let i = 0; i < 6; i++) {
    if (Math.abs(state.target[i] - state.shown[i]) > 0.4) return false;
  }
  return Math.abs(state.gripTarget - state.grip) < 0.8;
}

function updateHud() {
  const p = fk(state.shown);
  $("tx").textContent = String(Math.round(p[0] * 1000));
  $("ty").textContent = String(Math.round(p[1] * 1000));
  $("tz").textContent = String(Math.round(p[2] * 1000));
}

function jog(dx, dy, dz) {
  if (!canMove()) return;
  cancelPlay();
  const here = fk(state.target);
  const sol = solveIK(state.target, [here[0] + dx, here[1] + dy, here[2] + dz]);
  if (!sol.ok) {
    showNote("The arm can't reach that spot.");
    return;
  }
  commandAll(sol.joints, state.gripTarget);
}

function latchEstop(send) {
  if (state.estop && !send) return;
  cancelPlay();
  state.estop = true;
  state.enabled = false;
  state.target = state.shown.slice();
  state.vel.fill(0);
  state.gripTarget = state.grip;
  state.gripVel = 0;
  syncWidgets();
  if (send && link.connected) sendLine("ESTOP");
  else if (!link.connected) log("E-stop. Picture frozen.", "muted");
  refresh();
}

function resetEstop() {
  state.estop = false;
  if (link.connected) sendLine("RESET");
  else log("Reset. You can move the picture again.", "muted");
  refresh();
}

function cancelPlay() {
  if (!state.playing) return;
  playToken++;
  state.playing = false;
}

function delay(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

async function play() {
  if (!canMove() || !state.poses.length) return;
  const token = ++playToken;
  state.playing = true;
  refresh();
  log(`Playing ${state.poses.length} poses.`, "muted");
  for (const pose of state.poses) {
    if (token !== playToken || state.estop) break;
    state.target = pose.joints.map((v, i) => clampJoint(i, v));
    state.gripTarget = clampGrip(pose.grip);
    syncWidgets();
    sendMotion();
    const start = performance.now();
    while (token === playToken && !state.estop) {
      if (settled() || performance.now() - start > 20000) break;
      await delay(40);
    }
    const dwellStart = performance.now();
    while (performance.now() - dwellStart < 600) {
      if (token !== playToken || state.estop) break;
      await delay(40);
    }
  }
  if (token === playToken) {
    state.playing = false;
    log("Sequence finished.", "muted");
    refresh();
  }
}

function snapTo(joints, grip) {
  state.target = joints.map((v, i) => clampJoint(i, v));
  state.shown = state.target.slice();
  state.vel.fill(0);
  state.gripTarget = clampGrip(grip);
  state.grip = state.gripTarget;
  state.gripVel = 0;
  syncWidgets();
  scene?.setPose(state.shown, state.grip);
  updateHud();
}

function onLine(line) {
  if (line === "__closed__") {
    onUnplug();
    return;
  }
  const quiet = line.startsWith("PONG") || line.startsWith("POS ") || line.startsWith("STAT ") || line === "OK";
  if (!quiet) log("← " + line, "rx");
  if (line.startsWith("POS ")) {
    const n = line.trim().split(/\s+/).slice(1).map(Number);
    if (n.length >= 7 && n.every((v) => Number.isFinite(v))) {
      state._pos = n;
    }
  } else if (line.startsWith("STAT ")) {
    const parts = line.trim().split(/\s+/);
    const volts = Number(parts[3]);
    state.volts = Number.isFinite(volts) ? volts : null;
    if (parts[1] === "ESTOP") latchEstop(false);
    else if (parts[1] === "ENABLED") state.enabled = !state.estop;
    else if (parts[1] === "DISABLED") state.enabled = false;
    refresh();
  } else if (line.startsWith("ERR LIMIT")) {
    latchEstop(false);
    showNote("A joint hit its end switch.");
  } else if (line.startsWith("ERR ESTOP")) {
    latchEstop(false);
  } else if (line.startsWith("ERR TIMEOUT")) {
    state.target = state.shown.slice();
    state.gripTarget = state.grip;
    syncWidgets();
    showNote("The arm stopped because the page went quiet.");
  } else if (line.startsWith("ERR")) {
    state.enabled = false;
    refresh();
  }
}

function onUnplug() {
  state.enabled = false;
  state.estop = false;
  state.volts = null;
  log("Unplugged. Back to practice mode.", "muted");
  refresh();
}

async function connect() {
  if (!serialSupported()) {
    showNote("Use Chrome or Edge, from the web link, to plug in the arm.");
    log("This browser can't open the USB port. Simulation still works.", "muted");
    return;
  }
  try {
    await link.connect();
  } catch (err) {
    if (err && (err.name === "NotFoundError" || err.name === "AbortError")) {
      log("No port picked.", "muted");
      return;
    }
    log("Couldn't open the port.", "rx");
    return;
  }
  log("Waiting for the arm…", "muted");
  refresh();
  let heard = null;
  for (let i = 0; i < 12 && !heard; i++) {
    sendLine("PING", true);
    heard = await link.waitFor((line) => line.startsWith("PONG") || line.startsWith("READY"), 350);
  }
  if (!heard) {
    log("The arm did not answer. Check the cable and that the Mega has the FM program.", "rx");
    link.disconnect();
    return;
  }
  log("Arm answered.", "muted");
  sendLine(`SPEED ${state.speed}`, true);
  sendLine(`ACCEL ${state.accel}`, true);
  sendLine("POS?", true);
  const pos = await link.waitFor((line) => line.startsWith("POS "), 800);
  if (pos) {
    const n = pos.trim().split(/\s+/).slice(1).map(Number);
    if (n.length >= 7 && n.every((v) => Number.isFinite(v))) snapTo(n.slice(0, 6), n[6]);
  }
  sendLine("STATUS?", true);
  log("Picture matched to the arm. Press Enable to move it.", "muted");
  refresh();
}

function setGrip(mm) {
  if (!canMove()) return;
  cancelPlay();
  state.gripTarget = clampGrip(mm);
  syncWidgets();
  queueMotion();
}

function bindJog(btn) {
  let timer = null;
  const fire = () => {
    const mm = Number(document.querySelector('input[name="step"]:checked').value) / 1000;
    jog(Number(btn.dataset.dx) * mm, Number(btn.dataset.dy) * mm, Number(btn.dataset.dz) * mm);
  };
  const stop = () => {
    clearInterval(timer);
    timer = null;
  };
  btn.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    fire();
    timer = setInterval(fire, 180);
  });
  btn.addEventListener("pointerup", stop);
  btn.addEventListener("pointerleave", stop);
  btn.addEventListener("pointercancel", stop);
}

$("estop").addEventListener("click", () => latchEstop(true));
$("resetBtn").addEventListener("click", resetEstop);
$("enableBtn").addEventListener("click", () => {
  if (!link.connected || state.estop) return;
  sendLine("ENABLE");
  state.enabled = true;
  refresh();
});
$("disableBtn").addEventListener("click", () => {
  cancelPlay();
  sendLine("DISABLE");
  state.enabled = false;
  refresh();
});
$("connectBtn").addEventListener("click", () => {
  if (link.connected) link.disconnect();
  else connect();
});
$("homeBtn").addEventListener("click", () => commandAll([0, 0, 0, 0, 0, 0], GRIP.home));
$("readyBtn").addEventListener("click", () => commandAll(READY, 72));
$("gripOpen").addEventListener("click", () => setGrip(GRIP.max));
$("gripClose").addEventListener("click", () => setGrip(GRIP.min));
$("grip").addEventListener("input", () => setGrip(Number($("grip").value)));
$("gripNum").addEventListener("change", () => setGrip(Number($("gripNum").value)));
$("speed").addEventListener("input", () => {
  state.speed = Number($("speed").value);
  paintSlider($("speed"), state.speed);
  $("speedLabel").textContent = `${state.speed}%`;
  saveStore();
  if (link.connected) sendLine(`SPEED ${state.speed}`, true);
});
$("accel").addEventListener("input", () => {
  state.accel = Number($("accel").value);
  paintSlider($("accel"), state.accel);
  $("accelLabel").textContent = `${state.accel}%`;
  saveStore();
  if (link.connected) sendLine(`ACCEL ${state.accel}`, true);
});
$("savePose").addEventListener("click", () => {
  const name = $("poseName").value.trim() || `Pose ${state.poses.length + 1}`;
  state.poses.push({
    name,
    joints: state.target.map((v) => Math.round(v * 10) / 10),
    grip: Math.round(state.gripTarget),
  });
  $("poseName").value = "";
  saveStore();
  log(`Saved “${name}”.`, "muted");
  refresh();
});
$("playBtn").addEventListener("click", play);
$("stopPlay").addEventListener("click", () => {
  cancelPlay();
  log("Playback stopped.", "muted");
  refresh();
});
$("downloadBtn").addEventListener("click", () => {
  const blob = new Blob(
    [JSON.stringify({ arm: "FM-6", speed: state.speed, accel: state.accel, poses: state.poses }, null, 2)],
    { type: "application/json" }
  );
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = "fm-poses.json";
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1500);
});
$("loadFile").addEventListener("change", async (e) => {
  const file = e.target.files && e.target.files[0];
  e.target.value = "";
  if (!file) return;
  try {
    const data = JSON.parse(await file.text());
    const poses = sanitizePoses(data);
    if (!poses.length) throw new Error("empty");
    state.poses = poses;
    if (Number.isFinite(Number(data.speed))) state.speed = clamp(Number(data.speed), 10, 100);
    if (Number.isFinite(Number(data.accel))) state.accel = clamp(Number(data.accel), 10, 100);
    saveStore();
    syncWidgets();
    log(`Loaded ${poses.length} poses.`, "muted");
    refresh();
  } catch {
    log("Couldn't read that file.", "rx");
    showNote("That file isn't a pose list.");
  }
});
$("zeroBtn").addEventListener("click", async () => {
  if (!link.connected || state.enabled) return;
  link.inbox.length = 0;
  sendLine("ZERO");
  const ok = await link.waitFor((line) => line === "OK" || line.startsWith("ERR"), 600);
  if (ok === "OK") {
    snapTo([0, 0, 0, 0, 0, 0], state.gripTarget);
    log("Zero set. This pose is straight up.", "muted");
  }
});
$("clearLog").addEventListener("click", () => {
  $("log").textContent = "";
});
$("viewReset").addEventListener("click", () => scene?.resetView());
viewport.addEventListener("fm-drag", () => {
  $("dragHint").hidden = true;
});
document.querySelectorAll(".jog button").forEach(bindJog);

window.addEventListener("keydown", (e) => {
  if (e.code !== "Space") return;
  const tag = document.activeElement && document.activeElement.tagName;
  if (tag === "INPUT" || tag === "TEXTAREA") return;
  e.preventDefault();
  if (e.repeat || state.estop) return;
  latchEstop(true);
});

loadStore();
buildJoints();
syncWidgets();
refresh();
log("Practice mode. Nothing is plugged in — the picture still moves.", "muted");
if (!serialSupported()) {
  $("connectBtn").title = "Open this page in Chrome or Edge to connect the arm.";
}

let last = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  stepMotion(dt);
  scene?.setPose(state.shown, state.grip);
  scene?.render();
  updateHud();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

setInterval(() => {
  if (!link.connected) return;
  sendLine("PING", true);
  sendLine("STATUS?", true);
}, 700);
