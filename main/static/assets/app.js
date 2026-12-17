"use strict";
const $ = (s) => document.querySelector(s);
const $$ = (s) => [...document.querySelectorAll(s)];
const qs = new URLSearchParams(location.search);
let TOKEN = qs.get("t") || sessionStorage.getItem("fef4sd_tok") || "";
if (qs.get("t")) {
  sessionStorage.setItem("fef4sd_tok", TOKEN);
  history.replaceState(null, "", location.pathname);
}

let S = null;
let lastOk = 0;
let transportMode = "POLL";
let lastRttMs = null;
let sse = null;
let pollTimer = null;
let wbMapData = null;
let activeMapTab = "floor";
let floorWbOn = true;
let hoveredWbId = null;
const floorCam = { zoom: 1, panX: 0, panY: 0 };
const wbCam = { zoom: 1, panX: 0, panY: 0 };
let floorLastSpan = 120;
let wbLastDragDist = 0;

const WB_COLORS = {
  pink: "#c400b8",   // inner arc 1-11 (magenta)
  blue: "#4e97d1",   // outer arc 21-31 (cerulean blue)
  red: "#e02424",    // special markers 105, 109, 206, 208
  green: "#6fa838",  // cartesian drop grid (74 nodes)
  grey: "#7f858a",   // cartesian intersections (23 nodes)
};
const WB_GROUP_NAMES = {
  pink: "pink inner",
  blue: "blue outer",
  red: "red collar",
  green: "green grid",
  grey: "grey grid",
};

function wbGroup(n) {
  const raw = String((n && (n.group || n.zone)) || "").toLowerCase();
  if (raw.includes("pink")) return "pink";
  if (raw.includes("blue")) return "blue";
  if (raw.includes("red")) return "red";
  if (raw.includes("green")) return "green";
  if (raw.includes("grey") || raw.includes("gray")) return "grey";
  const id = Number(n && n.id);
  if (id >= 1 && id <= 11) return "pink";
  if (id >= 21 && id <= 31) return "blue";
  if (id === 105 || id === 109 || id === 206 || id === 208) return "red";
  return "green";
}

function wbGroupForId(id) {
  const num = Number(id);
  if (wbMapData && Array.isArray(wbMapData.nodes)) {
    const found = wbMapData.nodes.find((n) => Number(n.id) === num);
    if (found) return wbGroup(found);
  }
  if (num >= 1 && num <= 11) return "pink";
  if (num >= 21 && num <= 31) return "blue";
  if (num === 105 || num === 109 || num === 206 || num === 208) return "red";
  return "green";
}

function wbColorForId(id) {
  return WB_COLORS[wbGroupForId(id)] || WB_COLORS.green;
}

const esc = (t) =>
  String(t ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const tm = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });
const fx = (v, d = 0, u = "") => (v == null ? "—" : (+v).toFixed(d) + u);

/* ---------------- toast notifications */
function toast(msg, kind = "info") {
  const host = $("#toasts");
  const col =
    kind === "error"
      ? "border-[#ef4444] bg-[#2a1215] text-[#ffd5d5]"
      : kind === "warn"
      ? "border-[#f2a516] bg-[#221a08] text-[#ffdf99]"
      : "border-[#2fc76b] bg-[#0e2217] text-[#c8f7dc]";
  const el = document.createElement("div");
  el.className = `pointer-events-auto rounded border px-3 py-2 font-mono text-xs shadow-lg transition-opacity ${col}`;
  el.textContent = msg;
  host.appendChild(el);
  while (host.children.length > 4) host.removeChild(host.firstChild);
  setTimeout(() => {
    el.style.opacity = "0";
    setTimeout(() => el.remove(), 250);
  }, 3200);
}

/* ---------------- api & auth */
async function api(path, body) {
  const t0 = performance.now();
  try {
    const r = await fetch(path, {
      method: body === undefined ? "GET" : "POST",
      headers: { "X-Token": TOKEN, "Content-Type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    if (r.status === 401) {
      gate(true, TOKEN ? "Invalid access code — verify terminal token and try again." : "");
      return { ok: false, reason: "access code required" };
    }
    lastRttMs = Math.round(performance.now() - t0);
    return await r.json();
  } catch {
    return { ok: false, reason: "network error" };
  }
}

function gate(on, errMsg = "") {
  const g = $("#gate");
  const err = $("#gateErr");
  g.classList.toggle("hidden", !on);
  g.classList.toggle("grid", on);
  if (err) {
    err.textContent = errMsg;
    err.classList.toggle("hidden", !errMsg);
  }
  if (on) $("#gateCode").focus();
}

$("#gateBtn").onclick = () => {
  TOKEN = $("#gateCode").value.trim();
  if (!TOKEN) return gate(true, "Enter an access code to continue.");
  sessionStorage.setItem("fef4sd_tok", TOKEN);
  gate(false);
  startCam();
  connectEvents();
  fetchWorkbenchMap();
};
$("#gateCode").onkeydown = (e) => {
  if (e.key === "Enter") $("#gateBtn").click();
};

/* ---------------- camera stream & snapshot */
function startCam() {
  if (!TOKEN) return;
  const i = $("#cam");
  i.onload = () => {
    $("#nf").classList.add("hidden");
  };
  i.onerror = () => {
    $("#nf").classList.remove("hidden");
    $("#nf").textContent = "no video stream";
    setTimeout(startCam, 3000);
  };
  i.src = "/video.mjpg?fps=15&t=" + encodeURIComponent(TOKEN) + "&_=" + Date.now();
}

$("#snapBtn").onclick = () => {
  if (!TOKEN) return gate(true);
  const a = document.createElement("a");
  a.href = "/api/snapshot.jpg?download=1&t=" + encodeURIComponent(TOKEN) + "&_=" + Date.now();
  a.download = "fef4sd-snapshot.jpg";
  a.click();
};

/* ---------------- basic controls */
const act = (p, b) =>
  api(p, b).then((r) => {
    if (r && r.ok === false && r.reason) toast(r.reason, "warn");
    return r;
  });

$("#estop").onclick = () => api("/api/estop", {}).then((r) => r && r.ok && toast("E-STOP LATCHED", "error"));
$("#clr").onclick = () => act("/api/estop/clear", {}).then((r) => r && r.ok && toast("E-STOP cleared", "ok"));
document.addEventListener("keydown", (e) => {
  if (e.code === "Space" && !/INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) {
    e.preventDefault();
    api("/api/estop", {});
  }
});

$$("#modeSeg button").forEach((b) => (b.onclick = () => act("/api/mode", { mode: b.dataset.m })));
$$("[data-op]").forEach(
  (b) =>
    (b.onclick = () => {
      const body = { op: b.dataset.op };
      const t = $("#targets").value.match(/\d+/g);
      if (b.dataset.op === "start" && t) body.targets = t.map(Number);
      act("/api/mission", body);
    })
);
$$("[data-pose]").forEach((b) => (b.onclick = () => act("/api/pose", { pose: b.dataset.pose })));
$$("[data-arm]").forEach((b) => (b.onclick = () => act("/api/manual", { cmd: b.dataset.arm })));
$("#scan").onclick = () => act("/api/manual", { cmd: "scan" });
$("#stopBtn").onclick = () => api("/api/manual", { cmd: "stop" });
$("#setHome").onclick = () => act("/api/home/set", {}).then((r) => r && r.ok && toast("Home origin updated", "ok"));

/* ---------------- quick target vial pills */
function renderQuickTargetPills() {
  const host = $("#quickTargets");
  if (!host) return;
  host.innerHTML = "";
  [1, 2, 3, 6, 26, 407].forEach((n) => {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "inline-flex items-center gap-1.5 cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-2.5 py-1.5 font-mono text-xs text-[#d7dde6] transition hover:border-[#f2a516]";
    const dotCol = wbColorForId(n);
    b.innerHTML = `<span class="h-2 w-2 rounded-full" style="background:${dotCol}"></span><span>#${n}</span>`;
    b.onclick = () => {
      const cur = ($("#targets").value.match(/\d+/g) || []).map(Number);
      const next = cur.includes(n) ? cur.filter((v) => v !== n) : [...cur, n];
      $("#targets").value = next.join(" ");
    };
    host.appendChild(b);
  });
}
renderQuickTargetPills();

/* ---------------- voice & AI planner */
const sendCmd = () => {
  const v = $("#cmdIn").value.trim();
  if (!v) return;
  $("#cmdIn").value = "";
  api("/api/command", { text: v }).then((r) => {
    if (r && r.reason) toast(r.reason, r.ok === false ? "warn" : "ok");
  });
};
$("#cmdGo").onclick = sendCmd;
$("#cmdIn").onkeydown = (e) => {
  if (e.key === "Enter") sendCmd();
};

["start mission", "stop mission", "auto mode", "manual mode", "pick object", "status report", "return home"].forEach((t) => {
  const b = document.createElement("button");
  b.type = "button";
  b.className = "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-2.5 py-1.5 font-mono text-xs hover:border-[#f2a516]";
  b.textContent = t;
  b.onclick = () => api("/api/command", { text: t }).then((r) => r && r.reason && toast(r.reason, r.ok === false ? "warn" : "ok"));
  $("#quick").appendChild(b);
});

const runPlan = () => {
  const v = $("#aiIn").value.trim();
  if (!v) return;
  $("#aiGo").disabled = true;
  api("/api/planner", { text: v }).then((r) => {
    $("#aiGo").disabled = false;
    if (r.ok === false) toast(r.reason, "warn");
    else {
      $("#aiIn").value = "";
      toast("Plan executed", "ok");
    }
  });
};
$("#aiGo").onclick = runPlan;
$("#aiIn").onkeydown = (e) => {
  if (e.key === "Enter") runPlan();
};

/* ---------------- workbench controls & 4-pt calibration */
$("#camFront").onclick = () => act("/api/workbench", { camera: "front" });
$("#camWrist").onclick = () => act("/api/workbench", { camera: "wrist" });
$("#wbToggle").onclick = () => act("/api/workbench", { overlay: !(S && S.workbench && S.workbench.overlay) });
$("#wbLock").onclick = () =>
  act("/api/workbench", { lock: true }).then((r) => {
    if (r && r.ok && r.workbench) {
      toast(`Workbench: ${r.workbench.locked ? "LOCKED" : "DRAFT"} (${r.workbench.inliers} inliers)`, r.workbench.locked ? "ok" : "warn");
    }
  });

const setTargetSpot = (tid) => {
  act("/api/workbench", { target_id: tid }).then((r) => {
    if (r && r.ok) toast(tid == null ? "Drop target cleared" : `Drop bullseye -> #${tid}`, "ok");
  });
};
$("#wbTargetSet").onclick = () => {
  const val = parseInt($("#wbTargetIn").value, 10);
  if (!Number.isFinite(val)) return toast("Enter a valid node ID", "warn");
  setTargetSpot(val);
};
$("#wbTargetClr").onclick = () => {
  $("#wbTargetIn").value = "";
  setTargetSpot(null);
};
function renderQuickDropSpots() {
  const host = $("#wbQuickSpots");
  if (!host) return;
  host.innerHTML = "";
  [6, 26, 105, 407].forEach((sid) => {
    const b = document.createElement("button");
    b.type = "button";
    const dotCol = wbColorForId(sid);
    b.className = "inline-flex items-center gap-1.5 cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-2.5 py-1.5 font-mono text-xs text-[#d7dde6] transition hover:border-[#22c3c9]";
    b.innerHTML = `<span class="h-2 w-2 rounded-full" style="background:${dotCol}"></span><span>#${sid}</span>`;
    b.onclick = () => {
      $("#wbTargetIn").value = String(sid);
      setTargetSpot(sid);
    };
    host.appendChild(b);
  });
}
renderQuickDropSpots();

let calibMode = false;
let calibPts = [];
function stopCalib() {
  calibMode = false;
  calibPts = [];
  $("#calibBar").classList.add("hidden");
  $("#calibBar").classList.remove("flex");
  $("#camBox").classList.remove("cam-selecting", "cam-selecting-place");
  drawClick();
}
$("#wbCalibBtn").onclick = () => {
  if (calibMode) return stopCalib();
  selStage = null;
  calibMode = true;
  calibPts = [];
  $("#calibBar").classList.remove("hidden");
  $("#calibBar").classList.add("flex");
  $("#camBox").classList.add("cam-selecting", "cam-selecting-place");
  $("#calibStatus").textContent = "Click point 1/4 on the camera feed…";
};
$("#calibCancel").onclick = stopCalib;

/* ---------------- click-to-target */
let selStage = null;
function camRect() {
  const box = $("#camBox").getBoundingClientRect();
  const [fw, fh] = S && S.click && S.click.frame && S.click.frame[0] ? S.click.frame : [640, 480];
  const s = Math.min(box.width / fw, box.height / fh);
  return { x: box.left + (box.width - fw * s) / 2, y: box.top + (box.height - fh * s) / 2, s, fw, fh };
}
function setSel(stage) {
  if (calibMode) stopCalib();
  selStage = stage;
  const c = $("#camBox");
  c.classList.toggle("cam-selecting", !!stage);
  c.classList.toggle("cam-selecting-place", stage === "place");
  $("#selPick").classList.toggle("border-[#f2a516]", stage === "pick");
  $("#selPlace").classList.toggle("border-[#22c3c9]", stage === "place");
  if (stage) {
    $("#clickMsg").textContent = stage === "pick" ? "Click the object to pick up…" : "Click a slot or a spot on the floor…";
  }
}
$("#selPick").onclick = () => setSel(selStage === "pick" ? null : "pick");
$("#selPlace").onclick = () => setSel(selStage === "place" ? null : "place");
$("#camBox").addEventListener("click", (e) => {
  const r = camRect();
  const x = (e.clientX - r.x) / r.s;
  const y = (e.clientY - r.y) / r.s;
  if (x < 0 || y < 0 || x > r.fw || y > r.fh) return;

  if (calibMode) {
    calibPts.push([Math.round(x), Math.round(y)]);
    drawClick();
    if (calibPts.length < 4) {
      $("#calibStatus").textContent = `Click point ${calibPts.length + 1}/4 on the camera feed…`;
      return;
    }
    const ids = ($("#calibIds").value.match(/\d+/g) || []).map(Number);
    if (ids.length < 4) {
      toast("Need 4 node IDs separated by commas", "warn");
      stopCalib();
      return;
    }
    const anchors = calibPts.map((pt, idx) => [ids[idx], pt[0], pt[1]]);
    stopCalib();
    act("/api/workbench", { anchors, overlay: true }).then((res) => {
      if (res && res.ok) toast(`Workbench calibrated from ${ids.slice(0, 4).join(", ")}`, "ok");
    });
    return;
  }

  if (!selStage) return;
  const stage = selStage;
  setSel(null);
  api("/api/click", { stage, x, y }).then((res) => {
    $("#clickMsg").textContent = (res.ok ? "OK: " : "WARN: ") + (res.reason || "");
  });
});

$("#clickGo").onclick = () =>
  api("/api/mission", { op: "click" }).then((r) => {
    $("#clickMsg").textContent = (r.ok ? "OK: " : "WARN: ") + r.reason;
  });
$("#clickClear").onclick = () => {
  setSel(null);
  api("/api/click", { clear: "all" }).then((r) => {
    $("#clickMsg").textContent = r.reason;
  });
};

function drawClick() {
  const c = $("#camOv");
  const g = c.getContext("2d");
  const k = devicePixelRatio || 1;
  const box = $("#camBox");
  c.width = box.clientWidth * k;
  c.height = box.clientHeight * k;
  g.clearRect(0, 0, c.width, c.height);
  const r = camRect();
  const br = box.getBoundingClientRect();
  const ox = (r.x - br.left) * k;
  const oy = (r.y - br.top) * k;
  const s = r.s * k;

  // Draw pending calibration anchors if in 4-pt mode
  calibPts.forEach((pt, idx) => {
    const px = ox + pt[0] * s;
    const py = oy + pt[1] * s;
    g.fillStyle = "#22c3c9";
    g.beginPath();
    g.arc(px, py, 6 * k, 0, 7);
    g.fill();
    g.font = `bold ${11 * k}px ui-monospace,monospace`;
    g.fillText(`P${idx + 1}`, px + 8 * k, py - 6 * k);
  });

  const ck = S && S.click;
  if (!ck) return;
  const drawBox = (b, col, label, dash) => {
    if (!b) return;
    g.strokeStyle = col;
    g.lineWidth = 2 * k;
    g.setLineDash(dash ? [6 * k, 4 * k] : []);
    g.strokeRect(ox + b[0] * s, oy + b[1] * s, (b[2] - b[0]) * s, (b[3] - b[1]) * s);
    g.setLineDash([]);
    const cx = ox + ((b[0] + b[2]) / 2) * s;
    const cy = oy + ((b[1] + b[3]) / 2) * s;
    g.beginPath();
    g.moveTo(cx - 8 * k, cy);
    g.lineTo(cx + 8 * k, cy);
    g.moveTo(cx, cy - 8 * k);
    g.lineTo(cx, cy + 8 * k);
    g.stroke();
    g.font = `bold ${11 * k}px ui-monospace,monospace`;
    g.fillStyle = col;
    g.fillText(label, ox + b[0] * s, oy + b[3] * s + 14 * k);
  };
  const p = ck.pick;
  const q = ck.place;
  if (p) drawBox(p.box, "#f2a516", `TARGET ${p.kind === "bottle" ? "vial " + (p.number ?? "?") : "object"}${p.lost ? " (searching)" : ""}`, !!p.lost);
  if (q && q.kind === "slot") drawBox(q.box, "#22c3c9", `PLACE slot ${q.number ?? "?"}`, !!q.lost);
  if (q && q.kind === "floor" && q.pixel && !(S.mission && S.mission.running)) {
    const x = ox + q.pixel[0] * s;
    const y = oy + q.pixel[1] * s;
    g.strokeStyle = "#22c3c9";
    g.lineWidth = 2 * k;
    g.beginPath();
    g.arc(x, y, 10 * k, 0, 7);
    g.moveTo(x - 16 * k, y);
    g.lineTo(x + 16 * k, y);
    g.moveTo(x, y - 16 * k);
    g.lineTo(x, y + 16 * k);
    g.stroke();
    g.fillStyle = "#22c3c9";
    g.font = `bold ${11 * k}px ui-monospace,monospace`;
    g.fillText("PLACE", x + 12 * k, y - 12 * k);
  }
}

/* ---------------- servo sliders */
const JOINTS = ["base", "shoulder", "elbow", "gripper"];
let dragging = null;
let slTimer = null;
function buildSliders(lim) {
  $("#sliders").innerHTML = JOINTS.map(
    (j, i) => `<div class="grid grid-cols-[76px_1fr_42px] items-center gap-2 font-mono text-xs">
      <label class="text-[#7d8796]">${i} ${j}</label>
      <input type="range" id="sl_${j}" min="${lim[j][0]}" max="${lim[j][1]}" step="1" class="w-full">
      <output id="so_${j}" class="text-right">—</output>
    </div>`
  ).join("");
  JOINTS.forEach((j) => {
    const el = $("#sl_" + j);
    el.oninput = () => {
      dragging = j;
      $("#so_" + j).textContent = el.value + "°";
      clearTimeout(slTimer);
      slTimer = setTimeout(() => act("/api/servo", { joint: j, angle: +el.value }), 120);
    };
    el.onchange = () => {
      setTimeout(() => (dragging = null), 800);
    };
  });
}

/* ---------------- joystick + safe WASD drive */
const J = { x: 0, y: 0, on: false, timer: null };
(function () {
  const c = $("#joy");
  const g = c.getContext("2d");
  function size() {
    const k = devicePixelRatio || 1;
    c.width = c.clientWidth * k;
    c.height = c.clientWidth * k;
    c.style.height = c.clientWidth + "px";
    draw();
  }
  function draw() {
    const w = c.width;
    const r = w / 2;
    const k = devicePixelRatio || 1;
    g.clearRect(0, 0, w, w);
    g.strokeStyle = "#2e3746";
    g.lineWidth = 2 * k;
    g.beginPath();
    g.arc(r, r, r - 6 * k, 0, 7);
    g.stroke();
    g.setLineDash([4 * k, 6 * k]);
    g.beginPath();
    g.arc(r, r, (r - 6 * k) * 0.2, 0, 7);
    g.stroke();
    g.setLineDash([]);
    g.strokeStyle = "#1d2430";
    g.beginPath();
    g.moveTo(r, 10 * k);
    g.lineTo(r, w - 10 * k);
    g.moveTo(10 * k, r);
    g.lineTo(w - 10 * k, r);
    g.stroke();
    g.fillStyle = "#566070";
    g.font = `${10.5 * k}px ui-monospace,monospace`;
    g.textAlign = "center";
    g.fillText("FWD", r, 22 * k);
    g.fillText("BACK", r, w - 12 * k);
    g.fillText("L", 16 * k, r + 4 * k);
    g.fillText("R", w - 16 * k, r + 4 * k);
    const px = r + J.x * (r - 28 * k);
    const py = r - J.y * (r - 28 * k);
    g.fillStyle = J.on ? "#f2a516" : "#2a323f";
    g.beginPath();
    g.arc(px, py, 22 * k, 0, 7);
    g.fill();
    g.strokeStyle = J.on ? "#ffbf47" : "#3a4454";
    g.lineWidth = 2 * k;
    g.stroke();
  }
  function pos(e) {
    const b = c.getBoundingClientRect();
    const p = e.touches ? e.touches[0] : e;
    const r = b.width / 2;
    let x = (p.clientX - b.left - r) / (r - 28);
    let y = -(p.clientY - b.top - r) / (r - 28);
    const m = Math.hypot(x, y);
    if (m > 1) {
      x /= m;
      y /= m;
    }
    J.x = x;
    J.y = y;
    draw();
  }
  const send = () => {
    if (J.on) api("/api/joystick", { x: J.x, y: J.y });
  };
  const down = (e) => {
    e.preventDefault();
    J.on = true;
    pos(e);
    send();
    clearInterval(J.timer);
    J.timer = setInterval(send, 230);
  };
  const move = (e) => {
    if (J.on) {
      e.preventDefault();
      pos(e);
    }
  };
  const up = () => {
    if (!J.on) return;
    J.on = false;
    J.x = 0;
    J.y = 0;
    clearInterval(J.timer);
    api("/api/joystick", { x: 0, y: 0 });
    draw();
  };
  c.addEventListener("pointerdown", (e) => {
    c.setPointerCapture(e.pointerId);
    down(e);
  });
  c.addEventListener("pointermove", move);
  c.addEventListener("pointerup", up);
  c.addEventListener("pointercancel", up);
  window.addEventListener("blur", up);
  new ResizeObserver(size).observe(c);
})();

let wasdOn = false;
let wasdTimer = null;
const keysDown = new Set();
const KEY_MAP = { KeyW: "forward", ArrowUp: "forward", KeyS: "back", ArrowDown: "back", KeyA: "left", ArrowLeft: "left", KeyD: "right", ArrowRight: "right" };
function stopWasd() {
  if (keysDown.size) {
    keysDown.clear();
    clearInterval(wasdTimer);
    wasdTimer = null;
    api("/api/manual", { cmd: "stop" });
  }
}
$("#wasdToggle").onclick = () => {
  wasdOn = !wasdOn;
  if (!wasdOn) stopWasd();
  $("#wasdToggle").textContent = wasdOn ? "WASD ON" : "WASD OFF";
  $("#wasdToggle").setAttribute("aria-pressed", String(wasdOn));
  $("#wasdToggle").classList.toggle("border-[#f2a516]", wasdOn);
  $("#wasdToggle").classList.toggle("text-[#f2a516]", wasdOn);
};
function pulseWasd() {
  const first = [...keysDown].map((k) => KEY_MAP[k]).find(Boolean);
  if (first && S && S.mode === "manual" && !S.estop) api("/api/manual", { cmd: first });
}
document.addEventListener("keydown", (e) => {
  if (!wasdOn || /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
  if (!KEY_MAP[e.code]) return;
  e.preventDefault();
  if (!keysDown.has(e.code)) {
    keysDown.add(e.code);
    pulseWasd();
    clearInterval(wasdTimer);
    wasdTimer = setInterval(pulseWasd, 220);
  }
});
document.addEventListener("keyup", (e) => {
  if (keysDown.delete(e.code) && keysDown.size === 0) stopWasd();
});
window.addEventListener("blur", stopWasd);

/* ---------------- map tabs: Floor Map & 123-Node Workbench Blueprint */
function syncZoomUi() {
  const btn = $("#mapZoomReset");
  if (!btn) return;
  const cam = activeMapTab === "workbench" ? wbCam : floorCam;
  btn.textContent = Math.round(cam.zoom * 100) + "%";
}

function setMapTab(tab) {
  activeMapTab = tab;
  const isFloor = tab === "floor";
  $("#floorView").classList.toggle("hidden", !isFloor);
  $("#floorView").classList.toggle("flex", isFloor);
  $("#wbView").classList.toggle("hidden", isFloor);
  $("#wbView").classList.toggle("flex", !isFloor);
  $("#tabMapFloor").setAttribute("aria-selected", String(isFloor));
  $("#tabMapWb").setAttribute("aria-selected", String(!isFloor));
  $("#tabMapFloor").className = isFloor
    ? "cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold text-[#14100a]"
    : "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-bold text-[#8a95a5] hover:text-white";
  $("#tabMapWb").className = !isFloor
    ? "cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold text-[#14100a]"
    : "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-bold text-[#8a95a5] hover:text-white";
  syncZoomUi();
  if (!isFloor && !wbMapData) fetchWorkbenchMap();
  requestAnimationFrame(() => {
    if (isFloor) drawMap();
    else drawWorkbenchMap();
  });
}

$("#tabMapFloor").onclick = () => setMapTab("floor");
$("#tabMapWb").onclick = () => setMapTab("workbench");

if ($("#floorWbToggle")) {
  $("#floorWbToggle").onclick = () => {
    floorWbOn = !floorWbOn;
    $("#floorWbToggle").setAttribute("aria-pressed", String(floorWbOn));
    $("#floorWbToggle").classList.toggle("border-[#f2a516]", floorWbOn);
    $("#floorWbToggle").classList.toggle("text-[#f2a516]", floorWbOn);
    $("#floorWbToggle").classList.toggle("border-[#2e3746]", !floorWbOn);
    $("#floorWbToggle").classList.toggle("text-[#8a95a5]", !floorWbOn);
    drawMap();
  };
}

async function fetchWorkbenchMap() {
  if (!TOKEN) return;
  const r = await api("/api/workbench/map");
  if (r && r.ok) {
    wbMapData = r;
    $("#tabMapWb").textContent = `WORKBENCH (${(r.nodes || []).length})`;
    renderQuickTargetPills();
    renderQuickDropSpots();
    drawMap();
    drawWorkbenchMap();
  }
}

function syncCanvasSize(c) {
  const k = devicePixelRatio || 1;
  const cw = Math.max(0, Math.round(c.clientWidth));
  const ch = Math.max(0, Math.round(c.clientHeight));
  const bw = Math.round(cw * k);
  const bh = Math.round(ch * k);
  if (c.width !== bw || c.height !== bh) {
    c.width = bw;
    c.height = bh;
  }
  return k;
}

function wbTransform(rectW, rectH, k) {
  const pad = 16 * k;
  const sx = (rectW - 2 * pad) / wbMapData.width;
  const sy = (rectH - 2 * pad) / wbMapData.height;
  const baseSc = Math.max(0.01, Math.min(sx, sy));
  const sc = baseSc * wbCam.zoom;
  const viewCx = wbMapData.width / 2 + wbCam.panX;
  const viewCy = wbMapData.height / 2 + wbCam.panY;
  const ox = rectW / 2 - viewCx * sc;
  const oy = rectH / 2 - viewCy * sc;
  return { sc, baseSc, ox, oy };
}

function drawWorkbenchMap() {
  const c = $("#wbMap");
  if (!c || activeMapTab !== "workbench" || c.clientWidth < 10 || c.clientHeight < 10) return;
  const k = syncCanvasSize(c);
  const W = c.width;
  const H = c.height;
  const g = c.getContext("2d");
  g.fillStyle = "#0a0d12";
  g.fillRect(0, 0, W, H);
  if (!wbMapData || !wbMapData.nodes) {
    g.fillStyle = "#8a95a5";
    g.font = `${12 * k}px ui-monospace,monospace`;
    g.fillText("loading workbench map…", 16 * k, 28 * k);
    return;
  }
  const tf = wbTransform(W, H, k);
  const sc = tf.sc;
  const ox = tf.ox;
  const oy = tf.oy;
  const px = (u) => ox + u * sc;
  const py = (v) => oy + v * sc;
  const mapW = wbMapData.width * sc;
  const mapH = wbMapData.height * sc;

  // Sheet border & engraved tabletop tint
  g.fillStyle = "#0d121a";
  g.fillRect(ox, oy, mapW, mapH);
  g.strokeStyle = "#2b3545";
  g.lineWidth = 1.25 * k;
  g.strokeRect(ox, oy, mapW, mapH);

  // Cartesian grid lines (15 x 7)
  const grid = wbMapData.grid || {};
  g.strokeStyle = "#1d2634";
  g.lineWidth = 1 * k;
  (grid.col_xs_px || []).forEach((x) => {
    g.beginPath();
    g.moveTo(px(x), oy);
    g.lineTo(px(x), oy + mapH);
    g.stroke();
  });
  (grid.row_ys_px || []).forEach((y) => {
    g.beginPath();
    g.moveTo(ox, py(y));
    g.lineTo(ox + mapW, py(y));
    g.stroke();
  });

  // Vertical dashed centerline (matches workbench-format.png)
  const orig = grid.origin_px || [wbMapData.width / 2, 0];
  g.save();
  g.beginPath();
  g.rect(ox, oy, mapW, mapH);
  g.clip();
  g.strokeStyle = "#485468";
  g.lineWidth = 1 * k;
  g.setLineDash([4 * k, 4 * k]);
  g.beginPath();
  g.moveTo(px(orig[0]), oy);
  g.lineTo(px(orig[0]), oy + mapH);
  g.stroke();
  g.setLineDash([]);

  // Central top source cylinder + 3 concentric guide arcs
  const cyl = wbMapData.cylinder || { center_px: [orig[0], 0], radius_px: 192 };
  const cx0 = px(cyl.center_px[0]);
  const cy0 = py(cyl.center_px[1]);
  const cylR = cyl.radius_px * sc;
  [0, 24, 46, 68].forEach((dr, idx) => {
    g.strokeStyle = idx === 0 ? "#8a95a5" : "#3a4659";
    g.lineWidth = (idx === 0 ? 1.5 : 1) * k;
    g.beginPath();
    g.arc(cx0, cy0, cylR + dr * sc, 0.05, Math.PI - 0.05);
    g.stroke();
  });

  // Radial spoke rays from cylinder center to pink 1..11 & blue 21..31 nodes
  const byId = new Map(wbMapData.nodes.map((n) => [Number(n.id), n]));
  g.strokeStyle = "#2b3648";
  g.lineWidth = 1 * k;
  for (let i = 1; i <= 11; i++) {
    const pNode = byId.get(i);
    const bNode = byId.get(20 + i);
    const endN = bNode || pNode;
    if (endN) {
      g.beginPath();
      g.moveTo(cx0, cy0);
      g.lineTo(px(endN.u), py(endN.v));
      g.stroke();
    }
  }
  g.restore();

  const tid = S && S.workbench ? S.workbench.target_id : null;

  // Draw Cartesian nodes first so special ring markers remain prominent on top
  const drawOrder = [...wbMapData.nodes].sort((a, b) => {
    const rank = { grey: 0, green: 1, blue: 2, red: 3, pink: 4 };
    return (rank[wbGroup(a)] ?? 0) - (rank[wbGroup(b)] ?? 0);
  });

  const zScale = Math.min(1.55, Math.sqrt(wbCam.zoom));
  drawOrder.forEach((n) => {
    const grp = wbGroup(n);
    const col = WB_COLORS[grp] || WB_COLORS.grey;
    const x = px(n.u);
    const y = py(n.v);
    const isTarget = tid != null && Number(n.id) === Number(tid);
    const isHover = hoveredWbId != null && Number(n.id) === Number(hoveredWbId);

    const baseR = grp === "pink" ? 8.2 : grp === "blue" ? 6.6 : grp === "red" ? 6.2 : grp === "green" ? 4.4 : 3.6;
    const r = baseR * zScale * k;

    g.fillStyle = col;
    g.beginPath();
    g.arc(x, y, r, 0, 7);
    g.fill();

    if (grp === "pink" || grp === "blue" || grp === "red") {
      g.strokeStyle = "#0a0d12";
      g.lineWidth = 1 * k;
      g.stroke();
      g.fillStyle = "#ffffff";
      g.font = `bold ${(grp === "pink" ? 8.5 : 7.5) * zScale * k}px ui-monospace,monospace`;
      g.textAlign = "center";
      g.textBaseline = "middle";
      g.fillText(String(n.id), x, y + 0.5 * k);
    } else if (grp === "green") {
      g.fillStyle = "#cfd6df";
      g.font = `${8 * Math.min(1.3, zScale) * k}px ui-monospace,monospace`;
      g.textAlign = "center";
      g.textBaseline = "top";
      g.fillText(String(n.id), x, y + r + 2 * k);
    } else if (grp === "grey" && wbCam.zoom >= 1.45) {
      g.fillStyle = "#9aa5b5";
      g.font = `${7.5 * Math.min(1.25, zScale) * k}px ui-monospace,monospace`;
      g.textAlign = "center";
      g.textBaseline = "top";
      g.fillText(String(n.id), x, y + r + 1.5 * k);
    }

    if (isHover) {
      g.strokeStyle = "#ffffff";
      g.lineWidth = 1.6 * k;
      g.beginPath();
      g.arc(x, y, r + 3.5 * k, 0, 7);
      g.stroke();
    }
    if (isTarget) {
      g.strokeStyle = "#f2a516";
      g.lineWidth = 2.2 * k;
      g.beginPath();
      g.arc(x, y, r + 5.5 * k, 0, 7);
      g.stroke();
    }
  });
  g.textAlign = "left";
  g.textBaseline = "alphabetic";
}

function wbNodeAtEvent(e) {
  if (!wbMapData || !wbMapData.nodes) return null;
  const rect = $("#wbMap").getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return null;
  const tf = wbTransform(rect.width, rect.height, 1);
  const cx = (e.clientX - rect.left - tf.ox) / tf.sc;
  const cy = (e.clientY - rect.top - tf.oy) / tf.sc;

  let best = null;
  let bestD = Infinity;
  wbMapData.nodes.forEach((n) => {
    const d = Math.hypot(n.u - cx, n.v - cy);
    if (d < bestD) {
      bestD = d;
      best = n;
    }
  });
  return best && bestD * tf.sc <= 24 ? best : null;
}

$("#wbMap").addEventListener("mousemove", (e) => {
  const best = wbNodeAtEvent(e);
  const nextId = best ? Number(best.id) : null;
  if (nextId !== hoveredWbId) {
    hoveredWbId = nextId;
    drawWorkbenchMap();
  }
  if ($("#wbMapHint")) {
    if (best) {
      const grp = wbGroup(best);
      const xcm = best.x_cm != null ? Number(best.x_cm).toFixed(1) : "—";
      const ycm = best.y_cm != null ? Number(best.y_cm).toFixed(1) : "—";
      $("#wbMapHint").textContent = `Node #${best.id} · ${WB_GROUP_NAMES[grp] || grp} · (${xcm}, ${ycm}) cm`;
    } else {
      $("#wbMapHint").textContent = "Click a node to target drop spot";
    }
  }
});

$("#wbMap").addEventListener("mouseleave", () => {
  if (hoveredWbId !== null) {
    hoveredWbId = null;
    drawWorkbenchMap();
  }
  if ($("#wbMapHint")) $("#wbMapHint").textContent = "Click a node to target drop spot";
});

$("#wbMap").addEventListener("click", (e) => {
  if (wbLastDragDist >= 5) return;
  const best = wbNodeAtEvent(e);
  if (best) {
    $("#wbTargetIn").value = String(best.id);
    setTargetSpot(best.id);
  }
});

/* ---------------- floor map & radar */
function drawMap() {
  if (activeMapTab !== "floor") return;
  const c = $("#map");
  if (!c || c.clientWidth < 10 || c.clientHeight < 10) return;
  const g = c.getContext("2d");
  const k = syncCanvasSize(c);
  const W = c.width;
  const H = c.height;
  g.fillStyle = "#0a0d12";
  g.fillRect(0, 0, W, H);
  if (!S) return;
  const M = S.map;
  const P = M.pose;
  const reg = S.registry || [];
  const pts = [[P.x, P.y], [0, 0]];
  reg.forEach((o) => {
    if (o.world_x != null) pts.push([o.world_x, o.world_y]);
  });
  let span = 120;
  pts.forEach((p) => {
    span = Math.max(span, Math.abs(p[0] - P.x) * 2.3, Math.abs(p[1] - P.y) * 2.3);
  });
  span = Math.min(span, 600);
  floorLastSpan = span;
  const baseSc = Math.min(W, H) / span;
  const sc = baseSc * floorCam.zoom;
  const viewX = P.x + floorCam.panX;
  const viewY = P.y + floorCam.panY;
  const cx = W / 2;
  const cy = H / 2;
  const X = (x) => cx + (x - viewX) * sc;
  const Y = (y) => cy - (y - viewY) * sc;

  g.strokeStyle = "#151a22";
  g.lineWidth = 1;
  const visHalfW = (W / 2) / sc;
  const visHalfH = (H / 2) / sc;
  const effSpan = Math.max(visHalfW, visHalfH) * 2;
  const step = effSpan > 300 ? 50 : effSpan > 110 ? 20 : effSpan > 45 ? 10 : 5;
  for (let gx = Math.floor((viewX - visHalfW) / step) * step; gx <= viewX + visHalfW + step; gx += step) {
    g.beginPath();
    g.moveTo(X(gx), 0);
    g.lineTo(X(gx), H);
    g.stroke();
  }
  for (let gy = Math.floor((viewY - visHalfH) / step) * step; gy <= viewY + visHalfH + step; gy += step) {
    g.beginPath();
    g.moveTo(0, Y(gy));
    g.lineTo(W, Y(gy));
    g.stroke();
  }

  // Engraved Workbench Edges Underlay aligned in world cm (source cylinder at platform_y = 80 cm)
  if (floorWbOn && wbMapData && wbMapData.nodes) {
    const PLAT_Y = 80;
    const grid = wbMapData.grid || {};
    const orig = grid.origin_px || [wbMapData.width / 2, 0];
    const pitch = Number(wbMapData.grid_pitch_cm || 10.0);
    const dxPx = Number(grid.dx_px || 87.88);
    const dyPx = Number(grid.dy_px || 85.64);
    const pxToWx = (u) => ((u - orig[0]) / dxPx) * pitch;
    const pyToWy = (v) => PLAT_Y - ((v - orig[1]) / dyPx) * pitch;

    g.save();
    g.globalAlpha = 0.55;
    g.strokeStyle = "#222c3c";
    g.lineWidth = 1 * k;
    const colXs = grid.col_xs_px || [];
    const rowYs = grid.row_ys_px || [];
    if (colXs.length && rowYs.length) {
      const wx0 = pxToWx(colXs[0]), wx1 = pxToWx(colXs[colXs.length - 1]);
      const wy0 = pyToWy(rowYs[0]), wy1 = pyToWy(rowYs[rowYs.length - 1]);
      colXs.forEach((ux) => {
        const wx = pxToWx(ux);
        g.beginPath();
        g.moveTo(X(wx), Y(wy0));
        g.lineTo(X(wx), Y(wy1));
        g.stroke();
      });
      rowYs.forEach((vy) => {
        const wy = pyToWy(vy);
        g.beginPath();
        g.moveTo(X(wx0), Y(wy));
        g.lineTo(X(wx1), Y(wy));
        g.stroke();
      });
    }

    // Semicircular cylinder & outer concentric arcs around (0, PLAT_Y)
    const cylR = Number((wbMapData.cylinder && wbMapData.cylinder.radius_cm) || 22.09);
    [0, 2.7, 5.2, 7.7].forEach((dr, idx) => {
      g.strokeStyle = idx === 0 ? "#68768a" : "#2e394a";
      g.lineWidth = (idx === 0 ? 1.5 : 1) * k;
      g.beginPath();
      g.arc(X(0), Y(PLAT_Y), (cylR + dr) * sc, 0.05, Math.PI - 0.05);
      g.stroke();
    });

    // Workbench color-coded edge nodes & radial spokes
    const byId = new Map(wbMapData.nodes.map((n) => [Number(n.id), n]));
    g.strokeStyle = "#263244";
    g.lineWidth = 1 * k;
    for (let i = 1; i <= 11; i++) {
      const endN = byId.get(20 + i) || byId.get(i);
      if (endN && endN.x_cm != null && endN.y_cm != null) {
        g.beginPath();
        g.moveTo(X(0), Y(PLAT_Y));
        g.lineTo(X(endN.x_cm), Y(PLAT_Y - endN.y_cm));
        g.stroke();
      }
    }

    const tid = S && S.workbench ? S.workbench.target_id : null;
    const fz = Math.min(1.8, Math.sqrt(floorCam.zoom));
    wbMapData.nodes.forEach((n) => {
      if (n.x_cm == null || n.y_cm == null) return;
      const grp = wbGroup(n);
      const nx = X(n.x_cm);
      const ny = Y(PLAT_Y - n.y_cm);
      g.fillStyle = WB_COLORS[grp] || WB_COLORS.grey;
      const nr = (grp === "pink" ? 3.8 : grp === "blue" || grp === "red" ? 3.2 : grp === "green" ? 2.4 : 1.8) * fz * k;
      g.beginPath();
      g.arc(nx, ny, nr, 0, 7);
      g.fill();
      if (floorCam.zoom >= 1.6 && (grp === "pink" || grp === "blue" || grp === "red")) {
        g.globalAlpha = 0.9;
        g.fillStyle = "#d7dde6";
        g.font = `${8.5 * k}px ui-monospace,monospace`;
        g.textAlign = "center";
        g.textBaseline = "bottom";
        g.fillText(String(n.id), nx, ny - nr - 1.5 * k);
        g.globalAlpha = 0.55;
      }
      if (tid != null && Number(n.id) === Number(tid)) {
        g.globalAlpha = 1;
        g.strokeStyle = "#f2a516";
        g.lineWidth = 2 * k;
        g.beginPath();
        g.arc(nx, ny, nr + 3.5 * k, 0, 7);
        g.stroke();
        g.globalAlpha = 0.55;
      }
    });
    g.textAlign = "left";
    g.textBaseline = "alphabetic";
    g.restore();
  }

  const cs = Math.max(2, M.cell_cm * sc);
  g.fillStyle = "rgba(192,57,43,.85)";
  M.obstacles.forEach((o) => g.fillRect(X(o[0]) - cs / 2, Y(o[1]) - cs / 2, cs, cs));
  if (M.trail.length > 1) {
    g.strokeStyle = "rgba(242,165,22,.35)";
    g.lineWidth = 1.5 * k;
    g.beginPath();
    M.trail.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
    g.stroke();
  }
  if (M.path.length > 1) {
    g.strokeStyle = "#22c3c9";
    g.lineWidth = 2 * k;
    g.setLineDash([6 * k, 4 * k]);
    g.beginPath();
    M.path.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
    g.stroke();
    g.setLineDash([]);
  }
  g.strokeStyle = "#566070";
  g.lineWidth = 1.5 * k;
  g.strokeRect(X(0) - 6 * k, Y(0) - 6 * k, 12 * k, 12 * k);
  g.fillStyle = "#566070";
  g.font = `${10 * k}px ui-monospace,monospace`;
  g.fillText("HOME", X(0) + 9 * k, Y(0) + 4 * k);

  reg.forEach((o) => {
    if (o.world_x == null) return;
    const x = X(o.world_x);
    const y = Y(o.world_y);
    if (o.number == null) {
      g.fillStyle = "rgba(125,135,150,.5)";
      g.beginPath();
      g.arc(x, y, 3 * k, 0, 7);
      g.fill();
      return;
    }
    const col =
      o.kind === "slot"
        ? wbColorForId(o.number)
        : { verified: "#2fc76b", delivered: "#22c3c9", failed: "#ef4444", picked: "#3b9cf5", target: "#f2a516" }[o.status] || "#2fc76b";
    g.fillStyle = col;
    if (o.kind === "slot") {
      g.fillRect(x - 5 * k, y - 5 * k, 10 * k, 10 * k);
      g.strokeStyle = "#0a0d12";
      g.lineWidth = 1.2 * k;
      g.strokeRect(x - 5 * k, y - 5 * k, 10 * k, 10 * k);
    } else {
      g.beginPath();
      g.arc(x, y, 5.5 * k, 0, 7);
      g.fill();
    }
    g.fillStyle = "#d7dde6";
    g.font = `bold ${10.5 * k}px ui-monospace,monospace`;
    g.fillText((o.kind === "slot" ? "S" : "V") + (o.number ?? "?"), x + 7 * k, y - 6 * k);
  });

  const a = (P.heading * Math.PI) / 180;
  const rx = X(P.x);
  const ry = Y(P.y);
  const L = 13 * k;
  g.save();
  g.translate(rx, ry);
  g.rotate(a);
  g.fillStyle = "#f2a516";
  g.beginPath();
  g.moveTo(0, -L);
  g.lineTo(L * 0.7, L * 0.8);
  g.lineTo(0, L * 0.4);
  g.lineTo(-L * 0.7, L * 0.8);
  g.closePath();
  g.fill();
  g.restore();

  if (S.dist_cm != null) {
    g.strokeStyle = "rgba(242,165,22,.5)";
    g.lineWidth = 1 * k;
    g.beginPath();
    g.moveTo(rx, ry);
    const d = Math.min(S.dist_cm, 150);
    g.lineTo(rx + Math.sin(a) * d * sc, ry - Math.cos(a) * d * sc);
    g.stroke();
  }
  g.fillStyle = "#566070";
  g.font = `${10 * k}px ui-monospace,monospace`;
  const zTxt = Math.abs(floorCam.zoom - 1) > 0.02 ? ` · ${Math.round(floorCam.zoom * 100)}%` : "";
  g.fillText(`${step} cm grid${zTxt}`, 8 * k, H - 8 * k);
  $("#poseTxt").textContent = `x ${P.x.toFixed(0)}  y ${P.y.toFixed(0)}  θ ${P.heading.toFixed(0)}°`;
}

/* ---------------- map zoom, pan & Excel-style quadrant splitters */
function zoomFloorAt(factor, clientX, clientY) {
  const c = $("#map");
  if (!c) return;
  const k = devicePixelRatio || 1;
  const W = c.width || Math.max(1, c.clientWidth * k);
  const H = c.height || Math.max(1, c.clientHeight * k);
  const baseSc = Math.min(W, H) / (floorLastSpan || 120);
  const scOld = baseSc * floorCam.zoom;
  const rect = c.getBoundingClientRect();
  const rx = clientX != null ? (clientX - rect.left) * k : W / 2;
  const ry = clientY != null ? (clientY - rect.top) * k : H / 2;
  const u = (rx - W / 2) / scOld + floorCam.panX;
  const v = -(ry - H / 2) / scOld + floorCam.panY;
  floorCam.zoom = Math.max(0.5, Math.min(12, floorCam.zoom * factor));
  const scNew = baseSc * floorCam.zoom;
  floorCam.panX = u - (rx - W / 2) / scNew;
  floorCam.panY = v + (ry - H / 2) / scNew;
  syncZoomUi();
  drawMap();
}

function zoomWbAt(factor, clientX, clientY) {
  const c = $("#wbMap");
  if (!c || !wbMapData) return;
  const k = devicePixelRatio || 1;
  const W = c.width || Math.max(1, c.clientWidth * k);
  const H = c.height || Math.max(1, c.clientHeight * k);
  const tfOld = wbTransform(W, H, k);
  const rect = c.getBoundingClientRect();
  const rx = clientX != null ? (clientX - rect.left) * k : W / 2;
  const ry = clientY != null ? (clientY - rect.top) * k : H / 2;
  const u = (rx - tfOld.ox) / tfOld.sc;
  const v = (ry - tfOld.oy) / tfOld.sc;
  wbCam.zoom = Math.max(0.6, Math.min(12, wbCam.zoom * factor));
  const scNew = tfOld.baseSc * wbCam.zoom;
  const oxNew = rx - u * scNew;
  const oyNew = ry - v * scNew;
  wbCam.panX = (W / 2 - oxNew) / scNew - wbMapData.width / 2;
  wbCam.panY = (H / 2 - oyNew) / scNew - wbMapData.height / 2;
  syncZoomUi();
  drawWorkbenchMap();
}

function attachPanZoom(canvasEl, kind) {
  if (!canvasEl) return;
  const cam = kind === "workbench" ? wbCam : floorCam;
  const redraw = kind === "workbench" ? drawWorkbenchMap : drawMap;
  const zoomAt = kind === "workbench" ? zoomWbAt : zoomFloorAt;
  const ptrs = new Map();
  let lastPinchDist = 0;

  canvasEl.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const factor = Math.exp(-e.deltaY * 0.002);
      zoomAt(factor, e.clientX, e.clientY);
    },
    { passive: false }
  );

  canvasEl.addEventListener("dblclick", () => {
    cam.zoom = 1;
    cam.panX = 0;
    cam.panY = 0;
    syncZoomUi();
    redraw();
  });

  canvasEl.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 && e.pointerType === "mouse") return;
    canvasEl.setPointerCapture(e.pointerId);
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (ptrs.size === 1) {
      if (kind === "workbench") wbLastDragDist = 0;
      canvasEl.classList.add("panning");
    } else if (ptrs.size === 2) {
      const [p1, p2] = [...ptrs.values()];
      lastPinchDist = Math.hypot(p2.x - p1.x, p2.y - p1.y);
    }
  });

  canvasEl.addEventListener("pointermove", (e) => {
    if (!ptrs.has(e.pointerId)) return;
    const prev = ptrs.get(e.pointerId);
    const dx = e.clientX - prev.x;
    const dy = e.clientY - prev.y;
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (ptrs.size === 1) {
      if (kind === "workbench") wbLastDragDist += Math.hypot(dx, dy);
      const k = devicePixelRatio || 1;
      if (kind === "workbench") {
        if (!wbMapData) return;
        const sc = wbTransform(canvasEl.width || 1, canvasEl.height || 1, k).sc;
        cam.panX -= (dx * k) / sc;
        cam.panY -= (dy * k) / sc;
      } else {
        const W = canvasEl.width || Math.max(1, canvasEl.clientWidth * k);
        const H = canvasEl.height || Math.max(1, canvasEl.clientHeight * k);
        const sc = (Math.min(W, H) / (floorLastSpan || 120)) * cam.zoom;
        cam.panX -= (dx * k) / sc;
        cam.panY += (dy * k) / sc;
      }
      redraw();
    } else if (ptrs.size === 2) {
      const [p1, p2] = [...ptrs.values()];
      const d = Math.hypot(p2.x - p1.x, p2.y - p1.y);
      if (lastPinchDist > 4 && d > 4) {
        zoomAt(d / lastPinchDist, (p1.x + p2.x) / 2, (p1.y + p2.y) / 2);
      }
      lastPinchDist = d;
    }
  });

  const endPtr = (e) => {
    ptrs.delete(e.pointerId);
    if (ptrs.size < 2) lastPinchDist = 0;
    if (ptrs.size === 0) canvasEl.classList.remove("panning");
  };
  canvasEl.addEventListener("pointerup", endPtr);
  canvasEl.addEventListener("pointercancel", endPtr);
}

attachPanZoom($("#map"), "floor");
attachPanZoom($("#wbMap"), "workbench");

if ($("#mapZoomIn")) {
  $("#mapZoomIn").onclick = () => (activeMapTab === "workbench" ? zoomWbAt(1.25) : zoomFloorAt(1.25));
}
if ($("#mapZoomOut")) {
  $("#mapZoomOut").onclick = () => (activeMapTab === "workbench" ? zoomWbAt(0.8) : zoomFloorAt(0.8));
}
if ($("#mapZoomReset")) {
  $("#mapZoomReset").onclick = () => {
    const cam = activeMapTab === "workbench" ? wbCam : floorCam;
    cam.zoom = 1;
    cam.panX = 0;
    cam.panY = 0;
    syncZoomUi();
    if (activeMapTab === "workbench") drawWorkbenchMap();
    else drawMap();
  };
}

function initSplitters() {
  const DEFAULT_LAYOUT = { topLeft: 58, topH: 580, mid1: 33.3, mid2: 33.4, mid3: 33.3 };
  let lay = { ...DEFAULT_LAYOUT };
  try {
    const saved = JSON.parse(localStorage.getItem("fef4sd_layout") || "null");
    if (saved && typeof saved === "object") lay = { ...DEFAULT_LAYOUT, ...saved };
  } catch {}

  const topQuad = $("#topQuad");
  const midQuad = $("#midQuad");
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function applyLayout() {
    lay.topLeft = clamp(Number(lay.topLeft) || 58, 26, 76);
    lay.topH = clamp(Number(lay.topH) || 580, 430, 1100);
    lay.mid1 = clamp(Number(lay.mid1) || 33.3, 20, 60);
    lay.mid2 = clamp(Number(lay.mid2) || 33.4, 20, 60);
    lay.mid3 = clamp(100 - lay.mid1 - lay.mid2, 20, 60);
    if (topQuad) {
      topQuad.style.setProperty("--top-left", lay.topLeft.toFixed(2) + "fr");
      topQuad.style.setProperty("--top-right", (100 - lay.topLeft).toFixed(2) + "fr");
      topQuad.style.setProperty("--top-h", Math.round(lay.topH) + "px");
    }
    if (midQuad) {
      midQuad.style.setProperty("--mid-1", lay.mid1.toFixed(2) + "fr");
      midQuad.style.setProperty("--mid-2", lay.mid2.toFixed(2) + "fr");
      midQuad.style.setProperty("--mid-3", lay.mid3.toFixed(2) + "fr");
    }
  }

  function saveLayout() {
    try {
      localStorage.setItem("fef4sd_layout", JSON.stringify(lay));
    } catch {}
  }

  applyLayout();

  function wireHandle(el, onDelta, onReset, axis) {
    if (!el) return;
    let dragging = false;
    let lastPos = 0;

    el.addEventListener("dblclick", () => {
      onReset();
      applyLayout();
      saveLayout();
    });

    el.addEventListener("keydown", (e) => {
      if (e.key === "Home") {
        e.preventDefault();
        onReset();
        applyLayout();
        saveLayout();
        return;
      }
      const step = e.shiftKey ? 40 : 14;
      if (axis === "x" && (e.key === "ArrowLeft" || e.key === "ArrowRight")) {
        e.preventDefault();
        onDelta(e.key === "ArrowRight" ? step : -step);
        applyLayout();
        saveLayout();
      } else if (axis === "y" && (e.key === "ArrowUp" || e.key === "ArrowDown")) {
        e.preventDefault();
        onDelta(e.key === "ArrowDown" ? step : -step);
        applyLayout();
        saveLayout();
      }
    });

    el.addEventListener("mousedown", (e) => e.preventDefault());
    el.addEventListener("dragstart", (e) => e.preventDefault());

    el.addEventListener("pointerdown", (e) => {
      if (e.button !== 0 && e.pointerType === "mouse") return;
      e.preventDefault();
      dragging = true;
      lastPos = axis === "x" ? e.clientX : e.clientY;
      el.classList.add("active");
      document.body.classList.add("is-resizing");
    });

    window.addEventListener("pointermove", (e) => {
      if (!dragging) return;
      const cur = axis === "x" ? e.clientX : e.clientY;
      const delta = cur - lastPos;
      lastPos = cur;
      onDelta(delta);
      applyLayout();
    });

    const stopDrag = () => {
      if (!dragging) return;
      dragging = false;
      el.classList.remove("active");
      document.body.classList.remove("is-resizing");
      saveLayout();
    };
    window.addEventListener("pointerup", stopDrag);
    window.addEventListener("blur", stopDrag);
  }

  wireHandle(
    $("#splitTopX"),
    (dx) => {
      if (!topQuad) return;
      const usableW = Math.max(400, topQuad.clientWidth - 10);
      lay.topLeft = clamp(lay.topLeft + (dx / usableW) * 100, 26, 76);
    },
    () => {
      lay.topLeft = DEFAULT_LAYOUT.topLeft;
    },
    "x"
  );

  wireHandle(
    $("#splitTopY"),
    (dy) => {
      lay.topH = clamp(lay.topH + dy, 430, 1100);
    },
    () => {
      lay.topH = DEFAULT_LAYOUT.topH;
    },
    "y"
  );

  wireHandle(
    $("#splitMid1"),
    (dx) => {
      if (!midQuad) return;
      const usableW = Math.max(400, midQuad.clientWidth - 20);
      const dPct = (dx / usableW) * 100;
      const next1 = clamp(lay.mid1 + dPct, 20, 100 - lay.mid3 - 20);
      const applied = next1 - lay.mid1;
      lay.mid1 = next1;
      lay.mid2 -= applied;
    },
    () => {
      lay.mid1 = DEFAULT_LAYOUT.mid1;
      lay.mid2 = DEFAULT_LAYOUT.mid2;
      lay.mid3 = DEFAULT_LAYOUT.mid3;
    },
    "x"
  );

  wireHandle(
    $("#splitMid2"),
    (dx) => {
      if (!midQuad) return;
      const usableW = Math.max(400, midQuad.clientWidth - 20);
      const dPct = (dx / usableW) * 100;
      const next2 = clamp(lay.mid2 + dPct, 20, 100 - lay.mid1 - 20);
      const applied = next2 - lay.mid2;
      lay.mid2 = next2;
      lay.mid3 -= applied;
    },
    () => {
      lay.mid1 = DEFAULT_LAYOUT.mid1;
      lay.mid2 = DEFAULT_LAYOUT.mid2;
      lay.mid3 = DEFAULT_LAYOUT.mid3;
    },
    "x"
  );
}

initSplitters();

if (typeof ResizeObserver !== "undefined") {
  let rafDraw = 0;
  const ro = new ResizeObserver(() => {
    if (rafDraw) return;
    rafDraw = requestAnimationFrame(() => {
      rafDraw = 0;
      if (activeMapTab === "floor") drawMap();
      else drawWorkbenchMap();
      drawClick();
    });
  });
  ["#floorCanvasWrap", "#wbCanvasWrap", "#camBox"].forEach((sel) => {
    const el = $(sel);
    if (el) ro.observe(el);
  });
}

function drawRadar() {
  const c = $("#radar");
  const g = c.getContext("2d");
  const k = devicePixelRatio || 1;
  if (c.width !== c.clientWidth * k) {
    c.width = c.clientWidth * k;
    c.height = 96 * k;
    c.style.height = "96px";
  }
  const W = c.width;
  const H = c.height;
  const cx = W / 2;
  const cy = H - 6 * k;
  const R = H - 14 * k;
  g.clearRect(0, 0, W, H);
  g.strokeStyle = "#1d2430";
  g.lineWidth = 1;
  [0.33, 0.66, 1].forEach((f) => {
    g.beginPath();
    g.arc(cx, cy, R * f, Math.PI, 2 * Math.PI);
    g.stroke();
  });
  if (!S) return;
  (S.radar || []).forEach(([ang, d], i, arr) => {
    if (d == null || Math.abs(ang) > 90) return;
    const r = (Math.min(d, 150) / 150) * R;
    const t = ((ang - 90) * Math.PI) / 180;
    g.fillStyle = `rgba(242,165,22,${0.25 + (0.75 * i) / arr.length})`;
    g.beginPath();
    g.arc(cx + Math.cos(t) * r, cy + Math.sin(t) * r, 2.5 * k, 0, 7);
    g.fill();
  });
  g.fillStyle = "#566070";
  g.font = `${9 * k}px ui-monospace,monospace`;
  g.fillText("150 cm", cx + R - 34 * k, cy - 2 * k);
}

/* ---------------- bottom dock tabs & activity log */
$$(".dock-tab").forEach((btn) => {
  btn.onclick = () => {
    const target = btn.dataset.dock;
    $$(".dock-tab").forEach((b) => {
      const on = b === btn;
      b.setAttribute("aria-selected", String(on));
      b.className = on
        ? "dock-tab cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold text-[#14100a]"
        : "dock-tab cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-semibold text-[#8a95a5] hover:text-white";
    });
    $$(".dock-pane").forEach((p) => p.classList.toggle("hidden", p.id !== "dock-" + target));
  };
});

let allLogs = [];
let logPaused = false;
$("#lvl").onchange = renderLogs;
$("#logSearch").oninput = renderLogs;
$("#logPause").onclick = () => {
  logPaused = !logPaused;
  $("#logPause").setAttribute("aria-pressed", String(logPaused));
  $("#logPause").textContent = logPaused ? "RESUME SCROLL" : "PAUSE SCROLL";
  $("#logPause").classList.toggle("border-[#f2a516]", logPaused);
};

function appendLogs(rows) {
  if (!Array.isArray(rows) || !rows.length) return;
  rows.forEach((e) => {
    if (!allLogs.length || e.ts > allLogs[allLogs.length - 1].ts) allLogs.push(e);
  });
  if (allLogs.length > 400) allLogs = allLogs.slice(-400);
  renderLogs();
}

function renderLogs() {
  const lvl = $("#lvl").value;
  const q = $("#logSearch").value.trim().toLowerCase();
  const box = $("#log");
  const rows = allLogs.filter((e) => {
    if (lvl === "warn" && e.level === "info") return false;
    if (lvl === "error" && e.level !== "error") return false;
    if (!q) return true;
    const msg = typeof e.data === "string" ? e.data : e.kind + " " + JSON.stringify(e.data);
    return msg.toLowerCase().includes(q) || (e.level || "").toLowerCase().includes(q);
  });
  box.innerHTML = rows
    .map((e) => {
      const msg = typeof e.data === "string" ? e.data : e.kind + " " + JSON.stringify(e.data);
      const col = e.level === "error" ? "text-[#ef4444]" : e.level === "warn" ? "text-[#f2a516]" : "text-[#d7dde6]";
      return `<div class="flex gap-2"><span class="shrink-0 text-[#566070]">${tm(e.ts)}</span><span class="${col}">${e.level === "info" ? "" : `[${e.level.toUpperCase()}] `}${esc(msg)}</span></div>`;
    })
    .join("");
  if (!logPaused) box.scrollTop = box.scrollHeight;
}

/* ---------------- chip helper & main render */
function setChip(el, tone, txt) {
  const dot = el.querySelector("span:first-child");
  const label = el.querySelector("span:last-child");
  if (label) label.textContent = txt;
  if (dot) {
    dot.className =
      "h-2 w-2 rounded-full " +
      (tone === "ok"
        ? "bg-[#2fc76b]"
        : tone === "bad"
        ? "bg-[#ef4444]"
        : tone === "warn"
        ? "bg-[#f2a516]"
        : "bg-[#566070]");
  }
}

const STATUS_CLS = {
  seen: "text-[#7d8796] border-[#2e3746]",
  target: "text-[#f2a516] border-[#6a4d10]",
  picked: "text-[#3b9cf5] border-[#1d4570]",
  delivered: "text-[#22c3c9] border-[#155a5d]",
  verified: "text-[#2fc76b] border-[#1a5c35]",
  failed: "text-[#ef4444] border-[#6b2020]",
};

function render() {
  const s = S;
  const m = s.mission;
  const linkOk = Date.now() - lastOk < 2500;
  setChip($("#cLink"), linkOk ? "ok" : "bad", `${transportMode}${lastRttMs != null ? " " + lastRttMs + "ms" : ""}`);
  setChip($("#cArd"), s.comms_ok ? "ok" : "bad", s.simulated ? "SIM" : "ARDUINO");
  const b = s.battery_pct;
  setChip($("#cBat"), b == null ? "" : b < 15 ? "bad" : b < 35 ? "warn" : "ok", "BAT " + fx(b, 0, "%"));

  $("#estop").classList.toggle("estop-latched", s.estop);
  $("#banner").classList.toggle("hidden", !s.estop);
  $("#banner").classList.toggle("flex", !!s.estop);
  $("#banner").classList.toggle("bg-[#3a1010]", !!s.estop);
  $("#banner").classList.toggle("border-b", !!s.estop);
  $("#banner").classList.toggle("border-[#6b1d1d]", !!s.estop);
  $("#banWhy").textContent = s.estop_reason || "";

  $$("#modeSeg button").forEach((x) => {
    const on = x.dataset.m === s.mode;
    x.setAttribute("aria-pressed", String(on));
    x.className = on
      ? "cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold tracking-[0.04em] text-[#14100a]"
      : "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-bold tracking-[0.04em] text-[#8a95a5] hover:text-white";
  });

  // Mission
  $("#mState").textContent = m.state.replace("_", " ");
  $("#mState").className =
    "font-mono text-xl font-bold tracking-[0.06em] " +
    (m.state === "FAILED" ? "text-[#ef4444]" : m.state === "COMPLETE" ? "text-[#2fc76b]" : "text-[#f2a516]");
  $("#mDetail").textContent = (m.phase ? `[${m.phase}] ` : "") + (m.detail || "—");
  const order = ["IDLE", "SEARCH", "DETECT", "TRACK", "APPROACH", "ALIGN", "PICK", "TRANSPORT", "DROP", "VERIFY", "COMPLETE"];
  const ci = order.indexOf(m.state);
  $("#pipe").innerHTML =
    order
      .map((x, i) => {
        const cls =
          i === ci
            ? "bg-[#f2a516] border-[#f2a516] text-[#14100a] font-bold"
            : ci > 0 && i < ci
            ? "border-[#2e3746] text-[#9aa3b2]"
            : "border-[#232a36] text-[#566070]";
        return `<span class="rounded border px-2 py-1 font-mono text-xs ${cls}">${x}</span>`;
      })
      .join("") +
    (["PAUSED", "FAILED", "RETURN_HOME"].includes(m.state)
      ? `<span class="rounded border border-[#f2a516] bg-[#f2a516] px-2 py-1 font-mono text-xs font-bold text-[#14100a]">${m.state.replace("_", " ")}</span>`
      : "");
  const tot = m.total || Math.max(m.done.length + m.failed.length, 1);
  $("#mProg").style.width = (m.progress_pct != null ? m.progress_pct : ((m.done.length + m.failed.length) / tot) * 100) + "%";
  $("#mDone").textContent = "delivered " + (m.done.join(", ") || "—");
  $("#mFail").textContent = "failed " + (m.failed.join(", ") || "—");
  $("#mTgt").textContent = "target " + (m.target ?? "—") + (m.target != null && m.target_track ? ` #${m.target_track}` : "");
  $("#elapsed").textContent = m.running ? `${m.elapsed_s | 0}s · ${m.steps} steps` : "";

  // Telemetry
  $("#sDist").textContent = fx(s.dist_cm, 0, " cm");
  $("#sDist").className = "text-right font-mono " + (s.dist_cm != null && s.dist_cm < 12 ? "text-[#ef4444] font-bold" : "");
  $("#sBat").textContent = b == null ? "—" : `${b.toFixed(0)}% · ${fx(s.battery_v, 2, " V")}`;
  $("#batBar").style.width = (b || 0) + "%";
  $("#batBar").className = "block h-full transition-all " + (b < 15 ? "bg-[#ef4444]" : b < 35 ? "bg-[#f2a516]" : "bg-[#2fc76b]");
  $("#sHead").textContent = fx(s.map.pose.heading, 0, "°");
  $("#sHold").textContent = s.holding == null ? "empty" : "vial " + (s.holding < 0 ? "?" : s.holding);
  $("#sMove").textContent = s.moving ? "MOVING" : "STOPPED";
  $("#sVis").textContent = `${s.vision.detector} · ${fx(s.vision.fps, 1)} fps`;
  $("#sArm").textContent = s.arm_ok ? Object.values(s.arm).map((a) => a.toFixed(0)).join("/") : "DISABLED";
  const [r, g2, bb] = s.light_rgb || [0, 0, 0];
  $("#lightDot").style.background = `rgb(${r * 255},${g2 * 255},${bb * 255})`;
  $("#cLight").querySelector("span:last-child").textContent = (s.light || "OFF").toUpperCase();
  $("#simTag").textContent = s.simulated ? "SIMULATION" : "HARDWARE";
  $("#fps").textContent = `${fx(s.vision.fps, 1)} fps · ${s.vision.detector}`;
  const oodN = s.vision.ood_count || 0;
  $("#oodPill").classList.toggle("hidden", oodN === 0);
  $("#oodPill").textContent = `OOD ×${oodN}`;
  $("#camov").textContent = `${s.mode.toUpperCase()} · ${m.state}` + (s.dist_cm != null ? ` · US ${s.dist_cm.toFixed(0)} cm` : "");

  // Workbench & camera switchers
  if (s.workbench) {
    const wb = s.workbench;
    const camName = wb.active_camera || "front";
    setChip($("#cCam"), "ok", "CAM " + camName.toUpperCase());
    $("#camFront").className =
      camName === "front"
        ? "cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold text-[#14100a]"
        : "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-semibold text-[#8a95a5] hover:text-white";
    $("#camWrist").className =
      camName === "wrist"
        ? "cursor-pointer rounded border border-[#f2a516] bg-[#f2a516] px-3 py-2 font-sans text-xs font-bold text-[#14100a]"
        : "cursor-pointer rounded border border-[#2e3746] bg-[#171c25] px-3 py-2 font-sans text-xs font-semibold text-[#8a95a5] hover:text-white";
    $("#wbToggle").classList.toggle("border-[#f2a516]", !!wb.overlay);
    $("#wbToggle").classList.toggle("text-[#f2a516]", !!wb.overlay);
    const lbl = wb.locked
      ? `LOCKED ${wb.reproj_rmse ?? ""}px${wb.target_id != null ? " · #" + wb.target_id : ""}`
      : wb.overlay
      ? `SEARCHING${wb.target_id != null ? " · #" + wb.target_id : ""}`
      : "WB OFF";
    setChip($("#wbBadge"), wb.locked ? "ok" : wb.overlay ? "warn" : "", lbl);
  }

  // Sliders
  if (!$("#sl_base") && s.config) buildSliders(s.config.arm_limits);
  JOINTS.forEach((j) => {
    const el = $("#sl_" + j);
    if (el && dragging !== j && s.arm[j] != null) {
      el.value = s.arm[j];
      $("#so_" + j).textContent = s.arm[j].toFixed(0) + "°";
    }
  });
  const manual = s.mode === "manual" && !s.estop;
  $$("[data-pose],[data-arm],#scan").forEach((x) => (x.disabled = !manual));
  $$("#sliders input").forEach((x) => (x.disabled = !manual));

  // Object registry
  const reg = s.registry || [];
  $("#objCount").textContent = reg.length;
  $("#objs").innerHTML =
    reg
      .map(
        (o) => `<tr class="border-b border-[#1b212b]">
          <td class="px-2.5 py-1">${o.track_id != null ? "#" + o.track_id : "—"}</td>
          <td class="px-2.5 py-1">${esc(o.kind)}</td>
          <td class="px-2.5 py-1 font-bold text-white">${o.number ?? "?"}</td>
          <td class="px-2.5 py-1">${fx(o.world_x, 0)}</td>
          <td class="px-2.5 py-1">${fx(o.world_y, 0)}</td>
          <td class="px-2.5 py-1 text-[#f2a516]">${o.target ? "●" : ""}</td>
          <td class="px-2.5 py-1">${fx(o.confidence, 2)}</td>
          <td class="px-2.5 py-1">${fx(o.age_s, 1, " s")}</td>
          <td class="px-2.5 py-1"><span class="inline-block rounded border px-1.5 py-0.5 text-[10px] font-bold ${STATUS_CLS[o.status] || "text-[#7d8796] border-[#2e3746]"}">${esc((o.status || "").toUpperCase())}</span></td>
        </tr>`
      )
      .join("") || '<tr><td colspan="9" class="px-2.5 py-3 text-center text-[#7d8796]">nothing detected yet</td></tr>';

  // Voice
  $("#vEng").textContent = `STT ${s.voice.stt || "—"} · TTS ${s.voice.tts}`;
  const vl = $("#vLog");
  const atB = vl.scrollTop + vl.clientHeight >= vl.scrollHeight - 4;
  vl.innerHTML =
    `<div class="text-[#7d8796]">${esc(s.voice.status)}</div>` +
    (s.voice.history || [])
      .map((h) => {
        const c = h.dir === "in" ? "text-[#22c3c9]" : h.dir === "out" ? "text-[#2fc76b]" : "text-[#a27cf6]";
        const tag = h.dir === "in" ? "[IN]" : h.dir === "out" ? "[OUT]" : "[SYS]";
        return `<div class="flex gap-2"><span class="text-[#566070]">${tm(h.t)}</span><span class="${c}">${tag} ${esc(h.text)}</span></div>`;
      })
      .join("");
  if (atB) vl.scrollTop = vl.scrollHeight;

  // Planner
  $("#aiBackend").textContent = s.planner.backend;
  $("#aiLog").innerHTML =
    (s.planner.log || [])
      .slice()
      .reverse()
      .map(
        (e) => `<div class="my-1.5 border-l-2 border-[#2e3746] pl-2.5">
          <div><span class="text-[#566070]">${tm(e.t)}</span> <b class="text-white">${esc(e.input)}</b></div>
          <div class="text-[#8a95a5]">${esc(e.say)}</div>
          ${(e.plan || [])
            .map((p, i) => {
              const res = (e.results || [])[i];
              return `<div><span class="text-[#f2a516]">&gt; ${esc(p.action)}</span> ${esc(JSON.stringify(p.args))} ${res ? `<span class="${res.ok ? "text-[#2fc76b]" : "text-[#ef4444]"}">${res.ok ? "OK" : "ERR: " + esc(res.reason)}</span>` : ""}</div>`;
            })
            .join("")}
          ${(e.rejected || []).map((r) => `<div class="text-[#ef4444]">ERR rejected: ${esc(r.reason)}</div>`).join("")}
          <div class="text-[10.5px] text-[#566070]">${esc(e.source)}</div>
        </div>`
      )
      .join("") || '<div class="text-[#8a95a5]">No plans yet.</div>';

  drawMap();
  drawWorkbenchMap();
  drawRadar();
  drawClick();

  if (!selStage && !calibMode && s.click) {
    const p = s.click.pick;
    const q = s.click.place;
    const parts = [];
    if (p) parts.push("target: " + (p.kind === "bottle" ? "vial " + (p.number ?? "?") : "object") + (p.lost ? " (searching)" : ""));
    if (q) parts.push("place: " + (q.kind === "slot" ? "slot " + (q.number ?? "?") : "floor " + q.world.join(", ")));
    if (parts.length) $("#clickMsg").textContent = parts.join(" · ") + (s.mission.running ? "" : " -> GO");
  }
}

/* ---------------- SSE primary + polling fallback */
async function pollOnce() {
  const s = await api("/api/state");
  if (s && s.mode) {
    S = s;
    lastOk = Date.now();
    render();
  }
  const ev = await api("/api/logs?n=200");
  if (Array.isArray(ev)) appendLogs(ev.reverse());
  if (transportMode === "POLL") {
    clearTimeout(pollTimer);
    pollTimer = setTimeout(pollOnce, S && S.mission && S.mission.running ? 350 : 600);
  }
}

function connectEvents() {
  if (!TOKEN) return;
  if (sse) {
    sse.close();
    sse = null;
  }
  if (typeof EventSource === "undefined") {
    transportMode = "POLL";
    pollOnce();
    return;
  }
  sse = new EventSource("/api/events?t=" + encodeURIComponent(TOKEN));
  sse.addEventListener("state", (ev) => {
    transportMode = "SSE";
    lastOk = Date.now();
    S = JSON.parse(ev.data);
    render();
  });
  sse.addEventListener("logs", (ev) => {
    appendLogs(JSON.parse(ev.data));
  });
  sse.onerror = () => {
    transportMode = "POLL";
    if (S) setChip($("#cLink"), "bad", "POLL");
    clearTimeout(pollTimer);
    pollTimer = setTimeout(pollOnce, 600);
  };
}

if (!TOKEN) gate(true);
else {
  startCam();
  connectEvents();
  fetchWorkbenchMap();
  api("/api/logs?n=200").then((ev) => Array.isArray(ev) && appendLogs(ev.reverse()));
}
