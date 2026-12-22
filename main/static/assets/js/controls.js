import { state, $, $$, toast, wbColorForId } from "./state.js";
import { api, act } from "./api.js";

export const JOINTS = ["base", "shoulder", "elbow", "gripper"];

let slTimer = null;

export function buildSliders(lim) {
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
      state.draggingJoint = j;
      $("#so_" + j).textContent = el.value + "°";
      clearTimeout(slTimer);
      slTimer = setTimeout(() => act("/api/servo", { joint: j, angle: +el.value }), 120);
    };
    el.onchange = () => {
      setTimeout(() => (state.draggingJoint = null), 800);
    };
  });
}

export function renderQuickTargetPills() {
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

export function drawRadar() {
  const c = $("#radar");
  if (!c) return;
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
  if (!state.S) return;
  (state.S.radar || []).forEach(([ang, d], i, arr) => {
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

function initJoystick() {
  const J = { x: 0, y: 0, on: false, timer: null };
  const c = $("#joy");
  if (!c) return;
  const g = c.getContext("2d");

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

  function size() {
    const k = devicePixelRatio || 1;
    c.width = c.clientWidth * k;
    c.height = c.clientWidth * k;
    c.style.height = c.clientWidth + "px";
    draw();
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
    if (J.on) api("/api/joystick", { x: J.x, y: J.y }).then(driveRefused);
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
}

// Held drive controls repeat every ~220 ms: show why a pulse was refused (vial keep-out, table edge, AUTO mode...),
// once per reason every 2 s, instead of the robot silently not moving. "busy" is only an overlapping repeat.
let lastRefusal = { reason: "", t: 0 };
function driveRefused(r) {
  if (!r || r.ok !== false || !r.reason || r.reason === "busy") return;
  const now = performance.now();
  if (r.reason === lastRefusal.reason && now - lastRefusal.t < 2000) return;
  lastRefusal = { reason: r.reason, t: now };
  toast(r.reason, "warn");
}

function initWasd() {
  let wasdOn = false;
  let wasdTimer = null;
  const keysDown = new Set();
  const KEY_MAP = {
    KeyW: "forward", ArrowUp: "forward",
    KeyS: "back", ArrowDown: "back",
    KeyA: "left", ArrowLeft: "left",
    KeyD: "right", ArrowRight: "right",
  };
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
    if (first && state.S && state.S.mode === "manual" && !state.S.estop) {
      api("/api/manual", { cmd: first }).then(driveRefused);
    }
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
}

export function initControls() {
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
  $("#forgetVials").onclick = () => {
    if (!confirm("Forget the vials the front camera cannot see now?\n\nOnly do this if you can see those vials are clear of the robot. Vials in view still block.")) return;
    act("/api/vials/forget", {}).then((r) => r && r.ok && toast(r.reason, "ok"));
  };
  $("#setHome").onclick = () => act("/api/home/set", {}).then((r) => r && r.ok && toast("Home origin updated", "ok"));

  renderQuickTargetPills();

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

  initJoystick();
  initWasd();
}
