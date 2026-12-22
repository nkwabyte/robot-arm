"use strict";
import { state, $, $$, esc, tm, fx, setChip, STATUS_CLS } from "./js/state.js";
import { api, gate, initAuthGate, connectEvents, fetchWorkbenchMap } from "./js/api.js";
import { startCam, drawClick, renderQuickDropSpots, initCamera } from "./js/camera.js";
import { drawMap, drawWorkbenchMap, initMaps } from "./js/map.js";
import { JOINTS, buildSliders, renderQuickTargetPills, drawRadar, initControls } from "./js/controls.js";
import { appendLogs, initDock, initSplitters, initResizeObservers } from "./js/layout.js";

function render() {
  const s = state.S;
  if (!s) return;
  const m = s.mission;
  const linkOk = Date.now() - state.lastOk < 2500;
  setChip($("#cLink"), linkOk ? "ok" : "bad", `${state.transportMode}${state.lastRttMs != null ? " " + state.lastRttMs + "ms" : ""}`);
  setChip($("#cArd"), s.comms_ok ? "ok" : "bad", s.simulated ? "SIM" : "ARDUINO");
  const b = s.battery_pct;
  const supply = s.power_mode === "supply";
  if (supply) setChip($("#cBat"), s.battery_v == null ? "" : s.supply_ok ? "ok" : "bad", "PWR " + fx(s.battery_v, 1, " V"));
  else setChip($("#cBat"), b == null ? "" : b < 15 ? "bad" : b < 35 ? "warn" : "ok", "BAT " + fx(b, 0, "%"));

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
  const edge = s.edge && (s.edge.front || s.edge.rear) ? ` · EDGE ${s.edge.front ? "front" : "rear"}` : "";
  $("#sBat").textContent = supply ? `${fx(s.battery_v, 1, " V")} supply${edge}`
    : (b == null ? "—" : `${b.toFixed(0)}% · ${fx(s.battery_v, 2, " V")}`);
  $("#batBar").style.width = (supply ? (s.battery_v != null && s.supply_ok ? 100 : 0) : (b || 0)) + "%";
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
    if (el && state.draggingJoint !== j && s.arm[j] != null) {
      el.value = s.arm[j];
      $("#so_" + j).textContent = s.arm[j].toFixed(0) + "°";
    }
  });
  const manual = s.mode === "manual" && !s.estop;
  $$("[data-pose],[data-arm],#scan,#forgetVials").forEach((x) => (x.disabled = !manual));
  $$("#sliders input").forEach((x) => (x.disabled = !manual));

  // Object registry & simulation-only floor-map overlay switches
  $$('[data-map-layer="floor"]').forEach((el) => el.classList.toggle("hidden", !s.simulated));
  const wbFloorBtn = $("#floorWbToggle");
  if (wbFloorBtn) wbFloorBtn.classList.toggle("hidden", !s.simulated);
  const reg = (s.registry || []).filter((o) => s.simulated || o.kind !== "slot");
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

  if (!state.selStage && !state.calibMode && s.click) {
    const p = s.click.pick;
    const q = s.click.place;
    const parts = [];
    parts.push(p ? "Pick: " + (p.kind === "bottle" ? "vial " + (p.number ?? "(number not read yet)") : "object") : "Pick: click a vial");
    parts.push(q ? "Place: plate front row" + (q.estimated ? " (spot chosen when close)" : "") : "Place: click the plate (or none = set it back down here)");
    $("#clickMsg").textContent = parts.join(" · ") + (p && !s.mission.running ? " -> GO" : "");
  }
}

function loadWbMap() {
  fetchWorkbenchMap(() => {
    renderQuickTargetPills();
    renderQuickDropSpots();
    drawMap();
    drawWorkbenchMap();
  });
}

function boot() {
  startCam();
  connectEvents({ onState: render, onLogs: appendLogs });
  loadWbMap();
  api("/api/logs?n=200").then((ev) => Array.isArray(ev) && appendLogs(ev.reverse()));
}

initAuthGate(boot);
initCamera();
initControls();
initDock();
initMaps({ onNeedWbData: loadWbMap });
initSplitters();
initResizeObservers(() => {
  if (state.activeMapTab === "floor") drawMap();
  else drawWorkbenchMap();
  drawClick();
});

if (!state.token) gate(true);
else boot();
