import { state, $, toast, wbColorForId } from "./state.js";
import { api, act, gate } from "./api.js";

export function startCam() {
  if (!state.token) return;
  const i = $("#cam");
  i.onload = () => {
    $("#nf").classList.add("hidden");
  };
  i.onerror = () => {
    $("#nf").classList.remove("hidden");
    $("#nf").textContent = "no video stream";
    setTimeout(startCam, 3000);
  };
  i.src = "/video.mjpg?fps=15&t=" + encodeURIComponent(state.token) + "&_=" + Date.now();
}

export function camRect() {
  const box = $("#camBox").getBoundingClientRect();
  const s = state.S;
  const [fw, fh] = s && s.click && s.click.frame && s.click.frame[0] ? s.click.frame : [640, 480];
  const sc = Math.min(box.width / fw, box.height / fh);
  return { x: box.left + (box.width - fw * sc) / 2, y: box.top + (box.height - fh * sc) / 2, s: sc, fw, fh };
}

export function setTargetSpot(tid) {
  act("/api/workbench", { target_id: tid }).then((r) => {
    if (r && r.ok) toast(tid == null ? "Drop target cleared" : `Drop bullseye -> #${tid}`, "ok");
  });
}

export function renderQuickDropSpots() {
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

export function stopCalib() {
  state.calibMode = false;
  state.calibPts = [];
  $("#calibBar").classList.add("hidden");
  $("#calibBar").classList.remove("flex");
  $("#camBox").classList.remove("cam-selecting", "cam-selecting-place");
  drawClick();
}

export function setSel(stage) {
  if (state.calibMode) stopCalib();
  state.selStage = stage;
  const c = $("#camBox");
  c.classList.toggle("cam-selecting", !!stage);
  c.classList.toggle("cam-selecting-place", stage === "place");
  $("#selPick").classList.toggle("border-[#f2a516]", stage === "pick");
  $("#selPlace").classList.toggle("border-[#22c3c9]", stage === "place");
  if (stage) {
    $("#clickMsg").textContent = stage === "pick" ? "Click the object to pick up…" : "Click a green dot on the plate's front row…";
  }
}

export function drawClick() {
  const c = $("#camOv");
  if (!c) return;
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

  state.calibPts.forEach((pt, idx) => {
    const px = ox + pt[0] * s;
    const py = oy + pt[1] * s;
    g.fillStyle = "#22c3c9";
    g.beginPath();
    g.arc(px, py, 6 * k, 0, 7);
    g.fill();
    g.font = `bold ${11 * k}px ui-monospace,monospace`;
    g.fillText(`P${idx + 1}`, px + 8 * k, py - 6 * k);
  });

  const ck = state.S && state.S.click;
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
  if (q && q.kind === "floor" && q.pixel && !(state.S.mission && state.S.mission.running)) {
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

export function initCamera() {
  $("#snapBtn").onclick = () => {
    if (!state.token) return gate(true);
    const a = document.createElement("a");
    a.href = "/api/snapshot.jpg?download=1&t=" + encodeURIComponent(state.token) + "&_=" + Date.now();
    a.download = "fef4sd-snapshot.jpg";
    a.click();
  };

  $("#camFront").onclick = () => act("/api/workbench", { camera: "front" });
  $("#camWrist").onclick = () => act("/api/workbench", { camera: "wrist" });
  $("#wbToggle").onclick = () => act("/api/workbench", { overlay: !(state.S && state.S.workbench && state.S.workbench.overlay) });
  $("#wbLock").onclick = () =>
    act("/api/workbench", { lock: true }).then((r) => {
      if (r && r.ok && r.workbench) {
        toast(`Workbench: ${r.workbench.locked ? "LOCKED" : "DRAFT"} (${r.workbench.inliers} inliers)`, r.workbench.locked ? "ok" : "warn");
      }
    });

  $("#wbTargetSet").onclick = () => {
    const val = parseInt($("#wbTargetIn").value, 10);
    if (!Number.isFinite(val)) return toast("Enter a valid node ID", "warn");
    setTargetSpot(val);
  };
  $("#wbTargetClr").onclick = () => {
    $("#wbTargetIn").value = "";
    setTargetSpot(null);
  };
  renderQuickDropSpots();

  $("#wbCalibBtn").onclick = () => {
    if (state.calibMode) return stopCalib();
    state.selStage = null;
    state.calibMode = true;
    state.calibPts = [];
    $("#calibBar").classList.remove("hidden");
    $("#calibBar").classList.add("flex");
    $("#camBox").classList.add("cam-selecting", "cam-selecting-place");
    $("#calibStatus").textContent = "Click point 1/4 on the camera feed…";
  };
  $("#calibCancel").onclick = stopCalib;

  $("#selPick").onclick = () => setSel(state.selStage === "pick" ? null : "pick");
  $("#selPlace").onclick = () => setSel(state.selStage === "place" ? null : "place");
  $("#camBox").addEventListener("click", (e) => {
    const r = camRect();
    const x = (e.clientX - r.x) / r.s;
    const y = (e.clientY - r.y) / r.s;
    if (x < 0 || y < 0 || x > r.fw || y > r.fh) return;

    if (state.calibMode) {
      state.calibPts.push([Math.round(x), Math.round(y)]);
      drawClick();
      if (state.calibPts.length < 4) {
        $("#calibStatus").textContent = `Click point ${state.calibPts.length + 1}/4 on the camera feed…`;
        return;
      }
      const ids = ($("#calibIds").value.match(/\d+/g) || []).map(Number);
      if (ids.length < 4) {
        toast("Need 4 node IDs separated by commas", "warn");
        stopCalib();
        return;
      }
      const anchors = state.calibPts.map((pt, idx) => [ids[idx], pt[0], pt[1]]);
      stopCalib();
      act("/api/workbench", { anchors, overlay: true }).then((res) => {
        if (res && res.ok) toast(`Workbench calibrated from ${ids.slice(0, 4).join(", ")}`, "ok");
      });
      return;
    }

    if (!state.selStage) return;
    const stage = state.selStage;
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
}
