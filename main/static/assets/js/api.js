import { state, $, toast, setChip } from "./state.js";

let sse = null;
let pollTimer = null;

export function gate(on, errMsg = "") {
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

export async function api(path, body) {
  const t0 = performance.now();
  try {
    const r = await fetch(path, {
      method: body === undefined ? "GET" : "POST",
      headers: { "X-Token": state.token, "Content-Type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    if (r.status === 401) {
      gate(true, state.token ? "Invalid access code — verify terminal token and try again." : "");
      return { ok: false, reason: "access code required" };
    }
    state.lastRttMs = Math.round(performance.now() - t0);
    return await r.json();
  } catch {
    return { ok: false, reason: "network error" };
  }
}

export const act = (p, b) =>
  api(p, b).then((r) => {
    if (r && r.ok === false && r.reason) toast(r.reason, "warn");
    return r;
  });

export function initAuthGate(onAuthReady) {
  $("#gateBtn").onclick = () => {
    state.token = $("#gateCode").value.trim();
    if (!state.token) return gate(true, "Enter an access code to continue.");
    sessionStorage.setItem("fef4sd_tok", state.token);
    gate(false);
    if (onAuthReady) onAuthReady();
  };
  $("#gateCode").onkeydown = (e) => {
    if (e.key === "Enter") $("#gateBtn").click();
  };
}

export async function fetchWorkbenchMap(onLoaded) {
  if (!state.token) return;
  const r = await api("/api/workbench/map");
  if (r && r.ok) {
    state.wbMapData = r;
    $("#tabMapWb").textContent = `WORKBENCH (${(r.nodes || []).length})`;
    if (onLoaded) onLoaded(r);
  }
}

export async function pollOnce({ onState, onLogs }) {
  const s = await api("/api/state");
  if (s && s.mode) {
    state.S = s;
    state.lastOk = Date.now();
    if (onState) onState();
  }
  const ev = await api("/api/logs?n=200");
  if (Array.isArray(ev) && onLogs) onLogs(ev.reverse());
  if (state.transportMode === "POLL") {
    clearTimeout(pollTimer);
    pollTimer = setTimeout(
      () => pollOnce({ onState, onLogs }),
      state.S && state.S.mission && state.S.mission.running ? 350 : 600
    );
  }
}

export function connectEvents({ onState, onLogs }) {
  if (!state.token) return;
  if (sse) {
    sse.close();
    sse = null;
  }
  if (typeof EventSource === "undefined") {
    state.transportMode = "POLL";
    pollOnce({ onState, onLogs });
    return;
  }
  sse = new EventSource("/api/events?t=" + encodeURIComponent(state.token));
  sse.addEventListener("state", (ev) => {
    state.transportMode = "SSE";
    state.lastOk = Date.now();
    state.S = JSON.parse(ev.data);
    if (onState) onState();
  });
  sse.addEventListener("logs", (ev) => {
    if (onLogs) onLogs(JSON.parse(ev.data));
  });
  sse.onerror = () => {
    state.transportMode = "POLL";
    if (state.S) setChip($("#cLink"), "bad", "POLL");
    clearTimeout(pollTimer);
    pollTimer = setTimeout(() => pollOnce({ onState, onLogs }), 600);
  };
}
