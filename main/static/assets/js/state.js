const qs = new URLSearchParams(location.search);
let initToken = qs.get("t") || sessionStorage.getItem("fef4sd_tok") || "";
if (qs.get("t")) {
  sessionStorage.setItem("fef4sd_tok", initToken);
  history.replaceState(null, "", location.pathname);
}

const mapLayers = {
  floor: { slots: true, pink: true, blue: true, red: true, green: true, grey: true, ids: true, rays: true },
  wb: { pink: true, blue: true, red: true, green: true, grey: true, ids: true, rays: true },
};
try {
  const savedLayers = JSON.parse(localStorage.getItem("fef4sd_map_layers") || "null");
  if (savedLayers && typeof savedLayers === "object") {
    if (savedLayers.floor) Object.assign(mapLayers.floor, savedLayers.floor);
    if (savedLayers.wb) Object.assign(mapLayers.wb, savedLayers.wb);
  }
} catch {}

/** Shared mutable application state across ES modules. */
export const state = {
  S: null,
  lastOk: 0,
  transportMode: "POLL",
  lastRttMs: null,
  token: initToken,
  wbMapData: null,
  activeMapTab: "floor",
  floorWbOn: true,
  hoveredWbId: null,
  floorCam: { zoom: 1, panX: 0, panY: 0 },
  wbCam: { zoom: 1, panX: 0, panY: 0 },
  floorLastSpan: 120,
  wbLastDragDist: 0,
  mapLayers,
  calibMode: false,
  calibPts: [],
  selStage: null,
  draggingJoint: null,
};

export const $ = (s) => document.querySelector(s);
export const $$ = (s) => [...document.querySelectorAll(s)];

export const esc = (t) =>
  String(t ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
export const tm = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });
export const fx = (v, d = 0, u = "") => (v == null ? "—" : (+v).toFixed(d) + u);

export const WB_COLORS = {
  pink: "#c400b8",   // inner arc 1-11 (magenta)
  blue: "#4e97d1",   // outer arc 21-31 (cerulean blue)
  red: "#e02424",    // special markers 105, 109, 206, 208
  green: "#6fa838",  // cartesian drop grid (74 nodes)
  grey: "#7f858a",   // cartesian intersections (23 nodes)
};

export const WB_GROUP_NAMES = {
  pink: "pink inner",
  blue: "blue outer",
  red: "red collar",
  green: "green grid",
  grey: "grey grid",
};

// Radial rays matching workbench-format.png: [pinkInnerId, solidOuterGridId, dashedFarGridId]
export const WB_RAYS = [
  [1, 110, 213],
  [2, 210, 413],
  [3, 209, null],
  [4, 309, 611],
  [5, 308, 609],
  [6, null, null],
  [7, 306, 605],
  [8, 305, 603],
  [9, 205, null],
  [10, 204, 401],
  [11, 104, 201],
];

export const STATUS_CLS = {
  seen: "text-[#7d8796] border-[#2e3746]",
  target: "text-[#f2a516] border-[#6a4d10]",
  picked: "text-[#3b9cf5] border-[#1d4570]",
  delivered: "text-[#22c3c9] border-[#155a5d]",
  verified: "text-[#2fc76b] border-[#1a5c35]",
  failed: "text-[#ef4444] border-[#6b2020]",
};

export function wbGroup(n) {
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

export function wbGroupForId(id) {
  const num = Number(id);
  if (state.wbMapData && Array.isArray(state.wbMapData.nodes)) {
    const found = state.wbMapData.nodes.find((n) => Number(n.id) === num);
    if (found) return wbGroup(found);
  }
  if (num >= 1 && num <= 11) return "pink";
  if (num >= 21 && num <= 31) return "blue";
  if (num === 105 || num === 109 || num === 206 || num === 208) return "red";
  return "green";
}

export function wbColorForId(id) {
  return WB_COLORS[wbGroupForId(id)] || WB_COLORS.green;
}

export function toast(msg, kind = "info") {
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

export function setChip(el, tone, txt) {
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
