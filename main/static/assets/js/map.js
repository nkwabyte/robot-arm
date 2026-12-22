import { state, $, $$, WB_COLORS, WB_GROUP_NAMES, WB_RAYS, wbGroup } from "./state.js";
import { setTargetSpot } from "./camera.js";

function drawWbRays(g, byId, toPx, cx0, cy0, k) {
  WB_RAYS.forEach(([pinkId, solidId, dashedId]) => {
    const pNode = byId.get(pinkId);
    if (!pNode) return;
    const pPt = toPx(pNode);

    if (pinkId !== 6) {
      g.strokeStyle = "#7b8ea8";
      g.lineWidth = 1.15 * k;
      g.setLineDash([4 * k, 3.5 * k]);
      g.beginPath();
      g.moveTo(cx0, cy0);
      g.lineTo(pPt.x, pPt.y);
      g.stroke();
    }

    const sNode = solidId != null ? byId.get(solidId) : null;
    if (sNode) {
      const sPt = toPx(sNode);
      g.strokeStyle = "#4b5d76";
      g.lineWidth = 1.15 * k;
      g.setLineDash([]);
      g.beginPath();
      g.moveTo(pPt.x, pPt.y);
      g.lineTo(sPt.x, sPt.y);
      g.stroke();

      const dNode = dashedId != null ? byId.get(dashedId) : null;
      if (dNode) {
        const dPt = toPx(dNode);
        g.strokeStyle = "#6b7f99";
        g.lineWidth = 1.1 * k;
        g.setLineDash([5 * k, 4 * k]);
        g.beginPath();
        g.moveTo(sPt.x, sPt.y);
        g.lineTo(dPt.x, dPt.y);
        g.stroke();
      }
    }
  });
  g.setLineDash([]);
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
  const wbMapData = state.wbMapData;
  const pad = 16 * k;
  const sx = (rectW - 2 * pad) / wbMapData.width;
  const sy = (rectH - 2 * pad) / wbMapData.height;
  const baseSc = Math.max(0.01, Math.min(sx, sy));
  const sc = baseSc * state.wbCam.zoom;
  const viewCx = wbMapData.width / 2 + state.wbCam.panX;
  const viewCy = wbMapData.height / 2 + state.wbCam.panY;
  const ox = rectW / 2 - viewCx * sc;
  const oy = rectH / 2 - viewCy * sc;
  return { sc, baseSc, ox, oy };
}

function wbNodeAtEvent(e) {
  const wbMapData = state.wbMapData;
  if (!wbMapData || !wbMapData.nodes) return null;
  const rect = $("#wbMap").getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return null;
  const tf = wbTransform(rect.width, rect.height, 1);
  const cx = (e.clientX - rect.left - tf.ox) / tf.sc;
  const cy = (e.clientY - rect.top - tf.oy) / tf.sc;

  let best = null;
  let bestD = Infinity;
  wbMapData.nodes.forEach((n) => {
    if (!state.mapLayers.wb[wbGroup(n)]) return;
    const d = Math.hypot(n.u - cx, n.v - cy);
    if (d < bestD) {
      bestD = d;
      best = n;
    }
  });
  return best && bestD * tf.sc <= 24 ? best : null;
}

export function syncZoomUi() {
  const btn = $("#mapZoomReset");
  if (!btn) return;
  const cam = state.activeMapTab === "workbench" ? state.wbCam : state.floorCam;
  btn.textContent = Math.round(cam.zoom * 100) + "%";
}

export function setMapTab(tab) {
  state.activeMapTab = tab;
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
  requestAnimationFrame(() => {
    if (isFloor) drawMap();
    else drawWorkbenchMap();
  });
}

export function drawWorkbenchMap() {
  const c = $("#wbMap");
  if (!c || state.activeMapTab !== "workbench" || c.clientWidth < 10 || c.clientHeight < 10) return;
  const k = syncCanvasSize(c);
  const W = c.width;
  const H = c.height;
  const g = c.getContext("2d");
  g.fillStyle = "#0a0d12";
  g.fillRect(0, 0, W, H);
  const wbMapData = state.wbMapData;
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

  g.fillStyle = "#0d121a";
  g.fillRect(ox, oy, mapW, mapH);
  g.strokeStyle = "#2b3545";
  g.lineWidth = 1.25 * k;
  g.strokeRect(ox, oy, mapW, mapH);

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

  const orig = grid.origin_px || [wbMapData.width / 2, 0];
  g.save();
  g.beginPath();
  g.rect(ox, oy, mapW, mapH);
  g.clip();
  if (state.mapLayers.wb.rays) {
    g.strokeStyle = "#485468";
    g.lineWidth = 1 * k;
    g.setLineDash([4 * k, 4 * k]);
    g.beginPath();
    g.moveTo(px(orig[0]), oy);
    g.lineTo(px(orig[0]), oy + mapH);
    g.stroke();
    g.setLineDash([]);
  }

  // Solid metal radiator core (Arc 1 of 4, tangent to 20 cm grid lines) + 3 outer guide arcs
  const cyl = wbMapData.cylinder || { center_px: [orig[0], 0], radius_px: 191.7 };
  const cx0 = px(cyl.center_px[0]);
  const cy0 = py(cyl.center_px[1]);
  const cylR = cyl.radius_px * sc;
  const solidR = Math.max(8 * k, (cyl.radius_px - 12.7) * sc);
  g.save();
  g.beginPath();
  g.arc(cx0, cy0, solidR, 0, Math.PI);
  g.closePath();
  g.fillStyle = "rgba(100, 116, 139, 0.14)";
  g.fill();
  g.clip();
  g.strokeStyle = "rgba(148, 163, 184, 0.10)";
  g.lineWidth = 1 * k;
  const wbHatchStep = 14 * k;
  for (let hx = -solidR * 2; hx <= solidR * 2; hx += wbHatchStep) {
    g.beginPath();
    g.moveTo(cx0 + hx, cy0);
    g.lineTo(cx0 + hx - solidR, cy0 + solidR);
    g.stroke();
  }
  g.restore();
  g.strokeStyle = "#8a95a5";
  g.lineWidth = 1.5 * k;
  g.beginPath();
  g.arc(cx0, cy0, solidR, 0, Math.PI);
  g.stroke();
  g.fillStyle = "#94a3b8";
  g.font = `${9.5 * Math.min(1.3, Math.sqrt(state.wbCam.zoom)) * k}px ui-monospace,monospace`;
  g.textAlign = "center";
  g.textBaseline = "middle";
  g.fillText("RADIATOR (SOLID)", cx0, cy0 + solidR * 0.44);
  g.textAlign = "left";
  g.textBaseline = "alphabetic";

  [4.3, 21.3, 35.8].forEach((dr) => {
    g.strokeStyle = "#435066";
    g.lineWidth = 1 * k;
    g.beginPath();
    g.arc(cx0, cy0, cylR + dr * sc, 0, Math.PI);
    g.stroke();
  });

  if (state.mapLayers.wb.rays) {
    const byId = new Map(wbMapData.nodes.map((n) => [Number(n.id), n]));
    drawWbRays(g, byId, (n) => ({ x: px(n.u), y: py(n.v) }), cx0, cy0, k);
  }
  g.restore();

  const tid = state.S && state.S.workbench ? state.S.workbench.target_id : null;
  const drawOrder = [...wbMapData.nodes].sort((a, b) => {
    const rank = { grey: 0, green: 1, blue: 2, red: 3, pink: 4 };
    return (rank[wbGroup(a)] ?? 0) - (rank[wbGroup(b)] ?? 0);
  });

  const zScale = Math.min(1.55, Math.sqrt(state.wbCam.zoom));
  const showWbIds = !!state.mapLayers.wb.ids;
  drawOrder.forEach((n) => {
    const grp = wbGroup(n);
    if (!state.mapLayers.wb[grp]) return;
    const col = WB_COLORS[grp] || WB_COLORS.grey;
    const x = px(n.u);
    const y = py(n.v);
    const isTarget = tid != null && Number(n.id) === Number(tid);
    const isHover = state.hoveredWbId != null && Number(n.id) === Number(state.hoveredWbId);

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
      if (showWbIds) {
        g.fillStyle = "#ffffff";
        g.font = `bold ${(grp === "pink" ? 8.5 : 7.5) * zScale * k}px ui-monospace,monospace`;
        g.textAlign = "center";
        g.textBaseline = "middle";
        g.fillText(String(n.id), x, y + 0.5 * k);
      }
    } else if (grp === "green" && showWbIds) {
      g.fillStyle = "#cfd6df";
      g.font = `${8 * Math.min(1.3, zScale) * k}px ui-monospace,monospace`;
      g.textAlign = "center";
      g.textBaseline = "top";
      g.fillText(String(n.id), x, y + r + 2 * k);
    } else if (grp === "grey" && showWbIds) {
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

export function drawMap() {
  if (state.activeMapTab !== "floor") return;
  const c = $("#map");
  if (!c || c.clientWidth < 10 || c.clientHeight < 10) return;
  const g = c.getContext("2d");
  const k = syncCanvasSize(c);
  const W = c.width;
  const H = c.height;
  g.fillStyle = "#0a0d12";
  g.fillRect(0, 0, W, H);
  if (!state.S) return;
  const M = state.S.map;
  const P = M.pose;
  const reg = state.S.registry || [];
  const pts = [[P.x, P.y], [0, 0]];
  reg.forEach((o) => {
    if (o.world_x != null) pts.push([o.world_x, o.world_y]);
  });
  let span = 120;
  pts.forEach((p) => {
    span = Math.max(span, Math.abs(p[0] - P.x) * 2.3, Math.abs(p[1] - P.y) * 2.3);
  });
  span = Math.min(span, 600);
  state.floorLastSpan = span;
  const baseSc = Math.min(W, H) / span;
  const sc = baseSc * state.floorCam.zoom;
  const viewX = P.x + state.floorCam.panX;
  const viewY = P.y + state.floorCam.panY;
  const cx = W / 2;
  const cy = H / 2;
  const X = (x) => cx + (x - viewX) * sc;
  const Y = (y) => cy - (y - viewY) * sc;

  g.strokeStyle = "#151a22";
  g.lineWidth = 1;
  const visHalfW = W / 2 / sc;
  const visHalfH = H / 2 / sc;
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

  const wbMapData = state.wbMapData;
  if (state.S.simulated && state.floorWbOn && wbMapData && wbMapData.nodes) {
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
      const wx0 = pxToWx(colXs[0]);
      const wx1 = pxToWx(colXs[colXs.length - 1]);
      const wy0 = pyToWy(rowYs[0]);
      const wy1 = pyToWy(rowYs[rowYs.length - 1]);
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

    const solidR = 20.0 * sc;
    g.save();
    g.beginPath();
    g.arc(X(0), Y(PLAT_Y), solidR, 0, Math.PI);
    g.closePath();
    g.fillStyle = "rgba(100, 116, 139, 0.22)";
    g.fill();
    g.clip();
    g.strokeStyle = "rgba(148, 163, 184, 0.14)";
    g.lineWidth = 1 * k;
    const flHatchStep = 14 * k;
    for (let hx = -solidR * 2; hx <= solidR * 2; hx += flHatchStep) {
      g.beginPath();
      g.moveTo(X(0) + hx, Y(PLAT_Y));
      g.lineTo(X(0) + hx - solidR, Y(PLAT_Y) + solidR);
      g.stroke();
    }
    g.restore();
    g.strokeStyle = "#7a899e";
    g.lineWidth = 1.5 * k;
    g.beginPath();
    g.arc(X(0), Y(PLAT_Y), solidR, 0, Math.PI);
    g.stroke();

    if (state.mapLayers.floor.rays && rowYs.length) {
      const wyBot = pyToWy(rowYs[rowYs.length - 1]);
      g.strokeStyle = "#6b7f99";
      g.lineWidth = 1.1 * k;
      g.setLineDash([4 * k, 3.5 * k]);
      g.beginPath();
      g.moveTo(X(0), Y(PLAT_Y));
      g.lineTo(X(0), Y(wyBot));
      g.stroke();
      g.setLineDash([]);
    }

    if (solidR >= 34 * k) {
      g.fillStyle = "#94a3b8";
      g.font = `${9 * Math.min(1.3, Math.sqrt(state.floorCam.zoom)) * k}px ui-monospace,monospace`;
      g.textAlign = "center";
      g.textBaseline = "middle";
      g.fillText("RADIATOR (SOLID)", X(0), Y(PLAT_Y) + solidR * 0.44);
      g.textAlign = "left";
      g.textBaseline = "alphabetic";
    }

    [21.9, 23.8, 25.75].forEach((rcm) => {
      g.strokeStyle = "#39465a";
      g.lineWidth = 1 * k;
      g.beginPath();
      g.arc(X(0), Y(PLAT_Y), rcm * sc, 0, Math.PI);
      g.stroke();
    });

    if (state.mapLayers.floor.rays) {
      const byId = new Map(wbMapData.nodes.map((n) => [Number(n.id), n]));
      drawWbRays(
        g,
        byId,
        (n) => ({ x: X(n.x_cm ?? pxToWx(n.u)), y: Y(n.y_cm != null ? PLAT_Y - n.y_cm : pyToWy(n.v)) }),
        X(0),
        Y(PLAT_Y),
        k
      );
    }

    const tid = state.S && state.S.workbench ? state.S.workbench.target_id : null;
    const fz = Math.min(1.8, Math.sqrt(state.floorCam.zoom));
    const showFloorIds = !!state.mapLayers.floor.ids;
    const idFontScale = Math.min(1.25, Math.sqrt(state.floorCam.zoom));
    wbMapData.nodes.forEach((n) => {
      if (n.x_cm == null || n.y_cm == null) return;
      const grp = wbGroup(n);
      if (!state.mapLayers.floor[grp]) return;
      const nx = X(n.x_cm);
      const ny = Y(PLAT_Y - n.y_cm);
      g.globalAlpha = 0.85;
      g.fillStyle = WB_COLORS[grp] || WB_COLORS.grey;
      const nr = (grp === "pink" ? 3.8 : grp === "blue" || grp === "red" ? 3.2 : grp === "green" ? 2.4 : 1.8) * fz * k;
      g.beginPath();
      g.arc(nx, ny, nr, 0, 7);
      g.fill();
      if (showFloorIds) {
        g.textAlign = "center";
        if (grp === "pink" || grp === "red") {
          g.globalAlpha = 0.92;
          g.fillStyle = "#e2e8f0";
          g.font = `${8.2 * idFontScale * k}px ui-monospace,monospace`;
          g.textBaseline = "bottom";
          g.fillText(String(n.id), nx, ny - nr - 1.5 * k);
        } else if (grp === "blue") {
          g.globalAlpha = 0.9;
          g.fillStyle = "#bfd6ef";
          g.font = `${8 * idFontScale * k}px ui-monospace,monospace`;
          g.textBaseline = "top";
          g.fillText(String(n.id), nx, ny + nr + 2 * k);
        } else {
          g.globalAlpha = 0.82;
          g.fillStyle = grp === "green" ? "#b4bfce" : "#7f8b9c";
          g.font = `${7.4 * idFontScale * k}px ui-monospace,monospace`;
          g.textBaseline = "top";
          g.fillText(String(n.id), nx, ny + nr + 1.5 * k);
        }
      }
      if (tid != null && Number(n.id) === Number(tid)) {
        g.globalAlpha = 1;
        g.strokeStyle = "#f2a516";
        g.lineWidth = 2 * k;
        g.beginPath();
        g.arc(nx, ny, nr + 3.5 * k, 0, 7);
        g.stroke();
      }
      g.globalAlpha = 0.55;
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

  const wbNodeById = wbMapData && wbMapData.nodes ? new Map(wbMapData.nodes.map((n) => [Number(n.id), n])) : null;
  reg.forEach((o) => {
    if (o.world_x == null) return;
    if (o.kind === "slot" && (!(state.S && state.S.simulated) || !state.mapLayers.floor.slots)) return;
    let wx = o.world_x;
    let wy = o.world_y;
    if (
      state.S.simulated &&
      state.floorWbOn &&
      wbNodeById &&
      o.number != null &&
      (o.kind === "slot" || o.status === "delivered" || o.status === "verified")
    ) {
      const wn = wbNodeById.get(Number(o.number));
      if (wn && wn.x_cm != null && wn.y_cm != null) {
        wx = wn.x_cm;
        wy = 80 - wn.y_cm;
      }
    }
    const x = X(wx);
    const y = Y(wy);
    if (o.number == null) {
      g.fillStyle = "rgba(125,135,150,.5)";
      g.beginPath();
      g.arc(x, y, 3 * k, 0, 7);
      g.fill();
      return;
    }
    if (o.kind === "slot") {
      const sz = 6 * k;
      g.strokeStyle = "#0a0d12";
      g.lineWidth = 3.2 * k;
      g.strokeRect(x - sz, y - sz, sz * 2, sz * 2);
      g.fillStyle = "rgba(248, 250, 252, 0.14)";
      g.fillRect(x - sz, y - sz, sz * 2, sz * 2);
      g.strokeStyle = "#f8fafc";
      g.lineWidth = 1.7 * k;
      g.strokeRect(x - sz, y - sz, sz * 2, sz * 2);
      g.fillStyle = "#f8fafc";
    } else {
      const col = { verified: "#2fc76b", delivered: "#22c3c9", failed: "#ef4444", picked: "#3b9cf5", target: "#f2a516" }[o.status] || "#2fc76b";
      g.fillStyle = col;
      g.beginPath();
      g.arc(x, y, 5.5 * k, 0, 7);
      g.fill();
      g.fillStyle = "#d7dde6";
    }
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

  if (state.S.dist_cm != null) {
    g.strokeStyle = "rgba(242,165,22,.5)";
    g.lineWidth = 1 * k;
    g.beginPath();
    g.moveTo(rx, ry);
    const d = Math.min(state.S.dist_cm, 150);
    g.lineTo(rx + Math.sin(a) * d * sc, ry - Math.cos(a) * d * sc);
    g.stroke();
  }
  g.fillStyle = "#566070";
  g.font = `${10 * k}px ui-monospace,monospace`;
  const zTxt = Math.abs(state.floorCam.zoom - 1) > 0.02 ? ` · ${Math.round(state.floorCam.zoom * 100)}%` : "";
  g.fillText(`${step} cm grid${zTxt}`, 8 * k, H - 8 * k);
  $("#poseTxt").textContent = `x ${P.x.toFixed(0)}  y ${P.y.toFixed(0)}  θ ${P.heading.toFixed(0)}°`;
}

function zoomFloorAt(factor, clientX, clientY) {
  const c = $("#map");
  if (!c) return;
  const k = devicePixelRatio || 1;
  const W = c.width || Math.max(1, c.clientWidth * k);
  const H = c.height || Math.max(1, c.clientHeight * k);
  const baseSc = Math.min(W, H) / (state.floorLastSpan || 120);
  const scOld = baseSc * state.floorCam.zoom;
  const rect = c.getBoundingClientRect();
  const rx = clientX != null ? (clientX - rect.left) * k : W / 2;
  const ry = clientY != null ? (clientY - rect.top) * k : H / 2;
  const u = (rx - W / 2) / scOld + state.floorCam.panX;
  const v = -(ry - H / 2) / scOld + state.floorCam.panY;
  state.floorCam.zoom = Math.max(0.5, Math.min(12, state.floorCam.zoom * factor));
  const scNew = baseSc * state.floorCam.zoom;
  state.floorCam.panX = u - (rx - W / 2) / scNew;
  state.floorCam.panY = v + (ry - H / 2) / scNew;
  syncZoomUi();
  drawMap();
}

function zoomWbAt(factor, clientX, clientY) {
  const c = $("#wbMap");
  if (!c || !state.wbMapData) return;
  const k = devicePixelRatio || 1;
  const W = c.width || Math.max(1, c.clientWidth * k);
  const H = c.height || Math.max(1, c.clientHeight * k);
  const tfOld = wbTransform(W, H, k);
  const rect = c.getBoundingClientRect();
  const rx = clientX != null ? (clientX - rect.left) * k : W / 2;
  const ry = clientY != null ? (clientY - rect.top) * k : H / 2;
  const u = (rx - tfOld.ox) / tfOld.sc;
  const v = (ry - tfOld.oy) / tfOld.sc;
  state.wbCam.zoom = Math.max(0.6, Math.min(12, state.wbCam.zoom * factor));
  const scNew = tfOld.baseSc * state.wbCam.zoom;
  const oxNew = rx - u * scNew;
  const oyNew = ry - v * scNew;
  state.wbCam.panX = (W / 2 - oxNew) / scNew - state.wbMapData.width / 2;
  state.wbCam.panY = (H / 2 - oyNew) / scNew - state.wbMapData.height / 2;
  syncZoomUi();
  drawWorkbenchMap();
}

function attachPanZoom(canvasEl, kind) {
  if (!canvasEl) return;
  const cam = kind === "workbench" ? state.wbCam : state.floorCam;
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
      if (kind === "workbench") state.wbLastDragDist = 0;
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
      if (kind === "workbench") state.wbLastDragDist += Math.hypot(dx, dy);
      const k = devicePixelRatio || 1;
      if (kind === "workbench") {
        if (!state.wbMapData) return;
        const sc = wbTransform(canvasEl.width || 1, canvasEl.height || 1, k).sc;
        cam.panX -= (dx * k) / sc;
        cam.panY -= (dy * k) / sc;
      } else {
        const W = canvasEl.width || Math.max(1, canvasEl.clientWidth * k);
        const H = canvasEl.height || Math.max(1, canvasEl.clientHeight * k);
        const sc = (Math.min(W, H) / (state.floorLastSpan || 120)) * cam.zoom;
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

function initMapLayerSwitches() {
  $$("[data-map-layer][data-layer-key]").forEach((btn) => {
    const scope = btn.dataset.mapLayer;
    const key = btn.dataset.layerKey;
    if (!state.mapLayers[scope] || !(key in state.mapLayers[scope])) return;
    btn.setAttribute("aria-pressed", String(!!state.mapLayers[scope][key]));
    btn.onclick = () => {
      state.mapLayers[scope][key] = !state.mapLayers[scope][key];
      btn.setAttribute("aria-pressed", String(!!state.mapLayers[scope][key]));
      try {
        localStorage.setItem("fef4sd_map_layers", JSON.stringify(state.mapLayers));
      } catch {}
      if (scope === "floor") drawMap();
      else {
        state.hoveredWbId = null;
        drawWorkbenchMap();
      }
    };
  });
}

export function initMaps({ onNeedWbData } = {}) {
  $("#tabMapFloor").onclick = () => setMapTab("floor");
  $("#tabMapWb").onclick = () => {
    if (!state.wbMapData && onNeedWbData) onNeedWbData();
    setMapTab("workbench");
  };

  if ($("#floorWbToggle")) {
    $("#floorWbToggle").onclick = () => {
      state.floorWbOn = !state.floorWbOn;
      $("#floorWbToggle").setAttribute("aria-pressed", String(state.floorWbOn));
      drawMap();
    };
  }

  initMapLayerSwitches();

  $("#wbMap").addEventListener("mousemove", (e) => {
    const best = wbNodeAtEvent(e);
    const nextId = best ? Number(best.id) : null;
    if (nextId !== state.hoveredWbId) {
      state.hoveredWbId = nextId;
      drawWorkbenchMap();
    }
    if ($("#wbMapHint")) {
      if (best) {
        const grp = wbGroup(best);
        const xcm = best.x_cm != null ? Number(best.x_cm).toFixed(1) : "—";
        const ycm = best.y_cm != null ? Number(best.y_cm).toFixed(1) : "—";
        $("#wbMapHint").textContent = `Node #${best.id} · ${WB_GROUP_NAMES[grp] || grp} · (${xcm}, ${ycm}) cm`;
      } else {
        $("#wbMapHint").textContent = "Click a front-row spot (700-714) to place the vial there";
      }
    }
  });

  $("#wbMap").addEventListener("mouseleave", () => {
    if (state.hoveredWbId !== null) {
      state.hoveredWbId = null;
      drawWorkbenchMap();
    }
    if ($("#wbMapHint")) $("#wbMapHint").textContent = "Click a front-row spot (700-714) to place the vial there";
  });

  $("#wbMap").addEventListener("click", (e) => {
    if (state.wbLastDragDist >= 5) return;
    const best = wbNodeAtEvent(e);
    if (best) {
      $("#wbTargetIn").value = String(best.id);
      setTargetSpot(best.id);
    }
  });

  attachPanZoom($("#map"), "floor");
  attachPanZoom($("#wbMap"), "workbench");

  if ($("#mapZoomIn")) {
    $("#mapZoomIn").onclick = () => (state.activeMapTab === "workbench" ? zoomWbAt(1.25) : zoomFloorAt(1.25));
  }
  if ($("#mapZoomOut")) {
    $("#mapZoomOut").onclick = () => (state.activeMapTab === "workbench" ? zoomWbAt(0.8) : zoomFloorAt(0.8));
  }
  if ($("#mapZoomReset")) {
    $("#mapZoomReset").onclick = () => {
      const cam = state.activeMapTab === "workbench" ? state.wbCam : state.floorCam;
      cam.zoom = 1;
      cam.panX = 0;
      cam.panY = 0;
      syncZoomUi();
      if (state.activeMapTab === "workbench") drawWorkbenchMap();
      else drawMap();
    };
  }
}
