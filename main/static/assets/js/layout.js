import { $, $$, esc, tm } from "./state.js";

let allLogs = [];
let logPaused = false;

export function renderLogs() {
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

export function appendLogs(rows) {
  if (!Array.isArray(rows) || !rows.length) return;
  rows.forEach((e) => {
    if (!allLogs.length || e.ts > allLogs[allLogs.length - 1].ts) allLogs.push(e);
  });
  if (allLogs.length > 400) allLogs = allLogs.slice(-400);
  renderLogs();
}

export function initDock() {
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

  $("#lvl").onchange = renderLogs;
  $("#logSearch").oninput = renderLogs;
  $("#logPause").onclick = () => {
    logPaused = !logPaused;
    $("#logPause").setAttribute("aria-pressed", String(logPaused));
    $("#logPause").textContent = logPaused ? "RESUME SCROLL" : "PAUSE SCROLL";
    $("#logPause").classList.toggle("border-[#f2a516]", logPaused);
  };
}

export function initSplitters() {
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

export function initResizeObservers(onResize) {
  if (typeof ResizeObserver === "undefined") return;
  let rafDraw = 0;
  const ro = new ResizeObserver(() => {
    if (rafDraw) return;
    rafDraw = requestAnimationFrame(() => {
      rafDraw = 0;
      if (onResize) onResize();
    });
  });
  ["#floorCanvasWrap", "#wbCanvasWrap", "#camBox"].forEach((sel) => {
    const el = $(sel);
    if (el) ro.observe(el);
  });
}
