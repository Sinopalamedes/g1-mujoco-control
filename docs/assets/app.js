(() => {
  "use strict";
  const DATA = window.G1_DEMO;
  if (!DATA) return;
  const $ = (id) => document.getElementById(id);
  const params = new URLSearchParams(window.location.search);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const fmt = (v, n = 2) => Number(v).toFixed(n);
  const ACCENT = "#9aabff";
  const S = DATA.samples;
  const N = S.t.length;
  const prefersReduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const phases = DATA.phases;
  const startT = S.t[0], endT = S.t[N - 1];

  const state = {
    t: startT,
    playing: false,
    speed: [1, 2, 4, 8].includes(Number(params.get("speed"))) ? Number(params.get("speed")) : 2,
    lastTs: null,
    frameIdx: -1,
    toastTimer: 0,
    preloadDone: false,
    userInteracted: false,
  };
  const autoStart = params.get("play") !== "0" && !prefersReduced;
  const loadedFrames = new Array(DATA.frameIndices.length).fill(null);
  const el = { speed: $("chartSpeed"), error: $("chartError"), tilt: $("chartTilt"), timeline: $("timeline"), img: $("frameImg") };
  const torqueNames = ["左髋俯仰", "左髋横滚", "左髋偏航", "左膝", "左踝俯仰", "左踝横滚", "右髋俯仰", "右髋横滚", "右髋偏航", "右膝", "右踝俯仰", "右踝横滚"];
  $("torqueGrid").innerHTML = torqueNames.map((name, i) => `<div class="torque-cell"><span>${name}</span><b id="torqueVal${i}">0.0</b><div class="torque-track"><i id="torqueBar${i}"></i></div></div>`).join("");

  function bracket(arr, v) {
    let lo = 0, hi = arr.length - 1;
    if (v <= arr[0]) return [0, 0, 0];
    if (v >= arr[hi]) return [hi, hi, 0];
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (arr[mid] <= v) lo = mid; else hi = mid; }
    return [lo, hi, (v - arr[lo]) / Math.max(1e-9, arr[hi] - arr[lo])];
  }

  function sampleAt(t) {
    const [i0, i1, f] = bracket(S.t, t);
    const out = { i0, i1, t };
    ["x", "y", "z", "yaw", "vx", "vy", "target", "lateralCm", "posErrCm", "yawErrDeg", "tiltDeg", "computeMs", "leftForce", "rightForce"].forEach((k) => {
      out[k] = S[k][i0] + (S[k][i1] - S[k][i0]) * f;
    });
    out.torque = S.torque[i0].map((v) => v);
    out.leftContact = S.leftContact[i0];
    out.rightContact = S.rightContact[i0];
    return out;
  }

  function phaseFor(t) {
    let id = 0;
    for (let i = 0; i < phases.length; i++) if (t >= phases[i].t0) id = i;
    return id;
  }

  function updatePhase(t) {
    const p = phases[phaseFor(t)];
    $("phaseNumber").textContent = String(p.id + 1).padStart(2, "0");
    $("phaseName").textContent = p.name;
    $("phaseDesc").textContent = p.desc;
    document.documentElement.style.setProperty("--phase-color", p.color);
    document.querySelectorAll(".stage-btn").forEach((btn) => {
      const id = Number(btn.dataset.phase);
      btn.classList.toggle("is-active", id === p.id);
      btn.classList.toggle("is-done", id < p.id);
      btn.setAttribute("aria-pressed", String(id === p.id));
    });
  }

  function updateCamera(s) {
    const fi = DATA.frameIndices;
    let lo = 0, hi = fi.length - 1;
    if (s.i0 <= fi[0]) lo = 0;
    else if (s.i0 >= fi[hi]) lo = hi;
    else while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (fi[mid] <= s.i0) lo = mid; else hi = mid; }
    if (loadedFrames[lo] && lo !== state.frameIdx) {
      state.frameIdx = lo;
      el.img.src = loadedFrames[lo].src;
    }
    $("frameCounter").textContent = `FRAME ${String(lo + 1).padStart(3, "0")} / ${fi.length}`;
    $("frameTime").textContent = `T+${fmt(state.t, 1)} s`;
    $("frameLabel").textContent = `SAMPLE ${s.i0}`;
  }

  function updateTelemetry(s) {
    const p = clamp((state.t - startT) / (endT - startT), 0, 1);
    el.timeline.value = Math.round(p * 1000);
    el.timeline.style.setProperty("--progress", `${p * 100}%`);
    $("timeCurrent").textContent = `${fmt(state.t, 1)} s`;
    $("timeTotal").textContent = `/ ${fmt(endT, 1)} s`;
    const shownSpeed = Math.abs(s.vx) < 0.005 ? 0 : s.vx;
    $("liveSpeed").textContent = fmt(shownSpeed, 2);
    $("ringSpeed").textContent = fmt(shownSpeed, 2);
    $("liveTarget").textContent = fmt(s.target, 2);
    $("speedRing").style.setProperty("--speed-pct", clamp((shownSpeed / 0.3) * 100, 0, 100));
    $("liveLat").textContent = fmt(s.lateralCm, 2);
    $("liveYaw").textContent = fmt(s.yawErrDeg, 2);
    $("liveTilt").textContent = fmt(s.tiltDeg, 2);
    $("liveCompute").textContent = fmt(s.computeMs, 1);
    const lf = clamp(s.leftForce, 0, 800), rf = clamp(s.rightForce, 0, 800);
    $("leftForce").style.width = `${(lf / 800) * 100}%`;
    $("rightForce").style.width = `${(rf / 800) * 100}%`;
    $("leftForceText").textContent = `${Math.round(lf)} N`;
    $("rightForceText").textContent = `${Math.round(rf)} N`;
    for (let i = 0; i < 12; i++) {
      const val = s.torque[i];
      const width = clamp(Math.abs(val) / 40 * 50, 0, 50);
      const bar = $("torqueBar" + i);
      bar.style.width = `${width}%`;
      bar.style.left = val >= 0 ? "50%" : `${50 - width}%`;
      bar.style.background = val >= 0 ? "var(--accent)" : "#f4c866";
      $("torqueVal" + i).textContent = `${val >= 0 ? "+" : ""}${val.toFixed(1)}`;
    }
  }

  function updatePlayingUI() {
    const ended = state.t >= endT - 0.001;
    $("playIcon").textContent = state.playing ? "❚❚" : "▶";
    $("playBtn").setAttribute("aria-label", state.playing ? "暂停回放" : "播放回放");
    $("playState").innerHTML = `<i></i> ${state.playing ? "回放中" : ended ? "已完成" : "已暂停"}`;
    $("playState").classList.toggle("is-paused", !state.playing);
  }

  function fitCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width * dpr)), h = Math.max(1, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    const ctx = canvas.getContext("2d"); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: rect.width, h: rect.height };
  }

  function drawChart(canvas, key, opts) {
    const { ctx, w, h } = fitCanvas(canvas); ctx.clearRect(0, 0, w, h);
    const m = { l: 33, r: 9, t: 8, b: 18 };
    const pw = w - m.l - m.r, ph = h - m.t - m.b;
    const yMax = opts.yMax, X = (x) => m.l + ((x - startT) / (endT - startT)) * pw, Y = (v) => m.t + ph - (clamp(v, 0, yMax) / yMax) * ph;
    ctx.font = "9px 'Cascadia Code', Consolas, monospace";
    (opts.ticks || [0, yMax / 2, yMax]).forEach((tv) => {
      const yy = Y(tv); ctx.strokeStyle = "rgba(155,177,211,.085)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(m.l, yy + .5); ctx.lineTo(w - m.r, yy + .5); ctx.stroke();
      ctx.fillStyle = "rgba(130,148,173,.65)"; ctx.textAlign = "right"; ctx.fillText(opts.yFmt ? opts.yFmt(tv) : fmt(tv, tv === 0 ? 0 : 1), m.l - 5, yy + 3);
    });
    ctx.textAlign = "center"; [0, .5, 1].forEach((f) => { const xt = startT + (endT - startT) * f; ctx.fillStyle = "rgba(122,140,164,.52)"; ctx.fillText(`${Math.round(xt)}s`, X(xt), h - 3); });

    ctx.save(); ctx.beginPath(); ctx.rect(m.l, m.t - 1, pw, ph + 2); ctx.clip();
    // Event markers: stop request and first hold verified.
    [{ t: DATA.meta.stopRequested, label: "STOP", color: "#f4c866" }, { t: DATA.meta.firstHoldVerified, label: "HOLD ✓", color: "#4fe0ae" }].forEach((mk) => {
      const xx = X(mk.t); ctx.save(); ctx.setLineDash([2, 4]); ctx.strokeStyle = mk.color + "77"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(xx, m.t); ctx.lineTo(xx, m.t + ph); ctx.stroke();
      ctx.setLineDash([]); ctx.fillStyle = mk.color; ctx.font = "8px 'Cascadia Code', Consolas, monospace"; ctx.textAlign = "left"; ctx.fillText(mk.label, xx + 3, m.t + 9); ctx.restore();
    });
    function series(values, color, width, dash = [], endIndex = N - 1) {
      ctx.save(); ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = "round"; ctx.lineCap = "round"; ctx.beginPath();
      for (let i = 0; i <= endIndex; i++) { const v = values[i]; if (i === 0) ctx.moveTo(X(S.t[i]), Y(v)); else ctx.lineTo(X(S.t[i]), Y(v)); }
      ctx.stroke(); ctx.restore();
    }
    if (opts.secondKey) series(S[opts.secondKey], "rgba(210,222,247,.48)", 1.35, [5, 4]);
    series(S[key], "rgba(154,171,255,.24)", 1.7);
    ctx.save(); ctx.shadowColor = "rgba(154,171,255,.42)"; ctx.shadowBlur = 7; series(S[key], ACCENT, 2, [], sampleAt(state.t).i0); ctx.restore();

    const xc = X(state.t); ctx.save(); ctx.setLineDash([3, 4]); ctx.strokeStyle = "rgba(255,255,255,.26)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(xc, m.t); ctx.lineTo(xc, m.t + ph); ctx.stroke(); ctx.restore();
    const cur = sampleAt(state.t); ctx.save(); ctx.fillStyle = "#0c131d"; ctx.strokeStyle = ACCENT; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(xc, Y(cur[key]), 3.6, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); ctx.restore();
    if (opts.secondKey) { ctx.save(); ctx.fillStyle = "rgba(220,230,250,.9)"; ctx.beginPath(); ctx.arc(xc, Y(cur[opts.secondKey]), 2.2, 0, Math.PI * 2); ctx.fill(); ctx.restore(); }
    ctx.restore();
  }

  function render() {
    const s = sampleAt(state.t);
    updatePlayingUI();
    updatePhase(state.t);
    updateTelemetry(s);
    updateCamera(s);
    drawChart(el.speed, "vx", { yMax: 0.3, ticks: [0, 0.15, 0.3], secondKey: "target", yFmt: (v) => (v === 0 ? "0" : v.toFixed(2)) });
    drawChart(el.error, "lateralCm", { yMax: 8, ticks: [0, 4, 8], yFmt: (v) => (v === 0 ? "0" : v.toFixed(0)) });
    drawChart(el.tilt, "tiltDeg", { yMax: 5, ticks: [0, 2.5, 5], yFmt: (v) => (v === 0 ? "0" : v.toFixed(1)) });
  }

  function toast(msg) { const t = $("toast"); t.textContent = msg; t.classList.add("show"); window.clearTimeout(state.toastTimer); state.toastTimer = window.setTimeout(() => t.classList.remove("show"), 2200); }
  function setTime(t) { state.userInteracted = true; state.t = clamp(t, startT, endT); render(); }
  function togglePlay() { state.userInteracted = true; if (state.t >= endT - 0.001) state.t = startT; state.playing = !state.playing; state.lastTs = null; render(); }
  function restart() { state.userInteracted = true; state.t = startT; state.playing = true; state.lastTs = null; render(); }

  // Static summary values.
  $("metricPos").textContent = fmt(DATA.metrics.positionMaxCm, 2);
  $("metricLat").textContent = fmt(DATA.metrics.lateralMaxCm, 2);
  $("metricYaw").textContent = fmt(DATA.metrics.yawMaxDeg, 2);
  $("metricVel").textContent = Number(DATA.metrics.steadyVelErr).toFixed(5);
  const th = DATA.thresholds;
  $("barPos").style.width = `${clamp(DATA.metrics.positionMaxCm / (th.zero_position_max_m * 100) * 100, 4, 100)}%`;
  $("barLat").style.width = `${clamp(DATA.metrics.lateralMaxCm / (th.lateral_error_max_m * 100) * 100, 4, 100)}%`;
  $("barYaw").style.width = `${clamp(DATA.metrics.yawMaxDeg / (th.yaw_error_max_rad * 180 / Math.PI) * 100, 4, 100)}%`;
  $("barVel").style.width = `${clamp(DATA.metrics.steadyVelErr / th.steady_velocity_error_max_m_s * 100, 4, 100)}%`;
  $("insightHold").textContent = `${(DATA.meta.firstHoldVerified - DATA.meta.stopRequested).toFixed(1)} s`;
  $("runHash").textContent = DATA.meta.runId.slice(0, 12) + "…";
  $("speedBtn").textContent = `${state.speed}×`;

  document.querySelectorAll(".stage-btn").forEach((btn) => btn.addEventListener("click", () => {
    state.userInteracted = true;
    state.t = DATA.phases[Number(btn.dataset.phase)].t0;
    state.playing = true; state.lastTs = null; render();
  }));
  $("playBtn").addEventListener("click", togglePlay);
  $("restartBtn").addEventListener("click", restart);
  $("speedBtn").addEventListener("click", () => { const speeds = [1, 2, 4, 8]; state.speed = speeds[(speeds.indexOf(state.speed) + 1) % speeds.length]; $("speedBtn").textContent = `${state.speed}×`; toast(`回放速度 ${state.speed}×`); });
  el.timeline.addEventListener("input", (e) => { state.playing = false; state.lastTs = null; const p = clamp(Number(e.target.value) / 1000, 0, 1); setTime(startT + p * (endT - startT)); });
  window.addEventListener("keydown", (e) => {
    const tag = (e.target && e.target.tagName) || "";
    if (["INPUT", "TEXTAREA", "SELECT"].includes(tag)) return;
    if (e.code === "Space") { if (e.target.closest && e.target.closest("button, a")) return; e.preventDefault(); togglePlay(); }
    if (e.code === "ArrowLeft" || e.code === "ArrowRight") { e.preventDefault(); state.playing = false; state.lastTs = null; setTime(state.t + (e.code === "ArrowRight" ? 1 : -1)); }
  });
  window.addEventListener("resize", () => { window.clearTimeout(window.__resize); window.__resize = window.setTimeout(render, 120); });
  document.addEventListener("visibilitychange", () => { state.lastTs = null; });

  function preloadFrames() {
    return new Promise((resolve) => {
      const total = DATA.frameIndices.length;
      let next = 0, active = 0, settled = 0;
      function launch() {
        while (active < 8 && next < total) {
          const idx = next++;
          active++;
          const im = new Image();
          im.decoding = "async";
          im.onload = () => { loadedFrames[idx] = im; completeOne(); };
          im.onerror = () => { loadedFrames[idx] = null; completeOne(); };
          im.src = `frames/${String(idx).padStart(5, "0")}.jpg`;
        }
      }
      function completeOne() {
        active--;
        settled++;
        $("frameLoadCount").textContent = `${settled} / ${total}`;
        if (settled === total) resolve();
        else launch();
      }
      launch();
    });
  }

  function frame(ts) {
    if (state.lastTs === null) state.lastTs = ts;
    const dt = Math.min(0.1, Math.max(0, (ts - state.lastTs) / 1000)); state.lastTs = ts;
    if (state.playing) {
      state.t += dt * state.speed;
      if (state.t >= endT) { state.t = endT; state.playing = false; toast("回放完成 · MOTION QUALITY PASSED"); }
      render();
    }
    window.requestAnimationFrame(frame);
  }

  const initialT = Number(params.get("t"));
  if (params.has("t") && Number.isFinite(initialT)) state.t = clamp(initialT, startT, endT);
  render();
  preloadFrames().then(() => {
    state.preloadDone = true;
    $("frameLoading").hidden = true;
    if (!state.userInteracted) state.playing = autoStart;
    state.lastTs = null;
    render();
  });
  window.requestAnimationFrame(frame);
  window.__G1_DEMO__ = { state, setTime, togglePlay, phases, sampleAt: () => sampleAt(state.t) };
})();
