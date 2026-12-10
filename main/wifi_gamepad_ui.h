#pragma once

// Self-contained single-page real-time WebSocket Gamepad UI served from ESP32-S3 flash.
// Features dual multi-touch analog thumbsticks, progressive LT/RT shoulder triggers,
// TWIN / TRIGGERS / ARCADE layouts, live pitch horizon & battery HUD, haptic feedback,
// HTML5 physical Gamepad API passthrough, and keyboard WASD/Arrow support.
static const char kGamepadHtml[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="theme-color" content="#0b0e14">
<title>BalanceBot Gamepad</title>
<style>
:root{
  --bg:#090c12;--shell:#121722;--panel:#171d2b;--well:#0b0f17;
  --edge:#263044;--text:#e6edf7;--muted:#7b8aa6;
  --cyan:#22d3ee;--green:#22c55e;--amber:#f59e0b;--red:#ef4444;
  --stick:min(36vh, 40vw, 196px);
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
html,body{
  margin:0;padding:0;width:100%;height:100%;overflow:hidden;
  background:radial-gradient(ellipse at 50% 0%,#161e2e 0%,var(--bg) 72%);
  color:var(--text);font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
  touch-action:none;overscroll-behavior:none;
}
.deck{
  width:100vw;height:100dvh;
  padding:max(8px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(10px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left));
  display:grid;
  grid-template-columns:1fr minmax(210px,270px) 1fr;
  grid-template-rows:auto 1fr;
  gap:8px 12px;
  align-items:stretch;
}
/* Shoulder Triggers */
.shoulder{
  position:relative;height:52px;border-radius:16px 16px 10px 10px;
  background:linear-gradient(180deg,#1d2536,#121723);
  border:1.5px solid var(--edge);overflow:hidden;cursor:pointer;
  box-shadow:inset 0 1px 0 rgba(255,255,255,.07),0 4px 14px rgba(0,0,0,.45);
  touch-action:none;
}
.shoulder.lt{grid-column:1;grid-row:1}
.shoulder.rt{grid-column:3;grid-row:1}
.shoulder .fill{
  position:absolute;top:0;bottom:0;width:0%;pointer-events:none;
  transition:opacity .12s;opacity:.92;
}
.shoulder.lt .fill{right:0;background:linear-gradient(270deg,rgba(245,158,11,.25),rgba(245,158,11,.85))}
.shoulder.rt .fill{left:0;background:linear-gradient(90deg,rgba(34,211,238,.25),rgba(34,197,94,.85))}
.shoulder.active.lt{border-color:var(--amber);box-shadow:0 0 18px rgba(245,158,11,.35)}
.shoulder.active.rt{border-color:var(--green);box-shadow:0 0 18px rgba(34,197,94,.35)}
.shoulder .lbl{
  position:relative;z-index:2;height:100%;padding:0 14px;
  display:flex;align-items:center;justify-content:space-between;
  font-weight:700;font-size:13px;letter-spacing:.06em;pointer-events:none;
}
.shoulder .tag{
  display:inline-flex;align-items:center;gap:6px;
}
.shoulder .key{
  background:rgba(255,255,255,.08);border:1px solid rgba(255,255,255,.15);
  border-radius:6px;padding:2px 7px;font-size:11px;
}
.shoulder .pct{font-variant-numeric:tabular-nums;font-size:14px;color:#fff}
.ticks{
  position:absolute;inset:0;pointer-events:none;opacity:.18;
  background:repeating-linear-gradient(90deg,transparent 0,transparent calc(25% - 1px),#fff calc(25% - 1px),#fff 25%);
}

/* Top Center Status Bar */
.topbar{
  grid-column:2;grid-row:1;
  background:var(--panel);border:1px solid var(--edge);border-radius:14px;
  padding:6px 10px;display:flex;align-items:center;justify-content:space-between;gap:6px;
  box-shadow:0 4px 12px rgba(0,0,0,.35);
}
.link-pill{display:flex;align-items:center;gap:6px;font-size:12px;font-weight:700;letter-spacing:.04em}
.dot{width:9px;height:9px;border-radius:50%;background:var(--amber);box-shadow:0 0 8px var(--amber)}
.dot.ok{background:var(--green);box-shadow:0 0 10px var(--green)}
.dot.err{background:var(--red);box-shadow:0 0 10px var(--red)}
.ping{font-size:11px;color:var(--muted);font-variant-numeric:tabular-nums}
.pad-badge{
  font-size:10px;font-weight:700;padding:2px 6px;border-radius:6px;
  background:#1f293d;color:var(--muted);border:1px solid var(--edge);
}
.pad-badge.on{background:rgba(34,197,94,.18);color:var(--green);border-color:rgba(34,197,94,.5)}
.icon-btn{
  background:#1d2536;border:1px solid var(--edge);color:var(--text);
  border-radius:8px;width:30px;height:30px;display:grid;place-items:center;
  font-size:14px;cursor:pointer;
}
.icon-btn:active{transform:scale(.94)}

/* Left & Right Analog Stick Pods */
.grip{
  background:radial-gradient(circle at 50% 50%,#151b29 0%,#0f141f 70%);
  border:1.5px solid #1e2738;border-radius:26px;
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  position:relative;overflow:hidden;
  box-shadow:inset 0 2px 18px rgba(0,0,0,.55),0 6px 20px rgba(0,0,0,.35);
  touch-action:none;
}
.grip.left{grid-column:1;grid-row:2}
.grip.right{grid-column:3;grid-row:2}
.stick-title{
  position:absolute;top:10px;font-size:11px;font-weight:700;
  letter-spacing:.12em;color:var(--muted);text-transform:uppercase;pointer-events:none;
}
.stick-val{
  position:absolute;bottom:9px;font-size:11px;font-variant-numeric:tabular-nums;
  color:var(--muted);pointer-events:none;
}
.well{
  position:relative;width:var(--stick);height:var(--stick);border-radius:50%;
  background:radial-gradient(circle at 50% 50%,#070a10 0%,#0d121d 68%,#182133 100%);
  border:2px solid #28344b;
  box-shadow:inset 0 8px 24px rgba(0,0,0,.85),0 0 0 4px rgba(10,14,22,.6);
  touch-action:none;
}
.well.active{border-color:var(--cyan);box-shadow:inset 0 8px 24px rgba(0,0,0,.85),0 0 22px rgba(34,211,238,.25)}
.well::before,.well::after{
  content:"";position:absolute;background:rgba(123,138,166,.16);pointer-events:none;
}
.well::before{left:50%;top:10%;bottom:10%;width:1px;transform:translateX(-50%)}
.well::after{top:50%;left:10%;right:10%;height:1px;transform:translateY(-50%)}
.dz-ring{
  position:absolute;left:50%;top:50%;width:18%;height:18%;
  transform:translate(-50%,-50%);border-radius:50%;
  border:1px dashed rgba(123,138,166,.28);pointer-events:none;
}
.axis-hint{
  position:absolute;font-size:11px;font-weight:800;color:rgba(123,138,166,.45);
  pointer-events:none;letter-spacing:.06em;
}
.hint-n{top:8px;left:50%;transform:translateX(-50%)}
.hint-s{bottom:8px;left:50%;transform:translateX(-50%)}
.hint-w{left:10px;top:50%;transform:translateY(-50%)}
.hint-e{right:10px;top:50%;transform:translateY(-50%)}
.axis-hint.lit{color:rgba(34,211,238,.85)}
.vec-svg{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
.knob{
  position:absolute;left:50%;top:50%;
  width:42%;height:42%;margin-left:-21%;margin-top:-21%;
  border-radius:50%;pointer-events:none;
  background:radial-gradient(circle at 38% 32%,#3b4963 0%,#1f2839 52%,#131926 100%);
  border:2px solid #4a5b7c;
  box-shadow:0 8px 18px rgba(0,0,0,.75),inset 0 2px 6px rgba(255,255,255,.16),inset 0 -4px 10px rgba(0,0,0,.6);
  display:grid;place-items:center;
  will-change:transform;
}
.knob::after{
  content:"";width:56%;height:56%;border-radius:50%;
  background:radial-gradient(circle at 60% 65%,#2b364d 0%,#111622 80%);
  border:1.5px solid rgba(255,255,255,.08);
}
.well.active .knob{
  border-color:var(--cyan);
  box-shadow:0 8px 20px rgba(0,0,0,.8),0 0 18px rgba(34,211,238,.45),inset 0 2px 6px rgba(255,255,255,.22);
}

/* Center Telemetry & Controls Column */
.center{
  grid-column:2;grid-row:2;
  background:var(--panel);border:1.5px solid var(--edge);border-radius:20px;
  padding:10px;display:flex;flex-direction:column;justify-content:space-between;gap:8px;
  box-shadow:0 6px 20px rgba(0,0,0,.4);
}
.state-row{display:flex;align-items:center;justify-content:space-between;gap:6px}
.badge{
  font-size:11px;font-weight:800;letter-spacing:.08em;padding:4px 9px;border-radius:8px;
  background:#1f293d;color:var(--muted);border:1px solid var(--edge);
}
.badge.bal{background:rgba(34,197,94,.16);color:var(--green);border-color:rgba(34,197,94,.45)}
.badge.dis{background:rgba(245,158,11,.16);color:var(--amber);border-color:rgba(245,158,11,.45)}
.badge.low{background:rgba(239,68,68,.2);color:var(--red);border-color:rgba(239,68,68,.55)}
.batt{display:flex;align-items:center;gap:6px;font-size:12px;font-weight:700;font-variant-numeric:tabular-nums}
.batt-bar{
  width:46px;height:14px;border-radius:4px;border:1.5px solid #4c5d7a;padding:2px;position:relative;
}
.batt-bar::after{
  content:"";position:absolute;right:-4px;top:3px;width:3px;height:6px;border-radius:0 2px 2px 0;background:#4c5d7a;
}
.batt-fill{height:100%;width:70%;border-radius:2px;background:var(--green);transition:width .25s,background .25s}

/* Pitch Balance Horizon */
.horizon-box{
  background:var(--well);border:1px solid #222c40;border-radius:12px;padding:7px 9px;
}
.h-top{display:flex;justify-content:space-between;font-size:10px;color:var(--muted);font-weight:700;margin-bottom:5px}
.h-val{color:var(--text);font-variant-numeric:tabular-nums;font-size:12px}
.h-track{
  position:relative;height:12px;border-radius:6px;background:#141b29;overflow:hidden;
}
.h-safe{position:absolute;left:35%;right:35%;top:0;bottom:0;background:rgba(34,197,94,.18)}
.h-center{position:absolute;left:50%;top:0;bottom:0;width:2px;background:rgba(255,255,255,.28);transform:translateX(-50%)}
.h-needle{
  position:absolute;top:1px;bottom:1px;width:10px;left:50%;margin-left:-5px;
  border-radius:4px;background:var(--cyan);box-shadow:0 0 10px var(--cyan);
  will-change:transform;
}

/* Telemetry Trio */
.trio{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
.stat{
  background:var(--well);border:1px solid #202a3d;border-radius:10px;
  padding:5px 4px;text-align:center;
}
.stat .k{font-size:9px;color:var(--muted);font-weight:700;letter-spacing:.08em}
.stat .v{font-size:13px;font-weight:800;font-variant-numeric:tabular-nums;margin-top:2px}

/* Segmented Controls */
.seg-lbl{font-size:9px;font-weight:700;color:var(--muted);letter-spacing:.1em;margin-bottom:3px;text-transform:uppercase}
.seg{
  display:grid;grid-template-columns:repeat(3,1fr);gap:4px;
  background:var(--well);padding:3px;border-radius:10px;border:1px solid #202a3d;
}
.seg button{
  background:transparent;border:none;color:var(--muted);font-size:11px;font-weight:700;
  padding:6px 2px;border-radius:7px;cursor:pointer;letter-spacing:.03em;
}
.seg button.on{
  background:linear-gradient(180deg,#25334e,#1a2438);color:#fff;
  box-shadow:0 1px 6px rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.1);
}

/* Big E-STOP / Hold Button */
.stop-btn{
  width:100%;padding:12px 10px;border-radius:14px;border:1.5px solid rgba(239,68,68,.55);
  background:linear-gradient(180deg,#7f1d1d,#450a0a);color:#fecaca;
  font-size:13px;font-weight:900;letter-spacing:.12em;cursor:pointer;
  box-shadow:0 4px 16px rgba(239,68,68,.25),inset 0 1px 0 rgba(255,255,255,.14);
}
.stop-btn:active,.stop-btn.hit{
  background:var(--red);color:#fff;transform:scale(.97);
  box-shadow:0 0 24px rgba(239,68,68,.7);
}

/* Portrait phone layout */
@media (orientation:portrait){
  :root{--stick:min(40vw, 172px)}
  .deck{
    grid-template-columns:1fr 1fr;
    grid-template-rows:auto auto 50px 1fr;
    gap:8px;
  }
  .topbar{grid-column:1/3;grid-row:1}
  .center{grid-column:1/3;grid-row:2;padding:8px;gap:6px}
  .shoulder.lt{grid-column:1;grid-row:3;height:50px}
  .shoulder.rt{grid-column:2;grid-row:3;height:50px}
  .grip.left{grid-column:1;grid-row:4}
  .grip.right{grid-column:2;grid-row:4}
}
@media (max-height:430px) and (orientation:landscape){
  .shoulder{height:42px}
  .center{padding:7px;gap:5px}
  .stop-btn{padding:8px}
  .stat .v{font-size:12px}
}
</style>
</head>
<body>
<div class="deck">
  <!-- Top Left Shoulder Trigger: LT (Analog Reverse) -->
  <div class="shoulder lt" id="ltPad">
    <div class="fill" id="ltFill"></div>
    <div class="ticks"></div>
    <div class="lbl">
      <span class="pct" id="ltPct">0%</span>
      <span class="tag">REV <span class="key">LT</span></span>
    </div>
  </div>

  <!-- Top Center Status Bar -->
  <div class="topbar">
    <div class="link-pill">
      <span class="dot" id="wsDot"></span>
      <span id="wsTxt">CONNECTING</span>
      <span class="ping" id="pingTxt">--ms</span>
    </div>
    <div style="display:flex;align-items:center;gap:6px">
      <span class="pad-badge" id="padBadge" title="Physical Bluetooth/USB Gamepad">PAD</span>
      <button class="icon-btn" id="fsBtn" title="Fullscreen Landscape">&#x26F6;</button>
    </div>
  </div>

  <!-- Top Right Shoulder Trigger: RT (Analog Gas) -->
  <div class="shoulder rt" id="rtPad">
    <div class="fill" id="rtFill"></div>
    <div class="ticks"></div>
    <div class="lbl">
      <span class="tag"><span class="key">RT</span> GAS</span>
      <span class="pct" id="rtPct">0%</span>
    </div>
  </div>

  <!-- Left Analog Thumbstick Grip -->
  <div class="grip left" id="leftGrip">
    <div class="stick-title" id="leftTitle">DRIVE (FWD / REV)</div>
    <div class="well" id="leftWell">
      <div class="dz-ring"></div>
      <div class="axis-hint hint-n lit" id="lHintN">FWD</div>
      <div class="axis-hint hint-s lit" id="lHintS">REV</div>
      <div class="axis-hint hint-w" id="lHintW">L</div>
      <div class="axis-hint hint-e" id="lHintE">R</div>
      <svg class="vec-svg" viewBox="0 0 100 100">
        <line id="leftVec" x1="50" y1="50" x2="50" y2="50" stroke="#22d3ee" stroke-width="2.5" stroke-linecap="round" opacity="0.65"/>
      </svg>
      <div class="knob" id="leftKnob"></div>
    </div>
    <div class="stick-val" id="leftVal">Y: 0% &nbsp; X: 0%</div>
  </div>

  <!-- Center Telemetry & Console Controls -->
  <div class="center">
    <div class="state-row">
      <span class="badge dis" id="balBadge">WAITING</span>
      <div class="batt">
        <span id="vbTxt">--.-V</span>
        <div class="batt-bar"><div class="batt-fill" id="vbFill"></div></div>
      </div>
    </div>

    <div class="horizon-box">
      <div class="h-top"><span>PITCH BALANCE</span><span class="h-val" id="thTxt">0.0&deg;</span></div>
      <div class="h-track">
        <div class="h-safe"></div>
        <div class="h-center"></div>
        <div class="h-needle" id="thNeedle"></div>
      </div>
    </div>

    <div class="trio">
      <div class="stat"><div class="k">SPEED</div><div class="v" id="velTxt">0.00</div></div>
      <div class="stat"><div class="k">YAW</div><div class="v" id="yawTxt">0&deg;</div></div>
      <div class="stat"><div class="k">MOTOR</div><div class="v" id="uTxt">0.0V</div></div>
    </div>

    <div>
      <div class="seg-lbl">STICK LAYOUT</div>
      <div class="seg" id="modeSeg">
        <button data-mode="twin" class="on">TWIN</button>
        <button data-mode="trig">TRIGGERS</button>
        <button data-mode="arcade">1-STICK</button>
      </div>
    </div>

    <div>
      <div class="seg-lbl">SPEED CAP</div>
      <div class="seg" id="spdSeg">
        <button data-spd="0.45">SLOW 45%</button>
        <button data-spd="0.75" class="on">MED 75%</button>
        <button data-spd="1.00">MAX 100%</button>
      </div>
    </div>

    <button class="stop-btn" id="stopBtn">HOLD / E-STOP</button>
  </div>

  <!-- Right Analog Thumbstick Grip -->
  <div class="grip right" id="rightGrip">
    <div class="stick-title" id="rightTitle">STEER (LEFT / RIGHT)</div>
    <div class="well" id="rightWell">
      <div class="dz-ring"></div>
      <div class="axis-hint hint-n" id="rHintN">FWD</div>
      <div class="axis-hint hint-s" id="rHintS">REV</div>
      <div class="axis-hint hint-w lit" id="rHintW">&larr; L</div>
      <div class="axis-hint hint-e lit" id="rHintE">R &rarr;</div>
      <svg class="vec-svg" viewBox="0 0 100 100">
        <line id="rightVec" x1="50" y1="50" x2="50" y2="50" stroke="#22d3ee" stroke-width="2.5" stroke-linecap="round" opacity="0.65"/>
      </svg>
      <div class="knob" id="rightKnob"></div>
    </div>
    <div class="stick-val" id="rightVal">X: 0% &nbsp; Y: 0%</div>
  </div>
</div>

<script>
(() => {
  const DZ = 0.07;
  const clamp = (v, lo, hi) => v < lo ? lo : (v > hi ? hi : v);
  const shape = (v) => {
    const a = Math.abs(v);
    if (a <= DZ) return 0;
    const m = (a - DZ) / (1 - DZ);
    return Math.sign(v) * (0.65 * m + 0.35 * m * m * m);
  };
  const buzz = (ms) => { try { if (navigator.vibrate) navigator.vibrate(ms); } catch (_) {} };

  let mode = localStorage.getItem('bb_mode') || 'twin';
  let speedCap = parseFloat(localStorage.getItem('bb_spd') || '0.75');
  if (!['twin','trig','arcade'].includes(mode)) mode = 'twin';
  if (![0.45,0.75,1.0].includes(speedCap)) speedCap = 0.75;

  const touch = { lx:0, ly:0, rx:0, ry:0, lt:0, rt:0 };
  const keys = new Set();
  let ws = null, wsOpen = false, lastPong = 0, lastPingSent = 0;
  let lastCmdStr = '', lastSendMs = 0, wakeLock = null;
  let prevLb = false, prevRb = false;

  const $ = (id) => document.getElementById(id);
  const wsDot = $('wsDot'), wsTxt = $('wsTxt'), pingTxt = $('pingTxt'), padBadge = $('padBadge');
  const balBadge = $('balBadge'), vbTxt = $('vbTxt'), vbFill = $('vbFill');
  const thTxt = $('thTxt'), thNeedle = $('thNeedle'), velTxt = $('velTxt'), yawTxt = $('yawTxt'), uTxt = $('uTxt');
  const ltPad = $('ltPad'), ltFill = $('ltFill'), ltPct = $('ltPct');
  const rtPad = $('rtPad'), rtFill = $('rtFill'), rtPct = $('rtPct');

  // --- Mode & Speed UI ---
  function applyModeUI() {
    document.querySelectorAll('#modeSeg button').forEach(b => b.classList.toggle('on', b.dataset.mode === mode));
    document.querySelectorAll('#spdSeg button').forEach(b => b.classList.toggle('on', Math.abs(parseFloat(b.dataset.spd) - speedCap) < 0.01));
    const setLit = (id, on) => $(id).classList.toggle('lit', on);
    if (mode === 'twin') {
      $('leftTitle').textContent = 'DRIVE (FWD / REV)';
      $('rightTitle').textContent = 'STEER (LEFT / RIGHT)';
      setLit('lHintN', true);  setLit('lHintS', true);  setLit('lHintW', false); setLit('lHintE', false);
      setLit('rHintN', false); setLit('rHintS', false); setLit('rHintW', true);  setLit('rHintE', true);
    } else if (mode === 'trig') {
      $('leftTitle').textContent = 'STEER (LEFT / RIGHT)';
      $('rightTitle').textContent = 'AUX THROTTLE (Y)';
      setLit('lHintN', false); setLit('lHintS', false); setLit('lHintW', true);  setLit('lHintE', true);
      setLit('rHintN', true);  setLit('rHintS', true);  setLit('rHintW', false); setLit('rHintE', false);
    } else {
      $('leftTitle').textContent = 'ARCADE (DRIVE + STEER)';
      $('rightTitle').textContent = 'FINE STEER (X)';
      setLit('lHintN', true);  setLit('lHintS', true);  setLit('lHintW', true);  setLit('lHintE', true);
      setLit('rHintN', false); setLit('rHintS', false); setLit('rHintW', true);  setLit('rHintE', true);
    }
  }
  document.querySelectorAll('#modeSeg button').forEach(b => b.addEventListener('pointerdown', (e) => {
    e.stopPropagation(); mode = b.dataset.mode; localStorage.setItem('bb_mode', mode); buzz(12); applyModeUI();
  }));
  document.querySelectorAll('#spdSeg button').forEach(b => b.addEventListener('pointerdown', (e) => {
    e.stopPropagation(); speedCap = parseFloat(b.dataset.spd); localStorage.setItem('bb_spd', String(speedCap)); buzz(12); applyModeUI();
  }));
  applyModeUI();

  // --- Fullscreen + WakeLock ---
  async function requestWake() {
    try { if ('wakeLock' in navigator && !wakeLock) wakeLock = await navigator.wakeLock.request('screen'); } catch (_) {}
  }
  $('fsBtn').addEventListener('click', async () => {
    buzz(15);
    try {
      if (!document.fullscreenElement) {
        await document.documentElement.requestFullscreen();
        if (screen.orientation && screen.orientation.lock) { try { await screen.orientation.lock('landscape'); } catch (_) {} }
      } else {
        await document.exitFullscreen();
      }
    } catch (_) {}
    requestWake();
  });

  // --- Multi-Touch Analog Thumbstick Factory ---
  function bindStick(gripEl, wellEl, knobEl, vecEl, valEl, onChange) {
    let pid = null, wasActive = false;
    const render = (nx, ny, active) => {
      const r = wellEl.clientWidth * 0.36;
      knobEl.style.transform = `translate3d(${(nx * r).toFixed(1)}px,${(-ny * r).toFixed(1)}px,0)`;
      vecEl.setAttribute('x2', (50 + nx * 38).toFixed(1));
      vecEl.setAttribute('y2', (50 - ny * 38).toFixed(1));
      wellEl.classList.toggle('active', active);
      valEl.textContent = `X: ${Math.round(nx * 100)}%   Y: ${Math.round(ny * 100)}%`;
    };
    const updateFromEvent = (e) => {
      const rect = wellEl.getBoundingClientRect();
      const cx = rect.left + rect.width * 0.5;
      const cy = rect.top + rect.height * 0.5;
      const maxR = rect.width * 0.38;
      let dx = (e.clientX - cx) / maxR;
      let dy = (cy - e.clientY) / maxR; // +Y is UP
      const mag = Math.hypot(dx, dy);
      if (mag > 1) { dx /= mag; dy /= mag; }
      const outOfDz = mag > DZ;
      if (outOfDz && !wasActive) buzz(10);
      wasActive = outOfDz;
      onChange(dx, dy);
      render(dx, dy, true);
    };
    gripEl.addEventListener('pointerdown', (e) => {
      if (pid !== null) return;
      pid = e.pointerId;
      gripEl.setPointerCapture(pid);
      requestWake();
      updateFromEvent(e);
    });
    gripEl.addEventListener('pointermove', (e) => { if (e.pointerId === pid) updateFromEvent(e); });
    const release = (e) => {
      if (e.pointerId !== pid) return;
      pid = null; wasActive = false;
      onChange(0, 0);
      render(0, 0, false);
      sendControl(true);
    };
    gripEl.addEventListener('pointerup', release);
    gripEl.addEventListener('pointercancel', release);
    return { render, reset: () => { pid = null; wasActive = false; onChange(0, 0); render(0, 0, false); } };
  }

  const leftStick = bindStick($('leftGrip'), $('leftWell'), $('leftKnob'), $('leftVec'), $('leftVal'), (x, y) => { touch.lx = x; touch.ly = y; });
  const rightStick = bindStick($('rightGrip'), $('rightWell'), $('rightKnob'), $('rightVec'), $('rightVal'), (x, y) => { touch.rx = x; touch.ry = y; });

  // --- Multi-Touch Progressive Analog Shoulder Triggers (LT / RT) ---
  function bindTrigger(el, fillEl, pctEl, invertX, onChange) {
    let pid = null;
    const render = (v, active) => {
      fillEl.style.width = `${(v * 100).toFixed(0)}%`;
      pctEl.textContent = `${Math.round(v * 100)}%`;
      el.classList.toggle('active', active || v > 0.02);
    };
    const updateFromEvent = (e) => {
      const r = el.getBoundingClientRect();
      let frac = (e.clientX - r.left) / r.width;
      if (invertX) frac = 1 - frac; // LT fills right-to-left (outer edge = 100%)
      // Gentle floor 0.20 so quick press feels immediate, drag outward to 1.00
      const v = clamp(0.15 + 0.85 * clamp(frac, 0, 1), 0, 1);
      onChange(v);
      render(v, true);
    };
    el.addEventListener('pointerdown', (e) => {
      if (pid !== null) return;
      pid = e.pointerId;
      el.setPointerCapture(pid);
      buzz(10); requestWake();
      updateFromEvent(e);
    });
    el.addEventListener('pointermove', (e) => { if (e.pointerId === pid) updateFromEvent(e); });
    const release = (e) => {
      if (e.pointerId !== pid) return;
      pid = null;
      onChange(0);
      render(0, false);
      sendControl(true);
    };
    el.addEventListener('pointerup', release);
    el.addEventListener('pointercancel', release);
    return { render, reset: () => { pid = null; onChange(0); render(0, false); } };
  }

  const ltCtrl = bindTrigger(ltPad, ltFill, ltPct, true, (v) => { touch.lt = v; });
  const rtCtrl = bindTrigger(rtPad, rtFill, rtPct, false, (v) => { touch.rt = v; });

  // --- E-STOP / Hold Spot ---
  function emergencyStop() {
    buzz(30);
    keys.clear();
    leftStick.reset(); rightStick.reset();
    ltCtrl.reset(); rtCtrl.reset();
    $('stopBtn').classList.add('hit');
    setTimeout(() => $('stopBtn').classList.remove('hit'), 160);
    if (ws && ws.readyState === 1) ws.send('S');
    lastCmdStr = 'C,0.000,0.000';
  }
  $('stopBtn').addEventListener('pointerdown', (e) => { e.stopPropagation(); emergencyStop(); });

  // --- Keyboard Support (Laptop / Desktop) ---
  window.addEventListener('keydown', (e) => {
    if (e.repeat) return;
    const k = e.key.toLowerCase();
    if (k === ' ') { e.preventDefault(); emergencyStop(); return; }
    if (k === '1') { speedCap = 0.45; localStorage.setItem('bb_spd','0.45'); applyModeUI(); return; }
    if (k === '2') { speedCap = 0.75; localStorage.setItem('bb_spd','0.75'); applyModeUI(); return; }
    if (k === '3') { speedCap = 1.00; localStorage.setItem('bb_spd','1.00'); applyModeUI(); return; }
    if (['w','a','s','d','arrowup','arrowdown','arrowleft','arrowright'].includes(k)) {
      e.preventDefault(); keys.add(k);
    }
  });
  window.addEventListener('keyup', (e) => { keys.delete(e.key.toLowerCase()); });

  // --- Physical HTML5 Gamepad API Passthrough ---
  function readHardwareGamepad() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    let gp = null;
    for (let i = 0; i < pads.length; i++) { if (pads[i] && pads[i].connected) { gp = pads[i]; break; } }
    padBadge.classList.toggle('on', !!gp);
    if (!gp) return null;

    // LB / RB step speed limit
    const lb = !!(gp.buttons[4] && gp.buttons[4].pressed);
    const rb = !!(gp.buttons[5] && gp.buttons[5].pressed);
    const speeds = [0.45, 0.75, 1.0];
    let si = speeds.findIndex(s => Math.abs(s - speedCap) < 0.01);
    if (si < 0) si = 1;
    if (lb && !prevLb && si > 0) { speedCap = speeds[si - 1]; applyModeUI(); }
    if (rb && !prevRb && si < 2) { speedCap = speeds[si + 1]; applyModeUI(); }
    prevLb = lb; prevRb = rb;

    if (gp.buttons[1] && gp.buttons[1].pressed) return { stop:true, v:0, y:0, lx:0, ly:0, rx:0, ry:0, lt:0, rt:0 };

    const lt = gp.buttons[6] ? gp.buttons[6].value : 0;
    const rt = gp.buttons[7] ? gp.buttons[7].value : 0;
    const lx = gp.axes[0] || 0;
    const ly = -(gp.axes[1] || 0);
    const rx = gp.axes[2] || 0;
    const ry = -(gp.axes[3] || 0);

    let vRaw = rt - lt;
    if (Math.abs(vRaw) < DZ) vRaw = (Math.abs(ly) > Math.abs(ry)) ? ly : ry;
    const steerRaw = (Math.abs(lx) > Math.abs(rx)) ? lx : rx;
    return { stop:false, v:shape(vRaw), y:-shape(steerRaw), lx, ly, rx, ry, lt, rt };
  }

  // --- Fuse All Inputs -> Normalized [vel, yaw] ---
  function computeCommand() {
    const hw = readHardwareGamepad();
    if (hw && hw.stop) { emergencyStop(); return { v:0, y:0 }; }

    // Touch command by active layout + always-live LT/RT triggers
    let tv = touch.rt - touch.lt;
    let ty = 0;
    if (mode === 'twin') {
      if (Math.abs(tv) < 0.01) tv = shape(touch.ly);
      ty = -shape(touch.rx);
    } else if (mode === 'trig') {
      if (Math.abs(tv) < 0.01) tv = shape(touch.ry);
      ty = -shape(touch.lx);
    } else {
      if (Math.abs(tv) < 0.01) tv = shape(touch.ly);
      ty = -shape(Math.abs(touch.rx) > DZ ? touch.rx : touch.lx);
    }

    // Keyboard input
    let kv = 0, ky = 0;
    if (keys.has('w') || keys.has('arrowup')) kv += 1;
    if (keys.has('s') || keys.has('arrowdown')) kv -= 1;
    if (keys.has('a') || keys.has('arrowleft')) ky += 1;
    if (keys.has('d') || keys.has('arrowright')) ky -= 1;

    // Priority: active touch > physical gamepad > keyboard
    let v = 0, y = 0;
    const touchActive = (Math.abs(tv) > 0 || Math.abs(ty) > 0);
    if (touchActive) {
      v = tv; y = ty;
    } else if (hw && (Math.abs(hw.v) > 0 || Math.abs(hw.y) > 0)) {
      v = hw.v; y = hw.y;
      leftStick.render(hw.lx, hw.ly, Math.hypot(hw.lx, hw.ly) > DZ);
      rightStick.render(hw.rx, hw.ry, Math.hypot(hw.rx, hw.ry) > DZ);
      ltCtrl.render(hw.lt, hw.lt > 0.04);
      rtCtrl.render(hw.rt, hw.rt > 0.04);
    } else if (kv !== 0 || ky !== 0) {
      v = kv; y = ky;
    }

    return { v: clamp(v * speedCap, -1, 1), y: clamp(y, -1, 1) };
  }

  // --- WebSocket Connection & Auto-Reconnect ---
  function setWsState(state) {
    wsOpen = (state === 'ok');
    wsDot.className = 'dot' + (state === 'ok' ? ' ok' : (state === 'err' ? ' err' : ''));
    wsTxt.textContent = state === 'ok' ? 'LIVE' : (state === 'err' ? 'OFFLINE' : 'SYNC...');
  }

  function connectWs() {
    if (ws && (ws.readyState === 0 || ws.readyState === 1)) return;
    setWsState('wait');
    try {
      ws = new WebSocket(`ws://${location.host}/ws`);
    } catch (_) {
      setWsState('err');
      setTimeout(connectWs, 1000);
      return;
    }
    ws.onopen = () => {
      setWsState('ok');
      lastPong = performance.now();
      ws.send('P,' + Math.round(lastPong));
    };
    ws.onclose = () => { setWsState('err'); setTimeout(connectWs, 900); };
    ws.onerror = () => { try { ws.close(); } catch (_) {} };
    ws.onmessage = (ev) => {
      const msg = ev.data;
      if (typeof msg !== 'string') return;
      if (msg.startsWith('K,')) {
        const t0 = parseFloat(msg.slice(2));
        const now = performance.now();
        lastPong = now;
        if (!isNaN(t0)) pingTxt.textContent = Math.max(1, Math.round(now - t0)) + 'ms';
        return;
      }
      if (msg.charCodeAt(0) === 123) { // '{' JSON telemetry
        try {
          const d = JSON.parse(msg);
          lastPong = performance.now();
          thTxt.textContent = (d.th >= 0 ? '+' : '') + d.th.toFixed(1) + '\u00B0';
          const px = clamp(d.th / 35, -1, 1) * 44;
          thNeedle.style.transform = `translate3d(${px.toFixed(1)}px,0,0)`;
          thNeedle.style.background = Math.abs(d.th) > 15 ? 'var(--amber)' : 'var(--cyan)';
          velTxt.textContent = (d.v >= 0 ? '+' : '') + d.v.toFixed(2);
          yawTxt.textContent = Math.round(d.y) + '\u00B0';
          uTxt.textContent = d.u.toFixed(1) + 'V';
          vbTxt.textContent = d.vb.toFixed(2) + 'V';
          const bPct = clamp((d.vb - 9.9) / (12.6 - 9.9) * 100, 0, 100);
          vbFill.style.width = bPct.toFixed(0) + '%';
          vbFill.style.background = d.vb < 10.4 ? 'var(--red)' : (d.vb < 11.0 ? 'var(--amber)' : 'var(--green)');
          if (d.lb) { balBadge.className = 'badge low'; balBadge.textContent = 'LOW BATT'; }
          else if (d.bal) { balBadge.className = 'badge bal'; balBadge.textContent = 'BALANCING'; }
          else { balBadge.className = 'badge dis'; balBadge.textContent = 'DISARMED'; }
        } catch (_) {}
      }
    };
  }

  function sendControl(force) {
    if (!wsOpen || !ws || ws.readyState !== 1) return;
    const now = performance.now();
    const cmd = computeCommand();
    const str = `C,${cmd.v.toFixed(3)},${cmd.y.toFixed(3)}`;
    const active = (Math.abs(cmd.v) > 0.001 || Math.abs(cmd.y) > 0.001);
    if (force || str !== lastCmdStr || (active && now - lastSendMs >= 30)) {
      ws.send(str);
      lastCmdStr = str;
      lastSendMs = now;
    }
    if (now - lastPingSent >= 500) {
      ws.send('P,' + Math.round(now));
      lastPingSent = now;
    }
    if (lastPong > 0 && now - lastPong > 2500) {
      try { ws.close(); } catch (_) {}
    }
  }

  // 33 Hz real-time WebSocket loop + instant zeroing on app switch/sleep
  setInterval(() => sendControl(false), 30);
  document.addEventListener('visibilitychange', () => { if (document.hidden) emergencyStop(); });
  window.addEventListener('blur', emergencyStop);
  window.addEventListener('pagehide', emergencyStop);
  connectWs();
})();
</script>
</body>
</html>
)HTML";
