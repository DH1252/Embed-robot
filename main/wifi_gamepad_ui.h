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
/* Mobile-First Parameter Tuning Screen */
.cfg-ov{
  position:fixed;inset:0;z-index:50;display:none;
  background:rgba(5,8,14,.82);backdrop-filter:blur(4px);
  justify-content:flex-end;align-items:stretch;
  touch-action:auto;
}
.cfg-ov.open{display:flex}
.cfg-panel{
  width:min(680px,100vw);height:100dvh;background:var(--bg);
  border-left:1px solid var(--edge);display:flex;flex-direction:column;
  box-shadow:-12px 0 36px rgba(0,0,0,.75);overflow:hidden;
}
@media (max-width:680px){.cfg-panel{width:100vw;border-left:none}}
.cfg-hdr{
  padding:max(6px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) 6px max(10px,env(safe-area-inset-left));
  background:var(--panel);border-bottom:1px solid var(--edge);
  display:flex;flex-direction:column;gap:6px;flex-shrink:0;
}
.cfg-top{display:flex;align-items:center;justify-content:space-between;gap:6px}
.cfg-title{font-size:12px;font-weight:800;letter-spacing:.08em;display:flex;align-items:center;gap:6px;white-space:nowrap}
.cfg-st{
  font-size:10px;font-weight:800;padding:2px 6px;border-radius:6px;
  background:#1f293d;color:var(--muted);border:1px solid var(--edge);
}
.cfg-st.ok{background:rgba(34,197,94,.16);color:var(--green);border-color:rgba(34,197,94,.45)}
.cfg-st.mod{background:rgba(245,158,11,.16);color:var(--amber);border-color:rgba(245,158,11,.45)}
.cfg-st.err{background:rgba(239,68,68,.2);color:var(--red);border-color:rgba(239,68,68,.55)}
.cfg-tel{
  display:flex;align-items:center;gap:8px;font-size:11px;font-weight:700;
  font-variant-numeric:tabular-nums;color:var(--text);
  background:var(--well);border:1px solid #202a3d;border-radius:8px;padding:4px 8px;
  overflow:hidden;white-space:nowrap;
}
.cfg-tel .tdot{width:7px;height:7px;border-radius:50%;background:var(--amber);flex-shrink:0}
.cfg-tel .tdot.bal{background:var(--green);box-shadow:0 0 6px var(--green)}
.cfg-tel .tdot.low{background:var(--red);box-shadow:0 0 6px var(--red)}
.cfg-tel span{color:var(--muted);font-weight:600;margin-right:2px}
.cfg-close{
  background:#1d2536;border:1px solid var(--edge);color:var(--text);
  border-radius:9px;min-width:36px;height:34px;font-size:15px;font-weight:700;
  display:grid;place-items:center;cursor:pointer;flex-shrink:0;
}
.cfg-tabs{
  display:flex;gap:5px;overflow-x:auto;scrollbar-width:none;-webkit-overflow-scrolling:touch;
  padding-bottom:1px;touch-action:pan-x;
}
.cfg-tabs::-webkit-scrollbar{display:none}
.cfg-tab{
  flex:0 0 auto;background:var(--well);border:1px solid #222d42;color:var(--muted);
  border-radius:999px;padding:6px 11px;font-size:12px;font-weight:700;cursor:pointer;
  white-space:nowrap;
}
.cfg-tab.on{
  background:rgba(34,211,238,.18);border-color:rgba(34,211,238,.6);color:#fff;
}
.cfg-scroll{
  flex:1;overflow-y:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;
  padding:8px max(10px,env(safe-area-inset-right)) 14px max(10px,env(safe-area-inset-left));
  display:flex;flex-direction:column;gap:8px;touch-action:pan-y;
}
.cfg-tools{
  background:var(--panel);border:1px solid var(--edge);border-radius:12px;
  padding:8px;display:flex;flex-direction:column;gap:7px;
}
.cfg-bar{display:flex;gap:6px;align-items:center;flex-wrap:wrap}
.cfg-search{
  flex:1;min-width:140px;background:var(--well);border:1px solid var(--edge);border-radius:9px;
  color:var(--text);padding:7px 10px;font-size:16px;line-height:1.2;outline:none;
  user-select:text;-webkit-user-select:text;
}
.cfg-search:focus{border-color:var(--cyan)}
.cfg-pill-tog{
  display:inline-flex;align-items:center;gap:5px;background:var(--well);
  border:1px solid var(--edge);border-radius:9px;padding:7px 9px;
  font-size:12px;font-weight:700;color:var(--muted);cursor:pointer;white-space:nowrap;
}
.cfg-pill-tog.on{border-color:rgba(34,211,238,.55);color:var(--cyan);background:rgba(34,211,238,.1)}
.cfg-live{
  background:var(--well);border:1px solid #202a3d;border-radius:9px;padding:6px 8px;
  font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:11px;
  color:var(--cyan);display:flex;flex-wrap:wrap;gap:4px 10px;justify-content:space-between;
}
.cfg-live span{color:var(--muted)}
.cfg-live b{color:var(--text);font-weight:700}
.cfg-acts{display:flex;flex-wrap:wrap;gap:5px}
.cfg-btn{
  background:#1d2536;border:1px solid var(--edge);color:var(--text);
  border-radius:9px;padding:7px 10px;font-size:12px;font-weight:700;cursor:pointer;
  min-height:34px;
}
.cfg-btn:active{transform:scale(.96)}
.cfg-btn.warn{background:rgba(239,68,68,.15);border-color:rgba(239,68,68,.45);color:#fca5a5}
.cfg-sec-hdr{
  font-size:11px;font-weight:800;letter-spacing:.08em;color:var(--muted);
  text-transform:uppercase;padding:4px 2px 0;grid-column:1/-1;
}
.cfg-grid{
  display:grid;grid-template-columns:repeat(auto-fill,minmax(265px,1fr));gap:8px;
}
.p-card{
  background:var(--panel);border:1.5px solid #202a3d;border-radius:12px;padding:9px 10px;
  display:flex;flex-direction:column;gap:7px;touch-action:pan-y;
}
.p-card.dirty{border-color:var(--amber);box-shadow:0 0 0 1px rgba(245,158,11,.25)}
.p-head{display:flex;justify-content:space-between;align-items:flex-start;gap:6px}
.p-lbl{font-size:13px;font-weight:700;color:var(--text);line-height:1.2}
.p-meta{display:flex;align-items:center;gap:5px;flex-shrink:0}
.p-key{font-family:ui-monospace,Consolas,monospace;font-size:10px;color:var(--muted)}
.p-unit{
  font-size:10px;font-weight:700;color:var(--cyan);background:rgba(34,211,238,.1);
  border-radius:5px;padding:1px 5px;
}
.p-step-row{display:flex;align-items:center;gap:6px}
.p-step{
  width:42px;height:40px;border-radius:10px;border:1px solid #2b3852;
  background:linear-gradient(180deg,#202a3f,#151c2b);color:#fff;
  font-size:20px;font-weight:700;line-height:1;display:grid;place-items:center;
  cursor:pointer;flex-shrink:0;touch-action:manipulation;
}
.p-step:active{background:#2a3a58;border-color:var(--cyan);transform:scale(.95)}
.p-num{
  flex:1;min-width:0;height:40px;background:var(--well);border:1.5px solid var(--edge);
  border-radius:10px;color:#fff;padding:0 10px;font-size:16px;font-weight:700;
  font-variant-numeric:tabular-nums;text-align:center;outline:none;
  user-select:text;-webkit-user-select:text;
}
.p-num:focus{border-color:var(--cyan)}
.p-rng-wrap{display:none;padding:2px 0 0}
.cfg-panel.show-sliders .p-rng-wrap{display:block}
.p-rng{
  width:100%;height:30px;margin:0;-webkit-appearance:none;appearance:none;
  background:transparent;cursor:pointer;touch-action:pan-x;
}
.p-rng::-webkit-slider-runnable-track{height:6px;border-radius:3px;background:#243047}
.p-rng::-webkit-slider-thumb{
  -webkit-appearance:none;appearance:none;width:26px;height:26px;border-radius:50%;
  background:var(--cyan);border:2px solid #0b101b;margin-top:-10px;
  box-shadow:0 2px 8px rgba(0,0,0,.6);
}
.p-rng::-moz-range-track{height:6px;border-radius:3px;background:#243047}
.p-rng::-moz-range-thumb{
  width:26px;height:26px;border-radius:50%;background:var(--cyan);border:2px solid #0b101b;
}
.cfg-foot{
  padding:8px max(10px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left));
  background:var(--panel);border-top:1px solid var(--edge);
  display:grid;grid-template-columns:1fr 1fr auto;gap:7px;flex-shrink:0;
}
.foot-btn{
  height:42px;border-radius:11px;border:1.5px solid var(--edge);
  background:#1d2536;color:var(--text);font-size:13px;font-weight:800;
  letter-spacing:.04em;cursor:pointer;padding:0 12px;touch-action:manipulation;
}
.foot-btn:active{transform:scale(.97)}
.foot-btn.pri{background:rgba(34,211,238,.18);border-color:rgba(34,211,238,.6);color:var(--cyan)}
.foot-btn.pri.pend{background:var(--cyan);color:#06121a}
.foot-btn.save{background:rgba(34,197,94,.18);border-color:rgba(34,197,94,.55);color:var(--green)}
.foot-btn.stop{background:linear-gradient(180deg,#7f1d1d,#450a0a);border-color:rgba(239,68,68,.65);color:#fecaca;padding:0 16px}
.foot-btn.stop:active{background:var(--red);color:#fff}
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
      <button class="icon-btn" id="cfgBtn" title="Configure Parameters">&#x2699;</button>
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

<!-- Parameter Configuration Screen -->
<div class="cfg-ov" id="cfgOv">
  <div class="cfg-panel" id="cfgPanel">
    <div class="cfg-hdr">
      <div class="cfg-top">
        <div class="cfg-title">TUNE <span class="cfg-st" id="cfgSt">IDLE</span></div>
        <div class="cfg-tel">
          <span class="tdot" id="cfgBalDot"></span>
          <div><span>th</span><b id="cfgTh">0.0&deg;</b></div>
          <div><span>y</span><b id="cfgYaw">0&deg;</b></div>
          <div><span>u</span><b id="cfgU">0.0V</b></div>
        </div>
        <button class="cfg-close" id="cfgClose" title="Close">&#x2715;</button>
      </div>
      <div class="cfg-tabs" id="cfgTabs"></div>
    </div>
    <div class="cfg-scroll" id="cfgScroll">
      <div class="cfg-tools">
        <div class="cfg-bar">
          <input class="cfg-search" id="cfgSearch" type="search" placeholder="Search 72 params...">
          <button class="cfg-pill-tog on" id="togAuto" type="button">Auto</button>
          <button class="cfg-pill-tog" id="togSliders" type="button">Sliders</button>
        </div>
        <div class="cfg-live">
          <div>K=<b id="cfgK">--</b></div>
          <div><span>lk:</span><b id="cfgLk">--</b> <span>bY:</span><b id="cfgBy">--</b> <span>bP:</span><b id="cfgBp">--</b></div>
        </div>
        <div class="cfg-acts">
          <button class="cfg-btn" id="actStand" type="button">Standstill</button>
          <button class="cfg-btn" id="actBal" type="button">Balanced</button>
          <button class="cfg-btn" id="actZeroY" type="button">Zero Yaw</button>
          <button class="cfg-btn" id="actRstLk" type="button">Reset Leak</button>
          <button class="cfg-btn warn" id="actReset" type="button">Defaults</button>
        </div>
      </div>
      <div class="cfg-grid" id="cfgGrid"></div>
    </div>
    <div class="cfg-foot">
      <button class="foot-btn pri" id="actApply" type="button">Apply</button>
      <button class="foot-btn save" id="actSave" type="button">Save NVS</button>
      <button class="foot-btn stop" id="cfgStop" type="button">STOP</button>
    </div>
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
  let cfgOpen = false;
  window.addEventListener('keydown', (e) => {
    const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : '';
    if (tag === 'input' || tag === 'textarea' || tag === 'select') return;
    if (e.key === 'Escape' && cfgOpen) { closeCfg(); return; }
    if (cfgOpen) return;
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
          if (cfgOpen) {
            cfgTh.textContent = (d.th >= 0 ? '+' : '') + d.th.toFixed(1) + '\u00B0';
            cfgYaw.textContent = Math.round(d.y) + '\u00B0';
            cfgU.textContent = d.u.toFixed(1) + 'V';
            cfgBalDot.className = 'tdot' + (d.lb ? ' low' : (d.bal ? ' bal' : ''));
          }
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

  // --- Mobile-First Live Parameter Config Screen ---
  const QUICK_KEYS = new Set([
    'theta_offset_deg','q_pos','q_theta','q_int_pos','r_weight',
    'deadband_duty','u_deadband_min','max_speed',
    'kp_yaw_hold','ki_yaw_hold','kd_yaw_hold','yaw_enc_weight',
    'emf_comp_frac','r_motor'
  ]);
  // [key, label, min, max, step, unit]
  const PARAM_GROUPS = [
    { id: 'lqi', tab: 'LQI', name: 'LQI Balance Weights (recomputes K)', items: [
      ['q_pos',       'Q Position',       0.1,  1500, 5,     ''],
      ['q_vel',       'Q Velocity',       0.1,  200,  0.5,   ''],
      ['q_theta',     'Q Pitch Angle',    1,    2000, 10,    ''],
      ['q_theta_dot', 'Q Pitch Rate',     0.01, 50,   0.1,   ''],
      ['q_int_pos',   'Q Pos Integral',   0,    500,  2,     ''],
      ['r_weight',    'R Control Effort', 0.1,  50,   0.5,   ''],
      ['max_pos_int', 'Max Pos Integral', 0,    15,   0.1,   'm*s'],
    ]},
    { id: 'bal', tab: 'Balance', name: 'Balance Setpoint, Tilt Priority & Deadband', items: [
      ['theta_offset_deg',    'Pitch Zero Offset',   -15,  15,   0.05,  'deg'],
      ['tilt_cutoff_deg',     'Fall Cutoff Angle',    15,  65,   1.0,   'deg'],
      ['reengage_tilt_deg',   'Re-arm Upright Angle', 2,   25,   0.5,   'deg'],
      ['tilt_prio_start_deg', 'Tilt Priority Start',  1,   30,   0.5,   'deg'],
      ['tilt_prio_full_deg',  'Tilt Priority Full',   5,   50,   0.5,   'deg'],
      ['deadband_duty',       'Deadband Bias Duty',   0,   0.15, 0.002, 'duty'],
      ['u_deadband_min',      'Deadband Ramp Window', 0.05,2.5,  0.05,  'V'],
    ]},
    { id: 'drv', tab: 'Drive', name: 'Drive, Braking & Position Hold', items: [
      ['max_speed',           'Max Linear Speed',     0.05, 0.80, 0.01,  'm/s'],
      ['max_accel',           'Max Linear Accel',     0.05, 2.0,  0.05,  'm/s2'],
      ['max_pos_lag',         'Max Position Error',   0.02, 0.60, 0.01,  'm'],
      ['max_vel_fb',          'Max Velocity FB Cap',  0.05, 0.80, 0.01,  'm/s'],
      ['pos_int_vel_gate',    'PosInt Velocity Gate', 0.005,0.20, 0.005, 'm/s'],
      ['pos_int_drive_decay', 'PosInt Drive Decay',   0.95, 1.0,  0.001, '/tick'],
      ['stop_settle_vel',     'Stop Settle Velocity', 0.005,0.15, 0.005, 'm/s'],
      ['stop_shove_dv',       'Stop Shove dV Trigger',0.005,0.20, 0.005, 'm/s'],
      ['stop_settle_ticks',   'Stop Settle Max Ticks',10,   400,  5,     'ticks'],
    ]},
    { id: 'yaw', tab: 'Yaw', name: 'Yaw Control & Yaw Estimator', items: [
      ['max_yaw_rads',      'Max Yaw Rate',          0.2,  4.0,   0.05,   'rad/s'],
      ['kp_yaw_rate',       'Yaw Rate Kp',           0,    10,    0.1,    ''],
      ['ki_yaw_rate',       'Yaw Rate Ki',           0,    20,    0.2,    ''],
      ['kp_yaw_hold',       'Yaw Hold Kp',           0,    15,    0.2,    ''],
      ['ki_yaw_hold',       'Yaw Hold Ki',           0,    20,    0.2,    ''],
      ['kd_yaw_hold',       'Yaw Hold Kd',           0,    3,     0.05,   ''],
      ['max_yaw_volts',     'Max Yaw Voltage',       0.5,  7.0,   0.1,    'V'],
      ['max_yaw_int',       'Yaw Turn Int Clamp',    0,    6.0,   0.1,    'rad'],
      ['max_yaw_hold_int',  'Yaw Hold Int Clamp',    0,    3.0,   0.05,   'rad*s'],
      ['yaw_enc_weight',    'Enc-Delta Fusion Wt',   0,    1.0,   0.05,   ''],
      ['yaw_enc_vel_max',   'Enc Fusion Vel Fade',   0.02, 0.50,  0.01,   'm/s'],
      ['yaw_enc_tdot_max',  'Enc Fusion tDot Fade',  0.05, 2.0,   0.05,   'rad/s'],
      ['yaw_kf_q_bias',     'Yaw ZUPT Q_bias',       0,    1e-5,  1e-8,   ''],
      ['yaw_zupt_r_rate',   'Yaw ZUPT R_rate',       0.001,0.5,   0.005,  ''],
      ['yaw_zupt_ticks',    'Yaw ZUPT Still Ticks',  10,   400,   10,     'ticks'],
      ['yaw_zupt_tdot_max', 'Yaw ZUPT Max tDot',     0.01, 0.30,  0.01,   'rad/s'],
      ['yaw_zupt_gyro_max', 'Yaw ZUPT Max Gyro',     0.01, 0.30,  0.01,   'rad/s'],
    ]},
    { id: 'flt', tab: 'Filters', name: 'IMU Biquads & Kalman Filters', items: [
      ['acc_lpf_hz',        'Accel LPF Cutoff',     5,     180,   2,      'Hz'],
      ['gyr_lpf_hz',        'Gyro LPF Cutoff',      10,    220,   2,      'Hz'],
      ['att_q_angle',       'Att KF Q_angle',       1e-7,  1e-3,  1e-5,   ''],
      ['att_q_bias',        'Att KF Q_bias',        1e-9,  1e-5,  1e-7,   ''],
      ['att_q_leak',        'Att KF Q_leak',        0,     1e-4,  1e-6,   ''],
      ['att_r_base',        'Att KF R_base',        0.005, 2.0,   0.01,   ''],
      ['att_r_dyn',         'Att KF R_dyn Gain',    0,     100,   1.0,    ''],
      ['gyro_leak_init',    'Gyro Z->Y Leak Init', -0.15,  0.15,  0.002,  ''],
      ['max_gyro_leak',     'Max Gyro Leak Clamp',  0,     0.30,  0.01,   ''],
      ['att_leak_tilt_max', 'Leak Adapt Max Tilt',  0.05,  0.50,  0.01,   'rad'],
      ['att_leak_yaw_min',  'Leak Adapt Min Yaw',   0.02,  0.80,  0.01,   'rad/s'],
      ['a_axle_max',        'Axle Accel Comp Cap',  1,     25,    0.5,    'm/s2'],
      ['vel_q_pos',         'Vel KF Q_pos',         1e-8,  1e-3,  1e-6,   ''],
      ['vel_q_vel',         'Vel KF Q_vel',         1e-4,  1.0,   0.005,  ''],
      ['vel_r_pos',         'Vel KF R_pos',         1e-7,  1e-3,  1e-5,   ''],
    ]},
    { id: 'plt', tab: 'Plant', name: 'Physical Plant & Motor Model (recomputes K)', items: [
      ['m_body',        'Body Mass',            0.10, 3.0,   0.01,   'kg'],
      ['m_wheel',       'Single Wheel Mass',    0.005,0.30,  0.005,  'kg'],
      ['r_wheel',       'Wheel Radius',         0.015,0.10,  0.0005, 'm'],
      ['half_track',    'Half Track Width',     0.04, 0.25,  0.002,  'm'],
      ['l_com',         'CoM Height Above Axle',0.02, 0.20,  0.001,  'm'],
      ['i_body',        'Body Pitch Inertia',   2e-4, 0.02,  1e-4,   'kg*m2'],
      ['i_rotor_refl',  'Reflected Rotor I',    0,    5e-4,  5e-6,   'kg*m2'],
      ['r_motor',       'Effective Motor R',    2.0,  40.0,  0.5,    'Ohm'],
      ['kt_motor',      'Motor Kt / Ke',        0.1,  2.5,   0.01,   'V*s'],
      ['emf_comp_frac', 'Back-EMF Comp Frac',   0,    1.0,   0.05,   ''],
      ['cpr_wheel',     'Encoder CPR (4x)',     200,  10000, 1.0,    'cpr'],
    ]},
    { id: 'saf', tab: 'Safety', name: 'Battery & Safety Cutoffs', items: [
      ['v_batt_fallback',     'Fallback Voltage',    9.0,  13.0, 0.1,  'V'],
      ['v_batt_cutoff',       'Low-Batt Cutoff',     8.5,  12.0, 0.1,  'V'],
      ['v_batt_safe_floor',   'Voltage Safe Floor',  6.5,  11.0, 0.1,  'V'],
      ['low_batt_ticks',      'Low-Batt Debounce',   5,    150,  5,    'ticks'],
      ['imu_drdy_timeout_ms', 'IMU DRDY Timeout',    10,   300,  5,    'ms'],
      ['imu_max_fails',       'IMU Max Consec Fails',2,    50,   1,    'cnt'],
    ]},
  ];

  const cfgOv = $('cfgOv'), cfgPanel = $('cfgPanel'), cfgTabs = $('cfgTabs');
  const cfgScroll = $('cfgScroll'), cfgGrid = $('cfgGrid'), cfgSt = $('cfgSt');
  const cfgK = $('cfgK'), cfgLk = $('cfgLk'), cfgBy = $('cfgBy'), cfgBp = $('cfgBp');
  const cfgTh = $('cfgTh'), cfgYaw = $('cfgYaw'), cfgU = $('cfgU'), cfgBalDot = $('cfgBalDot');
  const cfgSearch = $('cfgSearch'), togAuto = $('togAuto'), togSliders = $('togSliders');
  const actApply = $('actApply');

  let autoApply = true;
  let showSliders = (window.innerWidth >= 720);
  let activeTab = 'quick';
  const paramVals = {};
  const dirtyKeys = new Set();
  const renderedCards = {};
  let autoPushTimer = null;

  function applyToggleUI() {
    togAuto.classList.toggle('on', autoApply);
    togSliders.classList.toggle('on', showSliders);
    cfgPanel.classList.toggle('show-sliders', showSliders);
  }
  applyToggleUI();

  function setCfgStatus(txt, cls) {
    cfgSt.textContent = txt;
    cfgSt.className = 'cfg-st' + (cls ? (' ' + cls) : '');
    const n = dirtyKeys.size;
    actApply.textContent = n > 0 ? `Apply (${n})` : 'Apply';
    actApply.classList.toggle('pend', n > 0);
  }

  function fmtStepVal(v, st) {
    if (st >= 1) return String(Math.round(v));
    const dec = Math.max(0, Math.min(8, Math.ceil(-Math.log10(st)) + 1));
    return String(Number(v.toFixed(dec)));
  }

  function scheduleAutoPush(key, val) {
    if (!autoApply) return;
    if (autoPushTimer) clearTimeout(autoPushTimer);
    autoPushTimer = setTimeout(() => {
      autoPushTimer = null;
      const payload = {};
      dirtyKeys.forEach((k) => { if (paramVals[k] !== undefined) payload[k] = paramVals[k]; });
      if (Object.keys(payload).length === 0) payload[key] = val;
      pushParams(payload);
    }, 180);
  }

  function bindHoldStep(btn, fn) {
    let holdT = null, repT = null;
    const stop = () => {
      if (holdT) { clearTimeout(holdT); holdT = null; }
      if (repT) { clearInterval(repT); repT = null; }
    };
    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      btn.setPointerCapture(e.pointerId);
      fn(); buzz(8);
      holdT = setTimeout(() => { repT = setInterval(fn, 75); }, 360);
    });
    btn.addEventListener('pointerup', stop);
    btn.addEventListener('pointercancel', stop);
    btn.addEventListener('lostpointercapture', stop);
  }

  function buildTabs() {
    const tabs = [{ id: 'quick', label: '\u2605 Quick' }]
      .concat(PARAM_GROUPS.map(g => ({ id: g.id, label: g.tab })))
      .concat([{ id: 'all', label: 'All (72)' }]);
    cfgTabs.innerHTML = '';
    tabs.forEach((t) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'cfg-tab' + (t.id === activeTab ? ' on' : '');
      b.textContent = t.label;
      b.dataset.tab = t.id;
      b.addEventListener('click', () => {
        activeTab = t.id;
        cfgSearch.value = '';
        cfgTabs.querySelectorAll('.cfg-tab').forEach(x => x.classList.toggle('on', x.dataset.tab === activeTab));
        renderVisibleCards();
        cfgScroll.scrollTop = 0;
        buzz(8);
      });
      cfgTabs.appendChild(b);
    });
  }

  function makeCard(item) {
    const [key, lbl, mn, mx, st, unit] = item;
    const card = document.createElement('div');
    card.className = 'p-card' + (dirtyKeys.has(key) ? ' dirty' : '');
    const curVal = (paramVals[key] !== undefined) ? paramVals[key] : mn;
    card.innerHTML =
      `<div class="p-head"><div class="p-lbl">${lbl}</div>` +
      `<div class="p-meta"><span class="p-key">${key}</span>${unit ? `<span class="p-unit">${unit}</span>` : ''}</div></div>` +
      `<div class="p-step-row"><button class="p-step" data-d="-1" type="button">&minus;</button>` +
      `<input class="p-num" type="number" inputmode="decimal" step="any">` +
      `<button class="p-step" data-d="1" type="button">+</button></div>` +
      `<div class="p-rng-wrap"><input class="p-rng" type="range" min="${mn}" max="${mx}" step="${st}"></div>`;
    const num = card.querySelector('.p-num');
    const rng = card.querySelector('.p-rng');
    const btnM = card.querySelector('[data-d="-1"]');
    const btnP = card.querySelector('[data-d="1"]');
    num.value = String(curVal);
    rng.value = clamp(curVal, mn, mx);

    const setVal = (v, pushNow) => {
      if (isNaN(v)) return;
      paramVals[key] = v;
      num.value = fmtStepVal(v, st);
      rng.value = clamp(v, mn, mx);
      dirtyKeys.add(key);
      card.classList.add('dirty');
      setCfgStatus('MODIFIED', 'mod');
      if (pushNow) scheduleAutoPush(key, v);
    };

    bindHoldStep(btnM, () => {
      const cur = parseFloat(num.value);
      const next = clamp((isNaN(cur) ? mn : cur) - st, mn, mx);
      setVal(next, true);
    });
    bindHoldStep(btnP, () => {
      const cur = parseFloat(num.value);
      const next = clamp((isNaN(cur) ? mn : cur) + st, mn, mx);
      setVal(next, true);
    });
    num.addEventListener('input', () => {
      const v = parseFloat(num.value);
      if (!isNaN(v)) {
        paramVals[key] = v;
        rng.value = clamp(v, mn, mx);
        dirtyKeys.add(key);
        card.classList.add('dirty');
        setCfgStatus('MODIFIED', 'mod');
      }
    });
    num.addEventListener('change', () => {
      const v = parseFloat(num.value);
      if (!isNaN(v) && autoApply) pushParams({ [key]: v });
    });
    rng.addEventListener('input', () => {
      const v = parseFloat(rng.value);
      paramVals[key] = v;
      num.value = fmtStepVal(v, st);
      dirtyKeys.add(key);
      card.classList.add('dirty');
      setCfgStatus('MODIFIED', 'mod');
    });
    rng.addEventListener('change', () => {
      const v = parseFloat(rng.value);
      if (!isNaN(v) && autoApply) pushParams({ [key]: v });
    });

    renderedCards[key] = { card, num, rng, mn, mx };
    return card;
  }

  function renderVisibleCards() {
    cfgGrid.innerHTML = '';
    Object.keys(renderedCards).forEach(k => delete renderedCards[k]);
    const q = cfgSearch.value.trim().toLowerCase();

    if (q) {
      PARAM_GROUPS.forEach((g) => {
        const hits = g.items.filter(([k, l]) => (k + ' ' + l + ' ' + g.name).toLowerCase().includes(q));
        if (!hits.length) return;
        const h = document.createElement('div');
        h.className = 'cfg-sec-hdr';
        h.textContent = g.name;
        cfgGrid.appendChild(h);
        hits.forEach(item => cfgGrid.appendChild(makeCard(item)));
      });
      return;
    }

    if (activeTab === 'quick') {
      const h = document.createElement('div');
      h.className = 'cfg-sec-hdr';
      h.textContent = 'Most Tuned Parameters (14)';
      cfgGrid.appendChild(h);
      PARAM_GROUPS.forEach((g) => {
        g.items.forEach((item) => {
          if (QUICK_KEYS.has(item[0])) cfgGrid.appendChild(makeCard(item));
        });
      });
      return;
    }

    PARAM_GROUPS.forEach((g) => {
      if (activeTab !== 'all' && g.id !== activeTab) return;
      const h = document.createElement('div');
      h.className = 'cfg-sec-hdr';
      h.textContent = g.name;
      cfgGrid.appendChild(h);
      g.items.forEach(item => cfgGrid.appendChild(makeCard(item)));
    });
  }

  buildTabs();
  renderVisibleCards();

  function hydrateParams(data, statusLabel) {
    if (!data || !data.params) return;
    Object.assign(paramVals, data.params);
    dirtyKeys.clear();
    Object.keys(renderedCards).forEach((k) => {
      if (paramVals[k] === undefined) return;
      const e = renderedCards[k];
      e.num.value = String(paramVals[k]);
      e.rng.value = clamp(paramVals[k], e.mn, e.mx);
      e.card.classList.remove('dirty');
    });
    if (Array.isArray(data.k)) {
      cfgK.textContent = '[' + data.k.map(x => Number(x).toFixed(2)).join(', ') + ']';
    }
    if (data.live) {
      cfgLk.textContent = Number(data.live.leak).toFixed(4);
      cfgBy.textContent = Number(data.live.yb).toFixed(4);
      cfgBp.textContent = Number(data.live.pb).toFixed(4);
    }
    setCfgStatus(statusLabel || (data.saved ? 'SAVED' : 'LIVE'), 'ok');
  }

  async function fetchParams() {
    setCfgStatus('LOADING', '');
    try {
      const r = await fetch('/api/params', { cache: 'no-store' });
      if (!r.ok) throw new Error(r.status);
      hydrateParams(await r.json());
    } catch (_) { setCfgStatus('OFFLINE', 'err'); }
  }

  async function pushParams(obj) {
    setCfgStatus('APPLYING', 'mod');
    try {
      const r = await fetch('/api/params', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(obj),
      });
      if (!r.ok) throw new Error(r.status);
      hydrateParams(await r.json(), 'APPLIED');
      buzz(10);
    } catch (_) { setCfgStatus('ERROR', 'err'); }
  }

  async function postAction(act, label) {
    setCfgStatus('WORKING', 'mod');
    try {
      const r = await fetch('/api/action', { method: 'POST', body: act });
      if (!r.ok) throw new Error(r.status);
      hydrateParams(await r.json(), label);
      buzz(15);
    } catch (_) { setCfgStatus('ERROR', 'err'); }
  }

  function openCfg() {
    cfgOpen = true;
    keys.clear();
    cfgOv.classList.add('open');
    fetchParams();
  }
  function closeCfg() {
    cfgOpen = false;
    cfgOv.classList.remove('open');
  }

  $('cfgBtn').addEventListener('click', (e) => { e.stopPropagation(); buzz(12); openCfg(); });
  $('cfgClose').addEventListener('click', (e) => { e.stopPropagation(); closeCfg(); });
  $('cfgStop').addEventListener('pointerdown', (e) => { e.stopPropagation(); emergencyStop(); });
  cfgOv.addEventListener('click', (e) => { if (e.target === cfgOv) closeCfg(); });
  togAuto.addEventListener('click', () => { autoApply = !autoApply; applyToggleUI(); buzz(8); });
  togSliders.addEventListener('click', () => { showSliders = !showSliders; applyToggleUI(); buzz(8); });
  cfgSearch.addEventListener('input', renderVisibleCards);

  actApply.addEventListener('click', () => {
    const payload = {};
    const keysToSend = dirtyKeys.size ? Array.from(dirtyKeys) : Object.keys(paramVals);
    keysToSend.forEach((k) => {
      if (paramVals[k] !== undefined && !isNaN(paramVals[k])) payload[k] = paramVals[k];
    });
    if (Object.keys(payload).length) pushParams(payload);
  });
  $('actSave').addEventListener('click', () => postAction('save', 'SAVED'));
  $('actStand').addEventListener('click', () => postAction('preset_standstill', 'STANDSTILL'));
  $('actBal').addEventListener('click', () => postAction('preset_balanced', 'BALANCED'));
  $('actZeroY').addEventListener('click', () => postAction('zero_yaw', 'YAW ZEROED'));
  $('actRstLk').addEventListener('click', () => postAction('reset_leak', 'LEAK RESET'));
  $('actReset').addEventListener('click', () => {
    if (confirm('Restore all 72 parameters to firmware defaults and clear NVS?')) {
      postAction('reset', 'DEFAULTS');
    }
  });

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
