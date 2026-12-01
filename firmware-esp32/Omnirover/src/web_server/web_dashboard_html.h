#pragma once
#include <Arduino.h>

// Single-page real-time dashboard. Pure HTML/CSS/JS, no external CDN
// dependencies (the rover's WiFi AP has no internet access).
static const char DASHBOARD_HTML[] PROGMEM = R"HTMLPAGE(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Omnirover Dashboard</title>
<style>
  :root {
    color-scheme: light;
    --bg: #f5f5f7;
    --card-bg: #ffffff;
    --card-border: rgba(0, 0, 0, .06);
    --text: #1d1d1f;
    --text-secondary: #6e6e73;
    --accent: #0071e3;
    --accent-soft: rgba(0, 113, 227, .1);
    --green: #34c759;
    --green-soft: rgba(52, 199, 89, .12);
    --red: #ff3b30;
    --radius: 18px;
    --shadow: 0 1px 2px rgba(0, 0, 0, .04), 0 12px 28px rgba(0, 0, 0, .06);
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    -webkit-font-smoothing: antialiased;
  }
  header {
    position: sticky; top: 0; z-index: 10;
    display: flex; align-items: center; gap: 12px;
    padding: 16px 24px;
    background: rgba(245, 245, 247, .78);
    backdrop-filter: saturate(180%) blur(20px);
    -webkit-backdrop-filter: saturate(180%) blur(20px);
    border-bottom: 1px solid var(--card-border);
  }
  .dot {
    width: 10px; height: 10px; border-radius: 50%;
    background: var(--red); box-shadow: 0 0 0 4px rgba(255, 59, 48, .15);
    transition: background .2s, box-shadow .2s;
    flex-shrink: 0;
  }
  .dot.online { background: var(--green); box-shadow: 0 0 0 4px var(--green-soft); }
  header h1 { font-size: 1.15rem; font-weight: 600; margin: 0; letter-spacing: -.01em; }
  header .subtitle { font-size: .8rem; color: var(--text-secondary); }
  header .titles { display: flex; flex-direction: column; flex: 1; }
  #uptime {
    color: var(--text-secondary); font-size: .8rem;
    font-variant-numeric: tabular-nums;
  }
  main { max-width: 1180px; margin: 0 auto; padding: 24px; }
  /* Wide left column for the time-series/pose plots, narrow right column for status + controls. */
  .grid {
    display: grid; gap: 20px;
    grid-template-columns: minmax(0, 2fr) minmax(280px, 1fr);
    grid-template-areas:
      "speed cam"
      "pose  control";
    align-items: start;
  }
  .card-speed   { grid-area: speed; }
  .card-pose    { grid-area: pose; }
  .card-cam     { grid-area: cam; }
  .card-control { grid-area: control; }
  @media (max-width: 760px) {
    .grid {
      grid-template-columns: minmax(0, 1fr);
      grid-template-areas: "speed" "pose" "cam" "control";
    }
  }
  .card {
    background: var(--card-bg); border: 1px solid var(--card-border);
    border-radius: var(--radius); padding: 18px 20px;
    box-shadow: var(--shadow);
  }
  .card h2 {
    font-size: .78rem; margin: 0 0 14px; color: var(--text-secondary);
    text-transform: uppercase; letter-spacing: .06em; font-weight: 600;
  }
  .val { font-variant-numeric: tabular-nums; font-weight: 500; }

  /* Person tracking card */
  .status-pill {
    display: inline-flex; align-items: center; gap: 6px;
    padding: 5px 12px; border-radius: 999px;
    font-size: .85rem; font-weight: 600;
    background: #f2f2f4; color: var(--text-secondary);
    transition: background .2s, color .2s;
  }
  .status-pill.tracking { background: var(--green-soft); color: var(--green); }
  .status-pill .status-dot { width: 7px; height: 7px; border-radius: 50%; background: currentColor; }
  .coords { display: flex; gap: 24px; margin-top: 14px; }
  .coord { flex: 1; text-align: center; }
  .coord .label { font-size: .75rem; color: var(--text-secondary); text-transform: uppercase; letter-spacing: .05em; }
  .coord .value { font-size: 1.6rem; font-weight: 600; font-variant-numeric: tabular-nums; }

  /* Pose / tracking canvases */
  canvas#poseCanvas, canvas#camCanvas {
    width: 100%; height: auto; display: block;
    border-radius: 12px; background: #f2f2f4; margin-top: 10px;
  }
  .pose-readout {
    display: flex; justify-content: space-between; align-items: baseline;
    margin-top: 12px; padding-top: 10px; border-top: 1px solid var(--card-border);
  }
  .pose-readout span:first-child { color: var(--text-secondary); font-size: .85rem; }

  /* Wheel speed chart card */
  canvas#speedCanvas {
    width: 100%; height: auto; display: block;
    border-radius: 12px; background: #f2f2f4;
  }
  .speed-legend {
    display: flex; flex-wrap: wrap; gap: 8px 12px; margin-top: 12px;
    font-size: .8rem; color: var(--text-secondary); font-variant-numeric: tabular-nums;
  }
  .speed-legend button {
    border: none; background: #f2f2f4; color: inherit; font: inherit; cursor: pointer;
    padding: 5px 10px; border-radius: 999px; transition: opacity .15s, background .15s;
  }
  .speed-legend button:hover { background: #e6e6e9; }
  .speed-legend button.off { opacity: .4; text-decoration: line-through; }
  .speed-legend .sw { display: inline-block; width: 12px; height: 3px; border-radius: 2px; margin-right: 6px; vertical-align: middle; }
  .speed-legend .val { color: var(--text); margin-left: 4px; }
  .speed-hint { font-size: .75rem; color: var(--text-secondary); margin: 8px 0 0; }
  .speed-actions { display: flex; gap: 10px; margin-top: 10px; }
  .speed-actions button.btn { flex: 1; border: none; font-family: inherit; background: #f2f2f4; color: var(--text-secondary); }
  .speed-actions button.btn:hover { background: #e6e6e9; }
  #pauseSpeedBtn.paused { background: rgba(255, 149, 0, .15); color: #c93400; }

  /* Buttons */
  .btn {
    display: inline-block; text-align: center; cursor: pointer;
    background: var(--accent-soft); color: var(--accent);
    font-weight: 600; font-size: .85rem;
    padding: 9px 14px; border-radius: 10px;
    transition: background .15s;
  }
  .btn:hover { background: rgba(0, 113, 227, .18); }

  /* Rover control card */
  .control-fields { display: grid; gap: 10px; }
  .control-field { display: grid; gap: 5px; }
  .control-field span { font-size: .75rem; color: var(--text-secondary); }
  .control-field select {
    width: 100%; padding: 9px 10px; border-radius: 10px; border: 1px solid var(--card-border);
    font-size: .9rem; font-family: inherit; color: var(--text); background: var(--card-bg);
  }
  .control-row { display: flex; gap: 10px; align-items: center; margin-top: 12px; }
  .control-row button.btn {
    flex: 1; border: none; font-family: inherit; font-size: .9rem;
  }
  #startBtn { background: var(--green-soft); color: var(--green); }
  #startBtn:hover { background: rgba(52, 199, 89, .2); }
  #idleBtn { background: rgba(255, 59, 48, .12); color: var(--red); }
  #idleBtn:hover { background: rgba(255, 59, 48, .2); }
  .target-readout {
    display: flex; justify-content: space-between; margin-top: 12px;
    padding-top: 10px; border-top: 1px solid var(--card-border);
    font-size: .8rem; color: var(--text-secondary);
  }
  #resetPoseBtn, #resetYawBtn {
    width: 100%; margin-top: 10px; background: #f2f2f4; color: var(--text-secondary);
  }
  #resetPoseBtn:hover, #resetYawBtn:hover { background: #e6e6e9; }
</style>
</head>
<body>
<header>
  <div class="dot" id="statusDot"></div>
  <div class="titles">
    <h1>Omnirover</h1>
    <span class="subtitle">Live Dashboard</span>
  </div>
  <div id="uptime">uptime --</div>
</header>

<main>
<div class="grid">
  <div class="card card-speed">
    <h2>Wheel Speed (rpm) vs Time</h2>
    <canvas id="speedCanvas" width="720" height="320"></canvas>
    <div class="speed-legend" id="speedLegend"></div>
    <p class="speed-hint">Solid = measured rpm, dashed = PID setpoint. Legend: rpm / setpoint. Last 20 s. Click a motor to show/hide it.</p>
    <div class="speed-actions">
      <button class="btn" id="pauseSpeedBtn">Pause</button>
      <button class="btn" id="clearSpeedBtn">Clear Plot</button>
    </div>
  </div>

  <div class="card card-cam">
    <h2>Person Tracking</h2>
    <span class="status-pill" id="camStatus"><span class="status-dot"></span><span id="camStatusText">Not Tracking</span></span>
    <canvas id="camCanvas" width="260" height="146"></canvas>
    <div class="coords">
      <div class="coord"><div class="label">X</div><div class="value" id="camX">--</div></div>
      <div class="coord"><div class="label">Y</div><div class="value" id="camY">--</div></div>
    </div>
    <div class="target-readout"><span>Target</span><span class="val" id="camTarget">NONE</span></div>
    <div class="target-readout"><span>Arrived</span><span class="val" id="camArrived">NO</span></div>
    <div class="target-readout"><span>UART READY / START</span><span class="val" id="linkHandshake">NO / NO</span></div>
    <div class="target-readout"><span>TEL state / age</span><span class="val" id="linkTel">NONE / --</span></div>
    <div class="target-readout"><span>UART issue</span><span class="val" id="linkIssue">WAIT_MODE</span></div>
    <div class="target-readout"><span>Wheels rad/s</span><span class="val" id="linkWheels">--</span></div>
  </div>

  <div class="card card-pose">
    <h2>Rover Orientation &amp; Path</h2>
    <canvas id="poseCanvas" width="720" height="360"></canvas>
    <div class="pose-readout"><span>Yaw</span><span class="val" id="yawVal">--</span></div>
    <div class="pose-readout"><span>X / Y</span><span class="val" id="posVal">--</span></div>
    <button class="btn" id="resetPoseBtn">Reset Position</button>
    <button class="btn" id="resetYawBtn">Reset Heading (Yaw = 0)</button>
  </div>

  <div class="card card-control">
    <h2>SAOAH Operation</h2>
    <div class="control-fields">
      <label class="control-field">
        <span>Mode</span>
        <select id="modeSelect">
          <option value="CAMERA">CAMERA</option>
          <option value="LANDMARK">LANDMARK</option>
        </select>
      </label>
      <label class="control-field" id="landmarkField" hidden>
        <span>Landmark</span>
        <select id="landmarkSelect">
          <optgroup label="Landmarks">
            <option value="TOP_RIGHT">TOP_RIGHT</option>
            <option value="TOP_LEFT">TOP_LEFT</option>
            <option value="DOWN_RIGHT">DOWN_RIGHT</option>
            <option value="DOWN_LEFT">DOWN_LEFT</option>
            <option value="CENTER">CENTER</option>
          </optgroup>
          <optgroup label="Trajectories">
            <option value="SQUARE">SQUARE</option>
            <option value="CIRCLE">CIRCLE</option>
          </optgroup>
        </select>
      </label>
    </div>
    <div class="control-row">
      <button class="btn" id="startBtn">START</button>
      <button class="btn" id="idleBtn">IDLE</button>
    </div>
  </div>
</div>
</main>

<script>
const $ = (id) => document.getElementById(id);

// ---- Wheel speed chart module ----
// Rolling time-series of measured RPM (solid) and PID setpoint (dashed) per motor,
// for checking step response / overshoot / steady-state error of the velocity loops.
const SPEED_WINDOW_MS = 20000;
const SPEED_COLORS = ['#0071e3', '#ff9500', '#34c759', '#af52de'];
const SPEED_LABELS = ['M0 FL', 'M1 FR', 'M2 BL', 'M3 BR'];
const speedCanvas = $('speedCanvas');
const speedCtx = speedCanvas.getContext('2d');
let speedHist = []; // { t, vel:[4], sp:[4] }
let speedVisible = [true, true, true, true];
let speedPaused = false;

SPEED_LABELS.forEach((lbl, i) => {
  const item = document.createElement('button');
  item.type = 'button';
  item.title = 'Show/hide ' + lbl;
  item.innerHTML = `<i class="sw" style="background:${SPEED_COLORS[i]}"></i>${lbl}<span class="val" id="spdVal${i}">--</span>`;
  item.addEventListener('click', () => {
    speedVisible[i] = !speedVisible[i];
    item.classList.toggle('off', !speedVisible[i]);
    drawSpeedChart();
  });
  $('speedLegend').appendChild(item);
});
$('clearSpeedBtn').addEventListener('click', () => { speedHist = []; drawSpeedChart(); });
$('pauseSpeedBtn').addEventListener('click', () => {
  speedPaused = !speedPaused;
  $('pauseSpeedBtn').textContent = speedPaused ? 'Resume' : 'Pause';
  $('pauseSpeedBtn').classList.toggle('paused', speedPaused);
});

function pushSpeedSample(t, enc) {
  speedHist.push({ t, vel: enc.map(e => e.vel || 0), sp: enc.map(e => e.sp || 0) });
  const cutoff = t - SPEED_WINDOW_MS;
  while (speedHist.length && speedHist[0].t < cutoff) speedHist.shift();
}

function drawSpeedChart() {
  const w = speedCanvas.width, h = speedCanvas.height;
  const padL = 40, padR = 10, padT = 10, padB = 22;
  const pw = w - padL - padR, ph = h - padT - padB;
  speedCtx.clearRect(0, 0, w, h);
  speedCtx.fillStyle = '#f2f2f4';
  speedCtx.fillRect(0, 0, w, h);
  speedCtx.font = '10px -apple-system, BlinkMacSystemFont, sans-serif';

  const tEnd = speedHist.length ? speedHist[speedHist.length - 1].t : 0;
  const tStart = tEnd - SPEED_WINDOW_MS;
  // Symmetric Y range around 0 so forward/reverse read the same; 100 rpm floor covers the 80 rpm cap.
  let maxAbs = 100;
  speedHist.forEach(s => {
    for (let m = 0; m < 4; m++) {
      if (!speedVisible[m]) continue;
      maxAbs = Math.max(maxAbs, Math.abs(s.vel[m]), Math.abs(s.sp[m]));
    }
  });
  maxAbs = Math.ceil(maxAbs / 20) * 20;
  const toX = (t) => padL + ((t - tStart) / SPEED_WINDOW_MS) * pw;
  const toY = (v) => padT + ph / 2 - (v / maxAbs) * (ph / 2);

  // Horizontal grid + Y labels
  speedCtx.lineWidth = 1;
  speedCtx.fillStyle = '#8a8a8e';
  speedCtx.textAlign = 'right';
  const yStep = niceGridStep(maxAbs * 2);
  for (let v = -maxAbs; v <= maxAbs + 1e-6; v += yStep) {
    const y = toY(v);
    speedCtx.strokeStyle = Math.abs(v) < 1e-6 ? '#aeaeb2' : 'rgba(0, 0, 0, .07)';
    speedCtx.beginPath(); speedCtx.moveTo(padL, y); speedCtx.lineTo(w - padR, y); speedCtx.stroke();
    speedCtx.fillText(v.toFixed(0), padL - 4, y + 3);
  }
  // Vertical grid every 5 s + X labels (seconds ago)
  speedCtx.textAlign = 'center';
  for (let s = 0; s <= SPEED_WINDOW_MS; s += 5000) {
    const x = toX(tStart + s);
    speedCtx.strokeStyle = 'rgba(0, 0, 0, .07)';
    speedCtx.beginPath(); speedCtx.moveTo(x, padT); speedCtx.lineTo(x, padT + ph); speedCtx.stroke();
    speedCtx.fillText('-' + ((SPEED_WINDOW_MS - s) / 1000).toFixed(0) + 's', x, h - 6);
  }

  if (speedHist.length < 2) return;
  const plotSeries = (key, dashed) => {
    for (let m = 0; m < 4; m++) {
      if (!speedVisible[m]) continue;
      speedCtx.strokeStyle = SPEED_COLORS[m];
      speedCtx.lineWidth = dashed ? 1.2 : 1.8;
      speedCtx.setLineDash(dashed ? [5, 4] : []);
      speedCtx.beginPath();
      speedHist.forEach((s, i) => {
        const x = toX(s.t), y = toY(s[key][m]);
        if (i === 0) speedCtx.moveTo(x, y); else speedCtx.lineTo(x, y);
      });
      speedCtx.stroke();
    }
    speedCtx.setLineDash([]);
  };
  plotSeries('sp', true);
  plotSeries('vel', false);
}

function renderSpeeds(t, enc) {
  if (speedPaused) return; // freeze history and legend values together so they stay consistent
  pushSpeedSample(t, enc);
  enc.forEach((e, i) => {
    $('spdVal' + i).textContent = (e.vel || 0).toFixed(0) + ' / ' + (e.sp || 0).toFixed(0);
  });
  drawSpeedChart();
}
drawSpeedChart();

// ---- Rover pose module (orientation + dead-reckoned path) ----
// Position (meters, world frame) now comes straight from firmware odometry
// (src/odometry/odometry.cpp: mecanum wheel kinematics + IMU yaw), replacing the
// old client-side sign-classification/accelerometer dead-reckoning attempts.
const poseCanvas = $('poseCanvas');
const poseCtx = poseCanvas.getContext('2d');
let poseTrail = [];
let poseWorldX = 0, poseWorldY = 0;

function stepPoseTrail(pose) {
  poseWorldX = pose.x || 0;
  poseWorldY = pose.y || 0;
  poseTrail.push({ x: poseWorldX, y: poseWorldY });
  if (poseTrail.length > 400) poseTrail.shift();
}

// Rounds a world-unit span down to a "nice" grid step (1/2/5 x10^n) so the
// axis grid shows readable meter increments instead of arbitrary fractions.
function niceGridStep(span) {
  const rough = span / 5;
  const mag = Math.pow(10, Math.floor(Math.log10(rough)));
  const norm = rough / mag;
  if (norm < 1.5) return 1 * mag;
  if (norm < 3.5) return 2 * mag;
  if (norm < 7.5) return 5 * mag;
  return 10 * mag;
}

// Draws a light meter grid plus bold X/Y axes through the world origin, so the
// rover's position can be read relative to (0,0), not just relative to its own trail.
function drawPoseAxes(toCanvas, minX, maxX, minY, maxY) {
  const w = poseCanvas.width, h = poseCanvas.height;
  const step = niceGridStep(Math.max(maxX - minX, maxY - minY, 1));
  const decimals = step < 1 ? 1 : 0;

  poseCtx.lineWidth = 1;
  poseCtx.font = '10px -apple-system, BlinkMacSystemFont, sans-serif';
  poseCtx.fillStyle = '#8a8a8e';

  for (let gx = Math.floor(minX / step) * step; gx <= maxX + step; gx += step) {
    const [cxp] = toCanvas(gx, 0);
    poseCtx.strokeStyle = Math.abs(gx) < step / 2 ? '#aeaeb2' : 'rgba(0, 0, 0, .07)';
    poseCtx.beginPath();
    poseCtx.moveTo(cxp, 0);
    poseCtx.lineTo(cxp, h);
    poseCtx.stroke();
    if (Math.abs(gx) >= step / 2) poseCtx.fillText(gx.toFixed(decimals), cxp + 2, h - 4);
  }
  for (let gy = Math.floor(minY / step) * step; gy <= maxY + step; gy += step) {
    const [, cyp] = toCanvas(0, gy);
    poseCtx.strokeStyle = Math.abs(gy) < step / 2 ? '#aeaeb2' : 'rgba(0, 0, 0, .07)';
    poseCtx.beginPath();
    poseCtx.moveTo(0, cyp);
    poseCtx.lineTo(w, cyp);
    poseCtx.stroke();
    if (Math.abs(gy) >= step / 2) poseCtx.fillText(gy.toFixed(decimals), 2, cyp - 2);
  }

  const [ox, oy] = toCanvas(0, 0);
  poseCtx.fillStyle = '#636366';
  poseCtx.fillText('X', w - 10, oy - 4);
  poseCtx.fillText('Y', ox + 4, 10);
}

function drawPose(imu) {
  const w = poseCanvas.width, h = poseCanvas.height;
  const cx = w / 2, cy = h / 2;
  poseCtx.clearRect(0, 0, w, h);
  poseCtx.fillStyle = '#f2f2f4';
  poseCtx.fillRect(0, 0, w, h);

  const pts = poseTrail.length ? poseTrail : [{ x: poseWorldX, y: poseWorldY }];
  // Origin is always included in the bounds so it (and the axes) stay visible
  // even if the rover has driven far away or the trail hasn't reached it yet.
  const xs = pts.map(p => p.x).concat([0]), ys = pts.map(p => p.y).concat([0]);
  const minX = Math.min(...xs), maxX = Math.max(...xs);
  const minY = Math.min(...ys), maxY = Math.max(...ys);
  const span = Math.max(maxX - minX, maxY - minY, 1); // meters; 1 m floor keeps a still rover zoomed in
  const scale = (Math.min(w, h) - 50) / span;
  const midX = (minX + maxX) / 2, midY = (minY + maxY) / 2;
  const toCanvas = (x, y) => [cx + (x - midX) * scale, cy - (y - midY) * scale];

  drawPoseAxes(toCanvas, minX, maxX, minY, maxY);

  if (pts.length > 1) {
    poseCtx.lineWidth = 2;
    for (let i = 1; i < pts.length; i++) {
      const [x0, y0] = toCanvas(pts[i - 1].x, pts[i - 1].y);
      const [x1, y1] = toCanvas(pts[i].x, pts[i].y);
      // Trail uses orange so it reads distinctly from the blue body / red heading arrow.
      poseCtx.strokeStyle = `rgba(255, 149, 0, ${0.35 + 0.6 * (i / pts.length)})`;
      poseCtx.beginPath();
      poseCtx.moveTo(x0, y0);
      poseCtx.lineTo(x1, y1);
      poseCtx.stroke();
    }
  }

  const [rx, ry] = toCanvas(poseWorldX, poseWorldY);
  const yawRad = (imu.yaw || 0) * Math.PI / 180;
  poseCtx.save();
  poseCtx.translate(rx, ry);
  // Canvas rotate() is clockwise for +angle, matching the compass-style yaw convention above,
  // so the nose (drawn pointing up = forward at yaw 0) turns right for positive yaw.
  poseCtx.rotate(yawRad);
  const s = 16;
  poseCtx.fillStyle = '#0071e3';
  poseCtx.fillRect(-s / 2, -s / 2, s, s);
  poseCtx.fillStyle = '#ff3b30';
  poseCtx.beginPath();
  poseCtx.moveTo(0, -(s / 2 + 6));
  poseCtx.lineTo(-6, s / 2 - 4);
  poseCtx.lineTo(6, s / 2 - 4);
  poseCtx.closePath();
  poseCtx.fill();
  poseCtx.restore();
}

function renderPose(imu, pose) {
  $('yawVal').textContent = fmt(imu.yaw) + ' deg';
  $('posVal').textContent = fmt(pose.x) + ', ' + fmt(pose.y) + ' m';
  stepPoseTrail(pose);
  drawPose(imu);
}
function fmt(n) { return (typeof n === 'number') ? n.toFixed(2) : '--'; }

// ---- Person tracking module ----
const camCanvas = $('camCanvas');
const camCtx = camCanvas.getContext('2d');
const CAM_FRAME_W = 1920, CAM_FRAME_H = 1080;

function drawCamBox(cam) {
  const w = camCanvas.width, h = camCanvas.height;
  camCtx.clearRect(0, 0, w, h);
  camCtx.fillStyle = '#f2f2f4';
  camCtx.fillRect(0, 0, w, h);
  camCtx.strokeStyle = 'rgba(0, 0, 0, .08)';
  camCtx.strokeRect(0.5, 0.5, w - 1, h - 1);
  if (!cam.valid) return;
  const sx = w / CAM_FRAME_W, sy = h / CAM_FRAME_H;
  const bw = Math.max(cam.w, 10) * sx, bh = Math.max(cam.h, 10) * sy;
  const bx = cam.x * sx - bw / 2, by = cam.y * sy - bh / 2;
  camCtx.fillStyle = 'rgba(52, 199, 89, .15)';
  camCtx.fillRect(bx, by, bw, bh);
  camCtx.strokeStyle = '#34c759';
  camCtx.lineWidth = 2;
  camCtx.strokeRect(bx, by, bw, bh);
}

function renderCam(cam) {
  $('camStatus').classList.toggle('tracking', !!cam.valid);
  $('camStatusText').textContent = cam.valid ? 'Tracking' : 'Not Tracking';
  $('camX').textContent = cam.valid ? cam.x : '--';
  $('camY').textContent = cam.valid ? cam.y : '--';
  $('camTarget').textContent = cam.target || 'NONE';
  $('camArrived').textContent = cam.arrived ? 'YES' : 'NO';
  drawCamBox(cam);
}

function renderLink(link) {
  if (!link) return;
  $('linkHandshake').textContent = (link.ready ? 'YES' : 'NO') + ' / ' + (link.started ? 'YES' : 'NO');
  $('linkTel').textContent = (link.state || 'NONE') + ' / ' + (link.telReceived ? link.telAgeMs + ' ms' : '--');
  $('linkIssue').textContent = (link.issue || 'UNKNOWN') + (link.fresh ? '' : ' [STALE]');
  $('linkWheels').textContent = Array.isArray(link.wheels)
    ? link.wheels.map(value => Number(value).toFixed(2)).join(', ')
    : '--';
}

// ---- Rover control module ----
function selectedModeUrl() {
  const mode = $('modeSelect').value;
  const landmark = $('landmarkSelect').value;
  let url = '/control?mode=' + encodeURIComponent(mode);
  if (mode === 'LANDMARK') url += '&landmark=' + encodeURIComponent(landmark);
  return url;
}

async function sendModeSelection() {
  return fetch(selectedModeUrl());
}

function updateLandmarkVisibility() {
  $('landmarkField').hidden = $('modeSelect').value !== 'LANDMARK';
}

$('modeSelect').addEventListener('change', async () => {
  updateLandmarkVisibility();
  await sendModeSelection();
});
$('landmarkSelect').addEventListener('change', sendModeSelection);
$('startBtn').addEventListener('click', async () => {
  await sendModeSelection();
  await fetch('/control?cmd=start');
});
$('idleBtn').addEventListener('click', () => fetch('/control?cmd=idle'));
updateLandmarkVisibility();

$('resetPoseBtn').addEventListener('click', () => {
  fetch('/control?cmd=resetPose');
  // Clear the local trail immediately instead of waiting for the next telemetry
  // push, so the trail doesn't draw a stray line from the old position to (0,0).
  poseTrail = [];
  poseWorldX = 0;
  poseWorldY = 0;
});
$('resetYawBtn').addEventListener('click', () => fetch('/control?cmd=resetYaw'));

// ---- Telemetry dispatch ----
function applyTelemetry(d) {
  $('uptime').textContent = 'uptime ' + (d.t / 1000).toFixed(1) + ' s';
  renderPose(d.imu, d.pose);
  renderCam(d.cam);
  renderLink(d.link);
  renderSpeeds(d.t, d.enc);
}

let ws;
function connect() {
  ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen = () => $('statusDot').classList.add('online');
  ws.onclose = () => { $('statusDot').classList.remove('online'); setTimeout(connect, 1000); };
  ws.onerror = () => ws.close();
  ws.onmessage = (evt) => {
    try { applyTelemetry(JSON.parse(evt.data)); } catch (e) { /* ignore malformed frame */ }
  };
}
connect();
</script>
</body>
</html>
)HTMLPAGE";
