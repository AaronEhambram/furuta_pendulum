#include "softap.hpp"

#include <cstring>
#include <cstdio>
#include <algorithm>
#include <new>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "nvs_flash.h"

namespace {

constexpr const char* TAG = "TELEMETRY_AP";
constexpr int MAX_WS_CLIENTS = 4;
constexpr int MAX_FD_TRACKED = 16;
constexpr int MAX_FD_FAILURES = 1;
constexpr TickType_t TX_MIN_INTERVAL = pdMS_TO_TICKS(33); // ~30 Hz max Broadcast

httpd_handle_t s_server = nullptr;
esp_netif_t* s_ap_netif = nullptr;
SemaphoreHandle_t s_mutex = nullptr;
TaskHandle_t s_tx_task = nullptr;
volatile bool s_tx_stop = false;
bool s_mdns_started = false;

portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
TelemetrySnapshot s_latest{};
bool s_has_frame = false;
bool s_tx_dirty = false;

#pragma pack(push, 1)
struct WireFrame {
    uint32_t seq;
    uint32_t uptime_ms;
    float angle_pendel;
    float pendel_speed_deg_s;
    float angle_arm;
    float arm_speed_deg_s;
    float current;
    float motor_pwm_duty;
    float optimal_torque;
    uint8_t state;
};
#pragma pack(pop)
static_assert(sizeof(WireFrame) == 37, "WireFrame muss exakt 37 Bytes groß sein");

WireFrame s_tx_frame{};

struct FdErrorEntry {
    int fd = -1;
    int fails = 0;
};
FdErrorEntry s_fd_errors[MAX_FD_TRACKED]{};

int get_fd_fails(int fd) {
    for (const auto& e : s_fd_errors) {
        if (e.fd == fd) return e.fails;
    }
    return 0;
}

void inc_fd_fails(int fd) {
    int free_slot = -1;
    for (int i = 0; i < MAX_FD_TRACKED; ++i) {
        if (s_fd_errors[i].fd == fd) {
            s_fd_errors[i].fails++;
            return;
        }
        if (free_slot < 0 && s_fd_errors[i].fd < 0) {
            free_slot = i;
        }
    }
    if (free_slot >= 0) {
        s_fd_errors[free_slot] = {fd, 1};
    }
}

void clear_fd_fails(int fd) {
    for (auto& e : s_fd_errors) {
        if (e.fd == fd) {
            e.fd = -1;
            e.fails = 0;
        }
    }
}

WireFrame to_wire_frame(const TelemetrySnapshot& snap) {
    return WireFrame{
        snap.seq,
        snap.uptime_ms,
        snap.angle_pendel,
        snap.pendel_speed_deg_s,
        snap.angle_arm,
        snap.arm_speed_deg_s,
        snap.current,
        snap.motor_pwm_duty,
        snap.optimal_torque,
        static_cast<uint8_t>(snap.state),
    };
}

esp_err_t start_mdns(const char* hostname) {
    const char* host = (hostname && hostname[0] != '\0') ? hostname : "pendel";

    esp_err_t err = mdns_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mdns_init fehlgeschlagen: %s", esp_err_to_name(err));
        return err;
    }

    err = mdns_hostname_set(host);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mdns_hostname_set fehlgeschlagen: %s", esp_err_to_name(err));
        mdns_free();
        return err;
    }

    mdns_instance_name_set("Furuta Pendel Telemetrie");
    mdns_service_add(nullptr, "_http", "_tcp", 80, nullptr, 0);
    s_mdns_started = true;
    ESP_LOGI(TAG, "mDNS aktiv: http://%s.local/", host);
    return ESP_OK;
}

static const char INDEX_HTML[] = R"HTML(<!doctype html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Furuta Telemetrie 3D</title>
<style>
  :root{--bg:#0e131a;--panel:#171f2b;--border:#2b3648;--text:#e6edf3;--muted:#9aa5b1;}
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--text);margin:12px}
  .wrap{max-width:960px;margin:auto;display:grid;gap:12px}
  .card{background:var(--panel);border:1px solid var(--border);border-radius:12px;padding:12px}

  /* 1. Ganz oben: Nur Zustand */
  .state-banner{
    display:flex;align-items:center;justify-content:center;
    padding:14px 18px;border-radius:12px;
    font-size:1.45rem;font-weight:700;letter-spacing:.03em;
    background:#334155;color:#fff;border:1px solid rgba(255,255,255,.12);
    transition:background-color .15s ease;
  }
  .st-0{background:#dc2626;color:#fff}      /* Referencing: rot */
  .st-1{background:#eab308;color:#111827}  /* Swing-Up: gelb */
  .st-2{background:#16a34a;color:#fff}      /* Balancing: grün */

  canvas{width:100%;display:block;border-radius:8px;background:#0a0e14;border:1px solid #222c3c}
  #c3d{touch-action:none;cursor:grab}
  #c3d:active{cursor:grabbing}

  .plots{display:grid;gap:10px}
  .plot-hdr{display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap;font-size:.78rem;color:var(--muted);margin-bottom:3px}
  .range-lbl{font-variant-numeric:tabular-nums;color:#cbd5e1}

  .controls{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:8px;font-size:.8rem;color:var(--muted)}
  button{background:#233044;color:var(--text);border:1px solid #384b66;border-radius:6px;padding:5px 10px;cursor:pointer}

  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px}
  .box{background:var(--bg);border:1px solid #222c3c;padding:9px 11px;border-radius:8px}
  .lbl{font-size:.72rem;color:var(--muted)}
  .val{font-size:1.08rem;font-variant-numeric:tabular-nums;margin-top:2px}
  .sub{font-size:.76rem;color:#f59e0b;margin-top:8px}
  .ok{color:#22c55e}
</style>
</head>
<body>
<div class="wrap">
  <!-- 1. Zustand -->
  <div id="stateBanner" class="state-banner">-</div>

  <!-- 2. 3D-Visualisierung -->
  <div class="card">
    <canvas id="c3d" data-css-h="380"></canvas>
    <div class="controls">
      <button id="resetCam" type="button">Kamera Reset</button>
      <span>Ziehen zum Drehen</span>
    </div>
  </div>

  <!-- 3. Plots (Auto-Scaling) -->
  <div class="card plots">
    <div>
      <div class="plot-hdr">
        <span>Winkel [°] · θ (cyan) · φ (gelb)</span>
        <span id="rngAngle" class="range-lbl">auto</span>
      </div>
      <canvas id="pAngle" data-css-h="110"></canvas>
    </div>
    <div>
      <div class="plot-hdr">
        <span>Geschwindigkeit [°/s] · θ̇ (magenta) · φ̇ (orange)</span>
        <span id="rngSpeed" class="range-lbl">auto</span>
      </div>
      <canvas id="pSpeed" data-css-h="110"></canvas>
    </div>
    <div>
      <div class="plot-hdr">
        <span>Strom [A] · I (grün)</span>
        <span id="rngCurrent" class="range-lbl">auto</span>
      </div>
      <canvas id="pCurrent" data-css-h="110"></canvas>
    </div>
  </div>

  <!-- 4. Zahlen (PWM und Moment in getrennten Fenstern) -->
  <div class="card">
    <div class="grid">
      <div class="box"><div class="lbl">Seq / t</div><div class="val" id="meta">-</div></div>
      <div class="box"><div class="lbl">Pendelwinkel θ</div><div class="val" id="th">-</div></div>
      <div class="box"><div class="lbl">Pendelgeschw. θ̇</div><div class="val" id="thd">-</div></div>
      <div class="box"><div class="lbl">Armwinkel φ</div><div class="val" id="ph">-</div></div>
      <div class="box"><div class="lbl">Armgeschw. φ̇</div><div class="val" id="phd">-</div></div>
      <div class="box"><div class="lbl">Strom I</div><div class="val" id="cur">-</div></div>
      <div class="box"><div class="lbl">PWM</div><div class="val" id="pwm">-</div></div>
      <div class="box"><div class="lbl">Moment</div><div class="val" id="trq">-</div></div>
    </div>
    <div id="st" class="sub">Verbinde...</div>
  </div>
</div>

<script>
const stEl = document.getElementById('st');
const bannerEl = document.getElementById('stateBanner');
const stateNames = ['Referencing','Swing-Up','Balancing'];

function wrap180(deg) {
  let a = ((deg + 180) % 360 + 360) % 360 - 180;
  return a === -180 ? 180 : a;
}

const tele = {
  seq: 0, tMs: 0,
  th: 0, thd: 0,
  ph: 0, phd: 0,
  cur: 0, pwm: 0, trq: 0,
  state: 0, rxBytes: 0, hasData: false
};

const HIST_LEN = 300;
const hist = {
  th: new Float32Array(HIST_LEN),
  ph: new Float32Array(HIST_LEN),
  thd: new Float32Array(HIST_LEN),
  phd: new Float32Array(HIST_LEN),
  cur: new Float32Array(HIST_LEN),
  idx: 0, count: 0
};

function pushHist(t, p, td, pd, c) {
  hist.th[hist.idx] = t;
  hist.ph[hist.idx] = p;
  hist.thd[hist.idx] = td;
  hist.phd[hist.idx] = pd;
  hist.cur[hist.idx] = c;
  hist.idx = (hist.idx + 1) % HIST_LEN;
  if (hist.count < HIST_LEN) hist.count++;
}

function handleBuffer(buf) {
  if (buf.byteLength < 37) {
    stEl.textContent = `Verbunden (kurzer Frame: ${buf.byteLength}B)`;
    stEl.className = 'sub';
    return;
  }
  const dv = new DataView(buf);
  tele.seq = dv.getUint32(0, true);
  tele.tMs = dv.getUint32(4, true);
  tele.th  = wrap180(dv.getFloat32(8, true));
  tele.thd = dv.getFloat32(12, true);
  tele.ph  = wrap180(dv.getFloat32(16, true));
  tele.phd = dv.getFloat32(20, true);
  tele.cur = dv.getFloat32(24, true);
  tele.pwm = dv.getFloat32(28, true);
  tele.trq = dv.getFloat32(32, true);
  tele.state = dv.getUint8(36);
  tele.rxBytes = buf.byteLength;
  tele.hasData = true;

  pushHist(tele.th, tele.ph, tele.thd, tele.phd, tele.cur);

  stEl.textContent = `Verbunden · RX ${tele.rxBytes}B`;
  stEl.className = 'sub ok';

  const sId = (tele.state in stateNames) ? tele.state : 0;
  bannerEl.textContent = stateNames[sId] ?? `State ${tele.state}`;
  bannerEl.className = `state-banner st-${sId}`;

  document.getElementById('meta').textContent = `#${tele.seq} (${(tele.tMs/1000).toFixed(1)}s)`;
  document.getElementById('th').textContent  = `${tele.th.toFixed(2)}°`;
  document.getElementById('thd').textContent = `${tele.thd.toFixed(1)}°/s`;
  document.getElementById('ph').textContent  = `${tele.ph.toFixed(2)}°`;
  document.getElementById('phd').textContent = `${tele.phd.toFixed(1)}°/s`;
  document.getElementById('cur').textContent = `${tele.cur.toFixed(2)} A`;
  document.getElementById('pwm').textContent = `${tele.pwm.toFixed(1)} %`;
  document.getElementById('trq').textContent = `${tele.trq.toFixed(3)} Nm`;
}

let ws, reconnectTimer = null;
function connect() {
  if (reconnectTimer) { clearTimeout(reconnectTimer); reconnectTimer = null; }
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onopen = () => { stEl.textContent = 'Verbunden (warte auf Daten...)'; stEl.className = 'sub ok'; };
  ws.onerror = () => { stEl.textContent = 'WebSocket-Fehler'; stEl.className = 'sub'; };
  ws.onclose = () => {
    stEl.textContent = 'Getrennt – Reconnect...';
    stEl.className = 'sub';
    reconnectTimer = setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    if (ev.data instanceof ArrayBuffer) handleBuffer(ev.data);
    else if (ev.data instanceof Blob) ev.data.arrayBuffer().then(handleBuffer);
  };
}
connect();

// --- Orbit-Kamera & 3D-Renderer ---
const c3d = document.getElementById('c3d');
const ctx3d = c3d.getContext('2d');

const BASE_H = 300;   // 30 cm
const ARM_LEN = 100;  // 10 cm
const PEND_LEN = 200; // 20 cm

const DEFAULT_YAW = 0.0;
const DEFAULT_PITCH = 0.36;
const CAM_DIST = 1150;
const TARGET = { x: 0, y: 120, z: 35 };

let yaw = DEFAULT_YAW;
let pitch = DEFAULT_PITCH;
let activePointerId = null;
let lastX = 0, lastY = 0;

c3d.addEventListener('pointerdown', e => {
  if (activePointerId !== null) return;
  activePointerId = e.pointerId;
  lastX = e.clientX;
  lastY = e.clientY;
  c3d.setPointerCapture(e.pointerId);
});
c3d.addEventListener('pointermove', e => {
  if (e.pointerId !== activePointerId) return;
  const dx = e.clientX - lastX;
  const dy = e.clientY - lastY;
  lastX = e.clientX;
  lastY = e.clientY;
  yaw -= dx * 0.0085;
  pitch = Math.max(-1.35, Math.min(1.35, pitch + dy * 0.0085));
});
function endDrag(e) {
  if (e.pointerId === activePointerId) {
    if (c3d.hasPointerCapture(e.pointerId)) c3d.releasePointerCapture(e.pointerId);
    activePointerId = null;
  }
}
c3d.addEventListener('pointerup', endDrag);
c3d.addEventListener('pointercancel', endDrag);

document.getElementById('resetCam').addEventListener('click', () => {
  yaw = DEFAULT_YAW;
  pitch = DEFAULT_PITCH;
});

function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }; }
function dot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
function cross(a, b) {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x
  };
}
function norm(v) {
  const l = Math.hypot(v.x, v.y, v.z) || 1;
  return { x: v.x / l, y: v.y / l, z: v.z / l };
}

function getCameraBasis() {
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const pos = {
    x: TARGET.x + CAM_DIST * cp * sy,
    y: TARGET.y + CAM_DIST * sp,
    z: TARGET.z + CAM_DIST * cp * cy
  };
  const forward = norm(sub(TARGET, pos));
  const worldUp = { x: 0, y: 1, z: 0 };
  const right = norm(cross(forward, worldUp));
  const up = cross(right, forward);
  return { pos, right, up, forward };
}

function project(p, cam, w, h) {
  const rel = sub(p, cam.pos);
  const cx = dot(rel, cam.right);
  const cy = dot(rel, cam.up);
  const cz = dot(rel, cam.forward);
  const fov = Math.min(w, h) * 1.25;
  const zSafe = Math.max(40, cz);
  const s = fov / zSafe;
  return { x: w * 0.5 + cx * s, y: h * 0.5 - cy * s, z: cz, s };
}

function drawSeg3D(a, b, cam, w, h, color, width) {
  const pa = project(a, cam, w, h), pb = project(b, cam, w, h);
  ctx3d.strokeStyle = color;
  ctx3d.lineWidth = width;
  ctx3d.lineCap = 'round';
  ctx3d.beginPath();
  ctx3d.moveTo(pa.x, pa.y);
  ctx3d.lineTo(pb.x, pb.y);
  ctx3d.stroke();
}

function resizeCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const cssW = Math.max(1, canvas.clientWidth || 300);
  const cssH = Number(canvas.dataset.cssH || 200);
  const w = Math.round(cssW * dpr);
  const h = Math.round(cssH * dpr);
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  return { w, h, dpr };
}

function render3D() {
  const { w, h, dpr } = resizeCanvas(c3d);
  const cam = getCameraBasis();
  ctx3d.clearRect(0, 0, w, h);

  const floorY = -120;

  ctx3d.strokeStyle = '#1e293b';
  ctx3d.lineWidth = 1 * dpr;
  for (let g = -320; g <= 320; g += 80) {
    const p1 = project({ x: g, y: floorY, z: -220 }, cam, w, h);
    const p2 = project({ x: g, y: floorY, z: 420 }, cam, w, h);
    ctx3d.beginPath(); ctx3d.moveTo(p1.x, p1.y); ctx3d.lineTo(p2.x, p2.y); ctx3d.stroke();

    const p3 = project({ x: -320, y: floorY, z: g + 100 }, cam, w, h);
    const p4 = project({ x: 320, y: floorY, z: g + 100 }, cam, w, h);
    ctx3d.beginPath(); ctx3d.moveTo(p3.x, p3.y); ctx3d.lineTo(p4.x, p4.y); ctx3d.stroke();
  }

  const phi = tele.ph * Math.PI / 180;
  const theta = -tele.th * Math.PI / 180;

  const base = { x: 0, y: floorY, z: 0 };
  const pivot = { x: 0, y: floorY + BASE_H, z: 0 };

  const armX = Math.sin(phi);
  const armZ = Math.cos(phi);

  const axisX = Math.cos(phi);
  const axisZ = -Math.sin(phi);

  const armTip = {
    x: pivot.x + ARM_LEN * armX,
    y: pivot.y,
    z: pivot.z + ARM_LEN * armZ
  };

  const pendTip = {
    x: armTip.x + PEND_LEN * Math.sin(theta) * axisX,
    y: armTip.y + PEND_LEN * Math.cos(theta),
    z: armTip.z + PEND_LEN * Math.sin(theta) * axisZ
  };

  drawSeg3D(base, pivot, cam, w, h, '#d6c7b2', 10 * dpr);
  drawSeg3D(pivot, armTip, cam, w, h, '#f8fafc', 8 * dpr);
  drawSeg3D(armTip, pendTip, cam, w, h, '#d6c7b2', 5 * dpr);

  const pTip = project(pendTip, cam, w, h);
  ctx3d.fillStyle = '#ef4444';
  ctx3d.beginPath();
  ctx3d.arc(pTip.x, pTip.y, 11 * dpr, 0, Math.PI * 2);
  ctx3d.fill();
}

// --- Auto-Scaling Zeitreihen-Plots ---
function createAutoScaler(minSpan, symmetricZero = false, smoothAlpha = 0.18) {
  let curMin = -minSpan * 0.5;
  let curMax =  minSpan * 0.5;
  let initialized = false;

  return function computeRange(seriesList) {
    if (hist.count === 0) return { minV: -minSpan * 0.5, maxV: minSpan * 0.5 };

    let rawMin = Infinity;
    let rawMax = -Infinity;
    for (const s of seriesList) {
      for (let i = 0; i < hist.count; i++) {
        const bufIdx = (hist.idx - hist.count + i + HIST_LEN) % HIST_LEN;
        const v = s.data[bufIdx];
        if (!Number.isFinite(v)) continue;
        if (v < rawMin) rawMin = v;
        if (v > rawMax) rawMax = v;
      }
    }
    if (!Number.isFinite(rawMin) || !Number.isFinite(rawMax)) {
      return { minV: curMin, maxV: curMax };
    }

    let targetMin, targetMax;
    if (symmetricZero) {
      const absMax = Math.max(Math.abs(rawMin), Math.abs(rawMax), minSpan * 0.5);
      const pad = absMax * 0.12;
      targetMin = -(absMax + pad);
      targetMax =  (absMax + pad);
    } else {
      let span = rawMax - rawMin;
      if (span < minSpan) {
        const mid = 0.5 * (rawMin + rawMax);
        targetMin = mid - minSpan * 0.5;
        targetMax = mid + minSpan * 0.5;
      } else {
        const pad = span * 0.12;
        targetMin = rawMin - pad;
        targetMax = rawMax + pad;
      }
    }

    if (!initialized) {
      curMin = targetMin;
      curMax = targetMax;
      initialized = true;
    } else {
      curMin += (targetMin - curMin) * smoothAlpha;
      curMax += (targetMax - curMax) * smoothAlpha;
    }
    return { minV: curMin, maxV: curMax };
  };
}

const scaleAngle   = createAutoScaler(20, true);
const scaleSpeed   = createAutoScaler(100, true);
const scaleCurrent = createAutoScaler(0.5, true);

function formatRange(minV, maxV, unit) {
  const prec = Math.max(Math.abs(minV), Math.abs(maxV)) < 2 ? 2 : 0;
  return `[${minV.toFixed(prec)} .. ${maxV.toFixed(prec)}] ${unit}`;
}

function drawSeriesAuto(canvas, labelEl, unit, scaler, seriesList) {
  const { w, h, dpr } = resizeCanvas(canvas);
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, w, h);

  const { minV, maxV } = scaler(seriesList);
  const span = Math.max(1e-6, maxV - minV);
  if (labelEl) labelEl.textContent = formatRange(minV, maxV, unit);

  if (minV < 0 && maxV > 0) {
    const zeroY = h * (maxV / span);
    ctx.strokeStyle = '#263244';
    ctx.lineWidth = 1 * dpr;
    ctx.beginPath();
    ctx.moveTo(0, zeroY);
    ctx.lineTo(w, zeroY);
    ctx.stroke();
  }

  if (hist.count < 2) return;

  for (const s of seriesList) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 1.6 * dpr;
    ctx.beginPath();
    for (let i = 0; i < hist.count; i++) {
      const bufIdx = (hist.idx - hist.count + i + HIST_LEN) % HIST_LEN;
      const val = s.data[bufIdx];
      const normVal = (val - minV) / span;
      const x = (i / (HIST_LEN - 1)) * w;
      const y = h - normVal * h;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }
}

const pAngle = document.getElementById('pAngle');
const pSpeed = document.getElementById('pSpeed');
const pCurrent = document.getElementById('pCurrent');
const rngAngle = document.getElementById('rngAngle');
const rngSpeed = document.getElementById('rngSpeed');
const rngCurrent = document.getElementById('rngCurrent');

function frameLoop() {
  render3D();
  drawSeriesAuto(pAngle, rngAngle, '°', scaleAngle, [
    { data: hist.th, color: '#22d3ee' },
    { data: hist.ph, color: '#facc15' }
  ]);
  drawSeriesAuto(pSpeed, rngSpeed, '°/s', scaleSpeed, [
    { data: hist.thd, color: '#e879f9' },
    { data: hist.phd, color: '#fb923c' }
  ]);
  drawSeriesAuto(pCurrent, rngCurrent, 'A', scaleCurrent, [
    { data: hist.cur, color: '#4ade80' }
  ]);
  requestAnimationFrame(frameLoop);
}
requestAnimationFrame(frameLoop);
</script>
</body>
</html>)HTML";

void ws_tx_task(void* /*arg*/) {
    TickType_t last_send = 0;

    while (!s_tx_stop) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
        if (s_tx_stop) break;

        const TickType_t now = xTaskGetTickCount();
        if (last_send != 0 && (now - last_send) < TX_MIN_INTERVAL) {
            vTaskDelay(TX_MIN_INTERVAL - (now - last_send));
        }

        WireFrame frame{};
        bool have_frame = false;

        portENTER_CRITICAL(&s_tx_mux);
        if (s_tx_dirty) {
            frame = s_tx_frame;
            s_tx_dirty = false;
            have_frame = true;
        }
        portEXIT_CRITICAL(&s_tx_mux);

        if (!have_frame) continue;

        httpd_handle_t server = nullptr;
        if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            server = s_server;
            xSemaphoreGive(s_mutex);
        }
        if (!server) continue;

        size_t client_count = MAX_FD_TRACKED;
        int client_fds[MAX_FD_TRACKED]{};
        if (httpd_get_client_list(server, &client_count, client_fds) != ESP_OK) {
            continue;
        }

        httpd_ws_frame_t pkt{};
        pkt.type = HTTPD_WS_TYPE_BINARY;
        pkt.payload = reinterpret_cast<uint8_t*>(&frame);
        pkt.len = sizeof(WireFrame);

        for (size_t i = 0; i < client_count; ++i) {
            const int fd = client_fds[i];
            if (fd < 0) continue;
            if (httpd_ws_get_fd_info(server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
                continue;
            }

            const esp_err_t err = httpd_ws_send_frame_async(server, fd, &pkt);
            if (err == ESP_OK) {
                clear_fd_fails(fd);
            } else {
                inc_fd_fails(fd);
                const int fails = get_fd_fails(fd);
                ESP_LOGW(TAG, "WS send fehlgeschlagen (fd=%d, fails=%d): %s",
                         fd, fails, esp_err_to_name(err));
                if (fails >= MAX_FD_FAILURES) {
                    httpd_sess_trigger_close(server, fd);
                    clear_fd_fails(fd);
                }
            }
        }

        last_send = xTaskGetTickCount();
    }

    s_tx_task = nullptr;
    vTaskDelete(nullptr);
}

esp_err_t root_handler(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

esp_err_t ws_handler(httpd_req_t* req) {
    const int sockfd = httpd_req_to_sockfd(req);

    if (req->method == HTTP_GET) {
        clear_fd_fails(sockfd);
        ESP_LOGI(TAG, "WS Client verbunden (fd=%d)", sockfd);
        return ESP_OK;
    }

    httpd_ws_frame_t frame{};
    const esp_err_t ret = httpd_ws_recv_frame(req, &frame, 0);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "WS recv fehlgeschlagen (fd=%d): %s", sockfd, esp_err_to_name(ret));
        clear_fd_fails(sockfd);
        return ret;
    }

    if (frame.type == HTTPD_WS_TYPE_CLOSE) {
        ESP_LOGI(TAG, "WS Client geschlossen (fd=%d)", sockfd);
        clear_fd_fails(sockfd);
        httpd_sess_trigger_close(req->handle, sockfd);
        return ESP_OK;
    }
    return ESP_OK;
}

void wifi_event_handler(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        auto* ev = static_cast<wifi_event_ap_staconnected_t*>(data);
        ESP_LOGI(TAG, "STA verbunden (" MACSTR "), AID=%d", MAC2STR(ev->mac), ev->aid);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        auto* ev = static_cast<wifi_event_ap_stadisconnected_t*>(data);
        ESP_LOGI(TAG, "STA getrennt (" MACSTR "), AID=%d", MAC2STR(ev->mac), ev->aid);
    }
}

} // namespace

namespace telemetry_ap {

esp_err_t start(const char* ssid,
                const char* password,
                uint8_t channel,
                uint8_t max_conn,
                const char* hostname) {
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
        if (!s_mutex) return ESP_ERR_NO_MEM;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_server) {
        xSemaphoreGive(s_mutex);
        return ESP_OK;
    }
    xSemaphoreGive(s_mutex);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_ap_netif = esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, nullptr));

    wifi_config_t wifi_cfg{};
    std::snprintf(reinterpret_cast<char*>(wifi_cfg.ap.ssid), sizeof(wifi_cfg.ap.ssid), "%s", ssid);
    wifi_cfg.ap.ssid_len = static_cast<uint8_t>(std::strlen(reinterpret_cast<char*>(wifi_cfg.ap.ssid)));
    wifi_cfg.ap.channel = channel;
    wifi_cfg.ap.max_connection = std::min<uint8_t>(max_conn, MAX_WS_CLIENTS);
    wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;

    if (password && std::strlen(password) >= 8) {
        std::snprintf(reinterpret_cast<char*>(wifi_cfg.ap.password), sizeof(wifi_cfg.ap.password), "%s", password);
        wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    // mDNS nach AP-Start registrieren (nicht fatal, falls Komponente fehlt)
    start_mdns(hostname);

    httpd_config_t http_cfg = HTTPD_DEFAULT_CONFIG();
    http_cfg.core_id = 0;
    http_cfg.task_priority = 4;
    http_cfg.max_open_sockets = std::min<int>(MAX_WS_CLIENTS + 3, 7);
    http_cfg.lru_purge_enable = true;

    httpd_handle_t server = nullptr;
    ESP_ERROR_CHECK(httpd_start(&server, &http_cfg));

    httpd_uri_t root_uri{
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler,
        .user_ctx = nullptr,
        .is_websocket = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol = nullptr,
    };
    httpd_uri_t ws_uri{
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .user_ctx = nullptr,
        .is_websocket = true,
        .handle_ws_control_frames = false,
        .supported_subprotocol = nullptr,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &root_uri));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &ws_uri));

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_server = server;
    s_tx_stop = false;
    xSemaphoreGive(s_mutex);

    if (!s_tx_task) {
        BaseType_t ok = xTaskCreatePinnedToCore(
            ws_tx_task, "ws_tx_task", 4096, nullptr, 3, &s_tx_task, 0);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "ws_tx_task konnte nicht gestartet werden");
            return ESP_ERR_NO_MEM;
        }
    }

    ESP_LOGI(TAG, "SoftAP '%s' aktiv. Browser: http://192.168.4.1/ oder http://%s.local/",
             ssid, (hostname && hostname[0] != '\0') ? hostname : "pendel");
    return ESP_OK;
}

void stop() {
    s_tx_stop = true;
    TaskHandle_t tx = s_tx_task;
    if (tx) {
        xTaskNotifyGive(tx);
    }

    httpd_handle_t server = nullptr;
    if (s_mutex) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        server = s_server;
        s_server = nullptr;
        xSemaphoreGive(s_mutex);
    }
    if (server) {
        httpd_stop(server);
    }

    if (s_mdns_started) {
        mdns_free();
        s_mdns_started = false;
    }

    esp_wifi_stop();
    esp_wifi_deinit();
    if (s_mutex) {
        vSemaphoreDelete(s_mutex);
        s_mutex = nullptr;
    }
}

void publish(const TelemetrySnapshot& snap) {
    if (!s_mutex) return;

    WireFrame wf = to_wire_frame(snap);

    portENTER_CRITICAL(&s_tx_mux);
    s_latest = snap;
    s_has_frame = true;
    s_tx_frame = wf;
    s_tx_dirty = true;
    TaskHandle_t tx = s_tx_task;
    portEXIT_CRITICAL(&s_tx_mux);

    if (tx) {
        xTaskNotifyGive(tx);
    }
}

} // namespace telemetry_ap