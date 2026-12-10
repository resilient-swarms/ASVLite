// visualization_stream.cpp
// Self-contained HTTP/SSE visualizer for the ASVLite C++20 API.
//
// Build (from repo root in WSL2):
//   g++ -std=c++20 -O2 \
//     -Icpp_current/include -I/usr/include/eigen3 \
//     cpp_current/visualization_stream.cpp -o /tmp/asvlite_vis -lpthread
//
// Run:   /tmp/asvlite_vis
// View:  http://localhost:8765/        (in any browser)
//
// Architecture:
//   - Background thread runs ASVLite at real-time pace (40 ms/step).
//   - Every 5 steps (200 ms) a Snapshot is published to g_snap.
//   - Main thread accepts HTTP connections; each client gets its own thread.
//   - GET /        → serves the embedded HTML page.
//   - GET /events  → SSE stream: one "data: <JSON>\n\n" per new snapshot.
//   - Multiple clients and reconnects are fully supported.
//
// To add more ASVs or change the sea state, replace run_simulation() with
// a function that populates Snapshot::asvs from your own sources.

#include "ASVLite/asv.h"
#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <netinet/in.h>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

constexpr int         kPort         = 8765;
constexpr std::size_t kWaveN        = 15;
constexpr int         kGridN        = 101;    // 61×61 grid = 30 m square at 0.5 m spacing
constexpr double      kGridSpacing  = 0.5;
constexpr int         kSimStepMs    = 40;    // must match AsvDynamics::time_step_size
constexpr int         kSnapEvery    = 1;     // snapshot every step = 25 Hz (smooth)

// ── Snapshot types ──────────────────────────────────────────────────────────

struct AsvState {
    int    id{};
    double x{}, y{}, z{};
    double roll{}, pitch{}, yaw_N{};  // yaw_N: clockwise from North (radians)
    double L_wl{}, B_wl{};
    double D{},   T{};
};

struct Snapshot {
    double time{};
    double hs{};
    double wave_heading_N{};
    int    seed{};
    int    grid_rows{kGridN}, grid_cols{kGridN};
    double spacing{kGridSpacing};
    double grid_ox{}, grid_oy{};  // world position of col=0, row=0
    std::vector<AsvState> asvs;
    std::vector<float>    elevation;  // row-major, kGridN × kGridN
};

// ── Shared state ────────────────────────────────────────────────────────────

std::mutex                      g_mtx;
std::shared_ptr<const Snapshot> g_snap;
std::atomic<bool>               g_running{true};
std::atomic<bool>               g_paused{false};
std::atomic<bool>               g_restart{false};

// ── Utilities ───────────────────────────────────────────────────────────────

static void send_all(int fd, std::string_view data) {
    std::size_t off = 0;
    while (off < data.size()) {
        ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
        if (n <= 0) throw std::runtime_error("send failed");
        off += static_cast<std::size_t>(n);
    }
}

static std::string snap_to_json(const Snapshot& s) {
    std::string j;
    j.reserve(s.elevation.size() * 7 + 512);
    char tmp[64];

    j += "{\"time\":";
    snprintf(tmp, sizeof tmp, "%.4f", s.time); j += tmp;
    j += ",\"sea\":{\"hs\":";
    snprintf(tmp, sizeof tmp, "%.3f", s.hs); j += tmp;
    j += ",\"heading_N\":";
    snprintf(tmp, sizeof tmp, "%.6f", s.wave_heading_N); j += tmp;
    j += ",\"seed\":"; j += std::to_string(s.seed);
    j += "},\"grid\":{\"rows\":"; j += std::to_string(s.grid_rows);
    j += ",\"cols\":"; j += std::to_string(s.grid_cols);
    j += ",\"spacing\":";
    snprintf(tmp, sizeof tmp, "%.3f", s.spacing); j += tmp;
    j += ",\"ox\":";  snprintf(tmp, sizeof tmp, "%.4f", s.grid_ox); j += tmp;
    j += ",\"oy\":";  snprintf(tmp, sizeof tmp, "%.4f", s.grid_oy); j += tmp;
    j += "},\"asvs\":[";
    for (std::size_t i = 0; i < s.asvs.size(); ++i) {
        if (i) j += ',';
        const auto& a = s.asvs[i];
        j += "{\"id\":"; j += std::to_string(a.id);
        j += ",\"x\":"; snprintf(tmp,sizeof tmp,"%.4f",a.x); j+=tmp;
        j += ",\"y\":"; snprintf(tmp,sizeof tmp,"%.4f",a.y); j+=tmp;
        j += ",\"z\":"; snprintf(tmp,sizeof tmp,"%.4f",a.z); j+=tmp;
        j += ",\"roll\":";  snprintf(tmp,sizeof tmp,"%.5f",a.roll);  j+=tmp;
        j += ",\"pitch\":"; snprintf(tmp,sizeof tmp,"%.5f",a.pitch); j+=tmp;
        j += ",\"yaw_N\":"; snprintf(tmp,sizeof tmp,"%.5f",a.yaw_N); j+=tmp;
        j += ",\"L_wl\":";  snprintf(tmp,sizeof tmp,"%.3f",a.L_wl);  j+=tmp;
        j += ",\"B_wl\":";  snprintf(tmp,sizeof tmp,"%.3f",a.B_wl);  j+=tmp;
        j += ",\"D\":";    snprintf(tmp,sizeof tmp,"%.3f",a.D);    j+=tmp;
        j += ",\"T\":";    snprintf(tmp,sizeof tmp,"%.3f",a.T);    j+=tmp;
        j += '}';
    }
    j += "],\"elevation\":[";
    for (std::size_t i = 0; i < s.elevation.size(); ++i) {
        if (i) j += ',';
        snprintf(tmp, sizeof tmp, "%.3f", s.elevation[i]);
        j += tmp;
    }
    j += "]}";
    return j;
}

// ── Simulation ──────────────────────────────────────────────────────────────
// Replace this function to integrate SeaSyncSquad / StormExplorers sources.
// The only contract: periodically publish a Snapshot to g_snap under g_mtx.

static void run_simulation() {
    while (g_running.load()) {
    g_restart.store(false);

    constexpr double kHs      = 2.0;
    constexpr double kHeadN   = 0.0;
    constexpr int    kSeed    = 42;

    const ASVLite::SeaSurface<kWaveN> sea{kHs, kHeadN, kSeed};
    const ASVLite::AsvSpecification spec{.L_wl=0.3, .B_wl=0.3, .D=0.3, .T=0.1};
    ASVLite::Asv<kWaveN> asv0{spec, &sea, { 0.0, 0.0, 0.0}, {0.0, 0.0,  0.0  }};  // yaw_N=0 (North)
    ASVLite::Asv<kWaveN> asv1{spec, &sea, {20.0, 0.0, 0.0}, {0.0, 0.0,  0.0  }};  // yaw_N=0 (North)

    const ASVLite::Geometry::Coordinates3D zero3d{};
    const ASVLite::Geometry::Coordinates3D thrust_pos{0.0, 0.0, 0.0};
    const ASVLite::Geometry::Coordinates3D thrust_fwd{0.1, 0.0, 0.0};
    const int half = (kGridN - 1) / 2;

    for (int step = 1; g_running.load() && !g_restart.load(); ++step) {
        if (!g_paused.load()) {
        asv0.step_simulation(thrust_pos, thrust_fwd);
        asv1.step_simulation(zero3d, zero3d);
        }

        if (!g_paused.load() && step % kSnapEvery == 0) {
            auto snap = std::make_shared<Snapshot>();
            snap->time           = asv0.get_time();
            snap->hs             = kHs;
            snap->wave_heading_N = kHeadN;
            snap->seed           = kSeed;

            auto addAsv = [&](int id, ASVLite::Asv<kWaveN>& asv) {
                const auto pos = asv.get_position();
                const auto att = asv.get_attitude();
                snap->asvs.push_back({
                    .id    = id,
                    .x     = pos.keys.x, .y = pos.keys.y, .z = pos.keys.z,
                    .roll  = att.keys.x, .pitch = att.keys.y, .yaw_N = att.keys.z,
                    .L_wl  = spec.L_wl,  .B_wl = spec.B_wl,
                    .D     = spec.D,      .T    = spec.T
                });
            };
            addAsv(0, asv0);
            addAsv(1, asv1);

            // Dynamic grid: encompass all ASVs + margin, capped at 1 km x 1 km
            double asvMinX = snap->asvs[0].x, asvMaxX = snap->asvs[0].x;
            double asvMinY = snap->asvs[0].y, asvMaxY = snap->asvs[0].y;
            for (const auto& a : snap->asvs) {
                asvMinX = std::min(asvMinX, a.x); asvMaxX = std::max(asvMaxX, a.x);
                asvMinY = std::min(asvMinY, a.y); asvMaxY = std::max(asvMaxY, a.y);
            }
            const double spreadX = asvMaxX - asvMinX;
            const double spreadY = asvMaxY - asvMinY;
            const double marginX = std::max(25.0, spreadX * 0.4);
            const double marginY = std::max(25.0, spreadY * 0.4);
            const double extentX = std::min(spreadX + 2.0*marginX, 1000.0);
            const double extentY = std::min(spreadY + 2.0*marginY, 1000.0);
            const double dynSpacing = std::max(extentX, extentY) / (kGridN - 1);
            const double midX = (asvMinX + asvMaxX) * 0.5;
            const double midY = (asvMinY + asvMaxY) * 0.5;
            snap->spacing = dynSpacing;
            snap->grid_ox = midX - half * dynSpacing;
            snap->grid_oy = midY - half * dynSpacing;

            snap->elevation.resize(static_cast<std::size_t>(kGridN * kGridN));
            for (int row = 0; row < kGridN; ++row) {
                for (int col = 0; col < kGridN; ++col) {
                    const ASVLite::Geometry::Coordinates3D pt{
                        snap->grid_ox + col * dynSpacing,
                        snap->grid_oy + row * dynSpacing,
                        0.0};
                    snap->elevation[static_cast<std::size_t>(row * kGridN + col)] =
                        static_cast<float>(sea.get_elevation(pt, snap->time));
                }
            }

            std::lock_guard lock{g_mtx};
            g_snap = std::move(snap);
        }

        ::usleep(static_cast<useconds_t>(kSimStepMs) * 1000u);
    }
    } // outer restart loop
}

// ── Embedded HTML ───────────────────────────────────────────────────────────
// Kept in sync with visualization/web/index.html.

static const std::string kHtml = R"VIZHTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ASVLite live</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#000000;color:#cde0e8;font-family:system-ui,sans-serif;display:flex;flex-direction:column;height:100vh;overflow:hidden}
#hdr{display:flex;gap:.5rem;align-items:center;padding:.35rem .7rem;background:#0d1f2e;font-size:.8rem;flex-wrap:wrap;flex-shrink:0}
#hdr b{color:#81d4fa}
#info{color:#88a8b4;flex:1;min-width:0;overflow:hidden;white-space:nowrap;text-overflow:ellipsis}
#views{display:flex;gap:3px}
.vbtn{background:#1a3148;border:1px solid #2a4a68;color:#88a8b4;padding:2px 10px;border-radius:3px;cursor:pointer;font-size:.78rem}
.vbtn.active{background:#1565c0;border-color:#42a5f5;color:#e3f2fd}
#ctrl{display:flex;gap:3px}
.cbtn{background:#1a3148;border:1px solid #2a4a68;color:#88a8b4;padding:2px 10px;border-radius:3px;cursor:pointer;font-size:.78rem}
.cbtn:hover{background:#1e3d5c}
.cbtn.paused{background:#3a1208;border-color:#bf360c;color:#ff8a65}
#wrap{flex:1;position:relative;overflow:hidden}
canvas{display:block;position:absolute;top:0;left:0;width:100%;height:100%}
#dbg{position:absolute;top:4px;right:6px;font-size:.72rem;color:#5ba0cc;pointer-events:none;text-align:right;line-height:1.5;text-shadow:0 0 4px #000}
#err{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);background:#2a0a0a;color:#ef9a9a;padding:1rem;border-radius:6px;font-size:.82rem;white-space:pre;display:none}
</style>
</head>
<body>
<div id="hdr">
  <b>ASVLite</b>
  <div id="views"></div>
  <div id="ctrl">
    <button id="btn-pause" class="cbtn" onclick="togglePause()">Pause</button>
    <button class="cbtn" onclick="doRestart()">Restart</button>
  </div>
  <span id="info">Connecting...</span>
</div>
<div id="wrap">
  <canvas id="cv"></canvas>
  <div id="dbg"></div>
  <div id="err"></div>
</div>
<script>
"use strict";

// ---- globals ----------------------------------------------------------------
var cv   = document.getElementById('cv');
var ctx  = cv.getContext('2d');
var info = document.getElementById('info');
var dbg  = document.getElementById('dbg');
var errDiv = document.getElementById('err');
var viewsEl = document.getElementById('views');

var latest = null;
var needsDraw = false;
var viewMode = null;   // null = all, integer = follow that ASV
var zoom = 1, panX = 0, panY = 0;
var viewBtnsN = 0;
var frameCount = 0;
var W = 0, H = 0;

var yFac = 0.36;
var zScale = 0.85;
var waveZExag = 3;

var ASV_FILL = ['#ff7043'];
var ASV_SIDE = ['#bf360c'];

var simPaused = false;
var pauseBtn  = document.getElementById('btn-pause');

function togglePause() {
  fetch(simPaused ? '/resume' : '/pause')
    .then(function(r){return r.json();})
    .then(function(d){
      simPaused = (d.state === 'paused');
      pauseBtn.textContent = simPaused ? 'Resume' : 'Pause';
      pauseBtn.classList.toggle('paused', simPaused);
    });
}
function doRestart() {
  fetch('/restart')
    .then(function(r){return r.json();})
    .then(function(){
      simPaused = false;
      pauseBtn.textContent = 'Pause';
      pauseBtn.classList.remove('paused');
    });
}

// ---- error display ----------------------------------------------------------
function showErr(msg) {
  errDiv.textContent = msg;
  errDiv.style.display = 'block';
}

// ---- canvas resize ----------------------------------------------------------
function resize() {
  var dpr = window.devicePixelRatio || 1;
  var r = cv.getBoundingClientRect();
  W = r.width; H = r.height;
  cv.width  = Math.round(W * dpr);
  cv.height = Math.round(H * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  needsDraw = true;
}
window.addEventListener('resize', resize);
// Defer first resize until layout is done
window.addEventListener('load', resize);
setTimeout(resize, 0);

// ---- view buttons -----------------------------------------------------------
function setView(mode) {
  viewMode = mode;
  if (mode === null) { panX = 0; panY = 0; }
  document.querySelectorAll('.vbtn').forEach(function(b) {
    b.classList.toggle('active', b.dataset.view === String(mode));
  });
  needsDraw = true;
}

function buildViewButtons(n) {
  if (viewBtnsN === n) return;
  viewBtnsN = n;
  viewsEl.innerHTML = '';
  function makeBtn(label, mode) {
    var b = document.createElement('button');
    b.className = 'vbtn' + (viewMode === mode ? ' active' : '');
    b.dataset.view = String(mode);
    b.textContent = label;
    b.onclick = function() { setView(mode); };
    viewsEl.appendChild(b);
  }
  makeBtn('All', null);
  for (var i = 0; i < n; i++) makeBtn('ASV ' + i, i);
}

// ---- SSE --------------------------------------------------------------------
var SSE_URL = (location.port === '8765') ? '/events' : 'http://localhost:8765/events';
var evtSrc;
function connect() {
  evtSrc = new EventSource(SSE_URL);
  evtSrc.onopen = function() { info.textContent = 'Connected'; };
  evtSrc.onmessage = function(e) {
    try {
      latest = JSON.parse(e.data);
      needsDraw = true;
    } catch(ex) {
      showErr('JSON parse error: ' + ex.message);
    }
  };
  evtSrc.onerror = function() { info.textContent = 'SSE error - reconnecting...'; };
}
connect();

// ---- isometric helpers ------------------------------------------------------
function isoX(col, row) {
  return (col - row) * scl;
}
function isoY(col, row, z) {
  return (col + row) * scl * yFac - z * (scl / spc) * zScale;
}

// grid-level globals set each frame
var scl = 1, spc = 1;

function iso(col, row, z) {
  return { x: cx + isoX(col, row), y: cy + isoY(col, row, z) };
}

var cx = 0, cy = 0;

// ---- ASV draw ---------------------------------------------------------------
function drawAsv(sx, sy, yaw_N, B_wl, D, T, colorIdx) {
  var r = B_wl / 2;
  var freeboard = D - T;
  if (freeboard < 0) freeboard = 0;
  var k = scl / spc;
  var aRaw = r * k * Math.SQRT2;
  var boost = aRaw < 15 ? (15 / (aRaw || 0.001)) : 1;
  var a = aRaw * boost;
  var b = a * yFac;
  var dz = freeboard * boost * k * zScale * waveZExag;
  var ci = (colorIdx || 0) % ASV_FILL.length;
  if (dz > 0.5) {
    ctx.beginPath();
    ctx.ellipse(sx, sy, a, b, 0, 0, Math.PI);
    ctx.lineTo(sx - a, sy + dz);
    ctx.ellipse(sx, sy + dz, a, b, 0, Math.PI, 0, true);
    ctx.closePath();
    ctx.fillStyle = ASV_SIDE[ci];
    ctx.fill();
  }
  ctx.beginPath();
  ctx.ellipse(sx, sy, a, b, 0, 0, Math.PI * 2);
  ctx.fillStyle = ASV_FILL[ci];
  ctx.strokeStyle = '#ffe0cc';
  ctx.lineWidth = 1.5;
  ctx.fill(); ctx.stroke();
  // bow dot
  var s = Math.sin(yaw_N), c = Math.cos(yaw_N);
  var bowX = sx + (s - c) * r * boost * k;
  var bowY = sy + (s + c) * r * boost * k * yFac;
  ctx.beginPath(); ctx.arc(bowX, bowY, 2.5, 0, Math.PI * 2);
  ctx.fillStyle = '#fff'; ctx.fill();
}

// ---- compass ----------------------------------------------------------------
function drawCompass() {
  var ox = 54, oy = 54, arm = 26;
  var dirs = [
    {l:'N',dc:0,dr:1,  col:'#a5d6a7'},
    {l:'E',dc:1,dr:0,  col:'#90caf9'},
    {l:'S',dc:0,dr:-1, col:'rgba(165,214,167,.4)'},
    {l:'W',dc:-1,dr:0, col:'rgba(144,202,249,.4)'}
  ];
  var len12 = Math.sqrt(1 + yFac * yFac);
  ctx.save();
  ctx.font = 'bold 10px system-ui';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  for (var i = 0; i < dirs.length; i++) {
    var d = dirs[i];
    var dx = (d.dc - d.dr) * arm / len12;
    var dy = (d.dc + d.dr) * arm * yFac / len12;
    var ex = ox + dx, ey = oy + dy;
    var nx = dx / arm * len12, ny = dy / arm * len12;
    var hw = arm * 0.13, hl = arm * 0.28;
    ctx.strokeStyle = d.col; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ex, ey); ctx.stroke();
    ctx.fillStyle = d.col;
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex - nx*hl - ny*hw, ey - ny*hl + nx*hw);
    ctx.lineTo(ex - nx*hl + ny*hw, ey - ny*hl - nx*hw);
    ctx.closePath(); ctx.fill();
    ctx.fillText(d.l, ex + nx*arm*0.38, ey + ny*arm*0.38);
  }
  ctx.restore();
}

// ---- world grid -------------------------------------------------------------
// Compute nice tick interval for a given world span
function gridTick(spc, cells) {
  var span = (cells - 1) * spc;
  var raw  = span / 6;
  var mag  = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 0.01))));
  var n    = raw / mag;
  return n < 1.5 ? mag : n < 3.5 ? 2*mag : n < 7.5 ? 5*mag : 10*mag;
}

// Draw grid lines at z=0 — called BEFORE ocean quads so waves naturally cover them
function drawGridLines(rows, cols, spc, gox, goy) {
  var tick = gridTick(spc, cols);
  ctx.save();
  ctx.lineWidth = 0.5;
  ctx.strokeStyle = 'rgba(50,100,140,0.4)';

  var wy0 = Math.ceil(goy / tick) * tick;
  for (var wy = wy0; wy <= goy + (rows-1)*spc + 1e-6; wy += tick) {
    var row = (wy - goy) / spc;
    if (row < 0 || row > rows-1) continue;
    var p0 = iso(0, row, 0), p1 = iso(cols-1, row, 0);
    ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
  }
  var wx0 = Math.ceil(gox / tick) * tick;
  for (var wx = wx0; wx <= gox + (cols-1)*spc + 1e-6; wx += tick) {
    var col = (wx - gox) / spc;
    if (col < 0 || col > cols-1) continue;
    var p0 = iso(col, 0, 0), p1 = iso(col, rows-1, 0);
    ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
  }
  ctx.restore();
}

// Draw border + coordinate labels — called AFTER ocean quads so labels stay readable
function drawGridEdges(rows, cols, spc, gox, goy) {
  var tick = gridTick(spc, cols);
  ctx.save();
  ctx.font = '9px system-ui';

  // Coordinate labels along left edge (col=0, EW lines) and right edge (row=0, NS lines)
  ctx.fillStyle = '#5090b0';
  var wy0 = Math.ceil(goy / tick) * tick;
  for (var wy = wy0; wy <= goy + (rows-1)*spc + 1e-6; wy += tick) {
    var row = (wy - goy) / spc;
    if (row < 0 || row > rows-1) continue;
    var p0 = iso(0, row, 0);
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    ctx.fillText(wy.toFixed(0)+'m', p0.x - 5, p0.y);
  }
  var wx0 = Math.ceil(gox / tick) * tick;
  for (var wx = wx0; wx <= gox + (cols-1)*spc + 1e-6; wx += tick) {
    var col = (wx - gox) / spc;
    if (col < 0 || col > cols-1) continue;
    var p0 = iso(col, 0, 0);
    ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    ctx.fillText(wx.toFixed(0)+'m', p0.x + 5, p0.y);
  }

  // Diamond border
  var tl = iso(0,0,0), tr = iso(cols-1,0,0), br = iso(cols-1,rows-1,0), bl = iso(0,rows-1,0);
  ctx.strokeStyle = 'rgba(70,130,170,0.55)';
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.moveTo(tl.x,tl.y); ctx.lineTo(tr.x,tr.y);
  ctx.lineTo(br.x,br.y); ctx.lineTo(bl.x,bl.y);
  ctx.closePath(); ctx.stroke();

  ctx.restore();
}

// ---- render loop ------------------------------------------------------------
function draw() {
  requestAnimationFrame(draw);
  if (!latest || !needsDraw) return;
  if (W < 10 || H < 10) { resize(); return; }
  needsDraw = false;
  frameCount++;

  try {
    _draw();
  } catch(ex) {
    showErr('Draw error: ' + ex.message + '\n' + (ex.stack || ''));
  }

  dbg.textContent = 'W=' + Math.round(W) + ' H=' + Math.round(H) +
    ' frames=' + frameCount + ' t=' + latest.time.toFixed(1) +
    's zoom=' + zoom.toFixed(2);
}

function _draw() {
  var d = latest;
  var rows  = d.grid.rows, cols = d.grid.cols;
  spc = d.grid.spacing;
  var gox = (d.grid.ox != null) ? d.grid.ox : -(cols-1)/2*spc;
  var goy = (d.grid.oy != null) ? d.grid.oy : -(rows-1)/2*spc;
  var elev = d.elevation;
  var asvs = d.asvs;

  buildViewButtons(asvs.length);

  var baseScale = Math.min(W, H) / (cols + rows) * 1.65;
  if (viewMode !== null) {
    // Follow view: show a fixed 60 m radius around the ASV regardless of swarm spread
    var visRadius = 60;
    scl = (W / 2) * spc / visRadius * zoom;
  } else {
    scl = baseScale * zoom;
  }

  var ghH = (rows + cols - 2) * scl * yFac;
  var cx0 = W * 0.5;
  var cy0 = (H - ghH) * 0.5;
  if (cy0 < 10) cy0 = 10;

  // Map ASVs to grid coords
  var asvG = [];
  for (var i = 0; i < asvs.length; i++) {
    var a = asvs[i];
    var gc = (a.x - gox) / spc;
    var gr = (a.y - goy) / spc;
    asvG.push({a:a, col:gc, row:gr, diag: Math.round(gc+gr)});
  }

  // Follow cam
  if (viewMode !== null && asvG[viewMode]) {
    var ag = asvG[viewMode];
    var topZ = (ag.a.z + (ag.a.D - ag.a.T)) * waveZExag;
    panX = -((ag.col - ag.row) * scl);
    panY = H/2 - cy0 - (ag.col + ag.row) * scl * yFac + topZ * (scl/spc) * zScale;
  }

  cx = cx0 + panX;
  cy = cy0 + panY;

  // Clear + background
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#000000'; ctx.fillRect(0, 0, W, H);

  // Grid lines drawn here so ocean quads naturally cover them (no overlay artifact)
  drawGridLines(rows, cols, spc, gox, goy);

  // Elevation range
  var eMin = Infinity, eMax = -Infinity;
  for (var j = 0; j < elev.length; j++) {
    if (elev[j] < eMin) eMin = elev[j];
    if (elev[j] > eMax) eMax = elev[j];
  }
  var eRange = eMax - eMin; if (eRange < 1e-6) eRange = 1e-6;

  // Painter back-to-front
  for (var sum = 0; sum < rows + cols - 2; sum++) {

    // 1. Wave quads first
    var rMin = sum - cols + 1; if (rMin < 0) rMin = 0;
    var rMax = sum;            if (rMax > rows - 2) rMax = rows - 2;
    for (var row = rMin; row <= rMax; row++) {
      var col = sum - row;
      if (col < 0 || col >= cols - 1) continue;

      var e00 = elev[ row    * cols + col    ];
      var e01 = elev[ row    * cols + col + 1];
      var e10 = elev[(row+1) * cols + col    ];
      var e11 = elev[(row+1) * cols + col + 1];
      var em  = (e00 + e01 + e10 + e11) * 0.25;
      var t   = (em - eMin) / eRange;
      var dE = e01 - e00, dN = e10 - e00;
      var lamb = Math.tanh((-dE - dN) * 2.0 / eRange);
      var lt = 0.55 + 0.28*t + 0.12*lamb;
      var pl = lamb > 0 ? lamb : 0;
      var rv = Math.min(255, Math.round(( 10 +  65*t + 15*pl) * lt));
      var gv = Math.min(255, Math.round(( 55 + 130*t + 25*pl) * lt));
      var bv = Math.min(255, Math.round((140 + 110*t + 10*pl) * lt));

      var p00 = iso(col,   row,   e00 * waveZExag);
      var p01 = iso(col+1, row,   e01 * waveZExag);
      var p11 = iso(col+1, row+1, e11 * waveZExag);
      var p10 = iso(col,   row+1, e10 * waveZExag);

      ctx.beginPath();
      ctx.moveTo(p00.x,p00.y); ctx.lineTo(p01.x,p01.y);
      ctx.lineTo(p11.x,p11.y); ctx.lineTo(p10.x,p10.y);
      ctx.closePath();
      ctx.fillStyle = 'rgb('+rv+','+gv+','+bv+')';
      ctx.fill();
    }

    // 2. ASVs on top at their diagonal
    for (var ai = 0; ai < asvG.length; ai++) {
      if (asvG[ai].diag !== sum) continue;
      var ag2 = asvG[ai];
      var tz = (ag2.a.z + (ag2.a.D - ag2.a.T)) * waveZExag;
      var sp = iso(ag2.col, ag2.row, tz);
      drawAsv(sp.x, sp.y, ag2.a.yaw_N, ag2.a.B_wl, ag2.a.D, ag2.a.T, ag2.a.id);
    }
  }

  // Border + coordinate labels after ocean (always readable); compass top-left
  drawGridEdges(rows, cols, spc, gox, goy);
  drawCompass();

  // Per-ASV floating labels
  ctx.font = '10px system-ui';
  for (var ai = 0; ai < asvG.length; ai++) {
    var ag3 = asvG[ai];
    var sp2 = iso(ag3.col, ag3.row, ag3.a.z * waveZExag);
    if (sp2.x < -60 || sp2.x > W+60 || sp2.y < -60 || sp2.y > H+60) continue;
    ctx.fillStyle = ASV_FILL[ag3.a.id % ASV_FILL.length];
    ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
    ctx.fillText('ASV '+ag3.a.id+' ('+ag3.a.x.toFixed(1)+','+ag3.a.y.toFixed(1)+')m',
                 sp2.x, sp2.y - 20);
  }

  // Info bar
  if (viewMode !== null && asvs[viewMode]) {
    var a2 = asvs[viewMode];
    info.textContent = 'ASV '+a2.id+
      '  pos('+a2.x.toFixed(2)+','+a2.y.toFixed(2)+','+a2.z.toFixed(2)+')m'+
      '  yaw='+(a2.yaw_N*180/Math.PI).toFixed(1)+'N'+
      '  roll='+(a2.roll*180/Math.PI).toFixed(1)+
      '  pitch='+(a2.pitch*180/Math.PI).toFixed(1);
  } else {
    info.textContent = 't='+d.time.toFixed(1)+'s  Hs='+d.sea.hs.toFixed(1)+
      'm  '+asvs.length+' ASVs  elev '+eMin.toFixed(2)+'..'+eMax.toFixed(2)+'m';
  }
}

draw();

// ---- zoom/pan ---------------------------------------------------------------
cv.addEventListener('wheel', function(e) {
  e.preventDefault();
  zoom = Math.max(0.1, Math.min(10, zoom * Math.exp(-e.deltaY * 0.001)));
  needsDraw = true;
}, {passive:false});

var drag = null;
cv.addEventListener('mousedown', function(e) {
  drag = {x: e.clientX, y: e.clientY};
});
window.addEventListener('mousemove', function(e) {
  if (!drag) return;
  panX += e.clientX - drag.x; panY += e.clientY - drag.y;
  drag = {x: e.clientX, y: e.clientY};
  needsDraw = true;
});
window.addEventListener('mouseup', function() { drag = null; });
</script>
</body>
</html>

)VIZHTML";

// ── HTTP / SSE handlers ──────────────────────────────────────────────────────

static void serve_sse(int fd) {
    static const char kHdr[] =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/event-stream\r\n"
        "Cache-Control: no-cache\r\n"
        "Connection: keep-alive\r\n"
        "Access-Control-Allow-Origin: *\r\n\r\n";
    try {
        send_all(fd, std::string_view{kHdr, sizeof kHdr - 1});
        double last_sent = -1.0;
        while (g_running.load()) {
            std::shared_ptr<const Snapshot> snap;
            { std::lock_guard lock{g_mtx}; snap = g_snap; }
            if (snap && snap->time != last_sent) {
                last_sent = snap->time;
                send_all(fd, "data: " + snap_to_json(*snap) + "\n\n");
            }
            ::usleep(200'000);
        }
    } catch (...) {}
    ::close(fd);
}

static void handle_conn(int fd) {
    char req[2048]{};
    if (::recv(fd, req, sizeof req - 1, 0) <= 0) { ::close(fd); return; }

    const std::string_view r{req};
    if (r.find("GET /events") != std::string_view::npos) {
        serve_sse(fd);
        return;
    }

    std::string body, ctype;
    int code = 200;
    if (r.starts_with("GET / ") || r.find("GET /index.html ") != std::string_view::npos) {
        body = kHtml; ctype = "text/html; charset=utf-8";
    } else if (r.find("GET /pause ") != std::string_view::npos) {
        g_paused.store(true);
        body = "{\"ok\":true,\"state\":\"paused\"}"; ctype = "application/json";
    } else if (r.find("GET /resume ") != std::string_view::npos) {
        g_paused.store(false);
        body = "{\"ok\":true,\"state\":\"running\"}"; ctype = "application/json";
    } else if (r.find("GET /restart ") != std::string_view::npos) {
        g_paused.store(false);
        g_restart.store(true);
        body = "{\"ok\":true,\"state\":\"restarting\"}"; ctype = "application/json";
    } else {
        body = "Not Found\n"; ctype = "text/plain"; code = 404;
    }
    const std::string resp =
        "HTTP/1.1 " + std::to_string(code) + (code == 200 ? " OK" : " Not Found") +
        "\r\nContent-Type: " + ctype +
        "\r\nContent-Length: " + std::to_string(body.size()) +
        "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" + body;
    try { send_all(fd, resp); } catch (...) {}
    ::close(fd);
}

} // namespace

int main() {
    ::signal(SIGPIPE, SIG_IGN);

    // Simulation runs in background; visualization server in main thread.
    std::thread{run_simulation}.detach();

    const int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { std::cerr << "socket() failed\n"; return 1; }
    int yes = 1;
    ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(kPort);

    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0 ||
        ::listen(srv, 8) < 0) {
        std::cerr << "bind/listen: " << std::strerror(errno) << '\n';
        ::close(srv); return 1;
    }

    std::cout
        << "ASVLite visualizer ready.\n"
        << "  Open: http://localhost:" << kPort << "/\n"
        << "  Simulation: SMARTY platform, Hs=2.0 m · wave heading=0 rad N · seed=42 · dt=40 ms (real-time)\n"
        << "  Multiple clients and reconnects are supported. Press Ctrl-C to stop.\n"
        << std::flush;

    while (true) {
        const int cfd = ::accept(srv, nullptr, nullptr);
        if (cfd < 0) continue;
        std::thread{[cfd]{ handle_conn(cfd); }}.detach();
    }
    ::close(srv);
}
