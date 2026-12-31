//! Embedded single-page HTML/JS live diagnostics console with 2D `<canvas>` map
//! and operator teleop / E-STOP controls.

pub const DASHBOARD_HTML: &str = r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RustRbo Live Diagnostics</title>
<style>
  :root {
    --bg: #0f1419;
    --panel: #19212a;
    --border: #2a3644;
    --text: #e6edf3;
    --muted: #8b9bb0;
    --ok: #3fb950;
    --warn: #d29922;
    --bad: #f85149;
    --accent: #58a6ff;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    background: var(--bg); color: var(--text); padding: 20px;
  }
  header {
    display: flex; justify-content: space-between; align-items: center;
    border-bottom: 1px solid var(--border); padding-bottom: 12px; margin-bottom: 20px;
  }
  h1 { margin: 0; font-size: 1.25rem; }
  .badge {
    padding: 4px 10px; border-radius: 999px; font-weight: 700; font-size: 0.85rem;
    background: var(--panel); border: 1px solid var(--border);
  }
  .badge.ok { color: var(--ok); border-color: var(--ok); }
  .badge.warn { color: var(--warn); border-color: var(--warn); }
  .badge.bad { color: var(--bad); border-color: var(--bad); }
  .grid {
    display: grid; gap: 14px;
    grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
  }
  .layout {
    display: grid; gap: 16px; margin-top: 16px;
    grid-template-columns: minmax(300px, 2fr) minmax(240px, 1fr);
  }
  @media (max-width: 800px) { .layout { grid-template-columns: 1fr; } }
  .card {
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 8px; padding: 14px;
  }
  .label { color: var(--muted); font-size: 0.78rem; text-transform: uppercase; }
  .value { font-size: 1.2rem; margin-top: 6px; color: var(--accent); }
  .sub { font-size: 0.82rem; color: var(--muted); margin-top: 4px; }
  #fault-banner {
    display: none; margin-bottom: 16px; padding: 10px 14px; border-radius: 6px;
    background: rgba(248,81,73,0.15); border: 1px solid var(--bad); color: var(--bad);
  }
  canvas {
    width: 100%; height: auto; background: #0a0e13;
    border: 1px solid var(--border); border-radius: 6px; display: block; margin-top: 8px;
  }
  .controls { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 10px; }
  button {
    font-family: inherit; font-weight: 700; font-size: 0.82rem;
    padding: 8px 12px; border-radius: 6px; cursor: pointer;
    background: #222d3a; color: var(--text); border: 1px solid var(--border);
  }
  button:hover { border-color: var(--accent); }
  button.estop { background: #7a1c1a; border-color: var(--bad); color: #fff; }
  button.ok { border-color: var(--ok); color: var(--ok); }
  .dpad {
    display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin-top: 10px;
  }
</style>
</head>
<body>
<header>
  <div>
    <h1 id="robot-name">RustRbo Telemetry</h1>
    <div class="sub" id="conn-status">Connecting…</div>
  </div>
  <span class="badge" id="safety-badge">INIT</span>
</header>
<div id="fault-banner"></div>
<div class="grid">
  <div class="card"><div class="label">Mode</div><div class="value" id="mode">—</div><div class="sub" id="ticks">ticks: 0</div></div>
  <div class="card"><div class="label">Pose (m)</div><div class="value" id="pose">—</div><div class="sub" id="rpy">rpy: —</div></div>
  <div class="card"><div class="label">Velocity</div><div class="value" id="twist">—</div><div class="sub" id="obstacle">min obs: —</div></div>
  <div class="card"><div class="label">Battery</div><div class="value" id="battery">—</div><div class="sub" id="soc">SoC: —</div></div>
  <div class="card"><div class="label">Perception AI</div><div class="value" id="ai">—</div><div class="sub" id="ts">ts: 0 ns</div></div>
</div>
<div class="layout">
  <div class="card">
    <div class="label">2D Map / LiDAR / Path</div>
    <canvas id="map-canvas" width="560" height="320"></canvas>
  </div>
  <div class="card">
    <div class="label">Operator Controls</div>
    <div class="controls">
      <button class="estop" onclick="postJson('/api/estop', {})">E-STOP</button>
      <button onclick="postJson('/api/reset', {})">RESET</button>
      <button class="ok" onclick="postJson('/api/mode', {mode:'Autonomous'})">AUTO</button>
      <button onclick="postJson('/api/mode', {mode:'ManualOverride'})">MANUAL</button>
      <button onclick="postJson('/api/mode', {mode:'Idle'})">IDLE</button>
    </div>
    <div class="label" style="margin-top:14px;">Teleop</div>
    <div class="dpad">
      <div></div>
      <button onclick="teleop(0.4, 0, 0)">FWD</button>
      <div></div>
      <button onclick="teleop(0.0, 0, 0.8)">LEFT</button>
      <button onclick="teleop(0.0, 0, 0.0)">STOP</button>
      <button onclick="teleop(0.0, 0, -0.8)">RIGHT</button>
      <div></div>
      <button onclick="teleop(-0.3, 0, 0)">REV</button>
      <div></div>
    </div>
    <div class="sub" id="cmd-status" style="margin-top:10px;">Ready</div>
  </div>
</div>
<script>
const fmt = (n) => (typeof n === 'number' && Number.isFinite(n)) ? n.toFixed(2) : '—';
async function postJson(path, body) {
  const cs = document.getElementById('cmd-status');
  try {
    const r = await fetch(path, {
      method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(body)
    });
    cs.textContent = `${path}: HTTP ${r.status}`;
  } catch (e) {
    cs.textContent = `${path}: error`;
  }
}
function teleop(vx, vy, wz) {
  postJson('/api/teleop', {linear_x: vx, linear_y: vy, angular_z: wz});
}
function drawMap(s) {
  const canvas = document.getElementById('map-canvas');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);
  const scale = 45; // px per meter
  const cx = W * 0.25, cy = H * 0.5;
  const toScreen = (x, y) => [cx + x * scale, cy - y * scale];

  ctx.strokeStyle = '#1f2933'; ctx.lineWidth = 1;
  for (let m = -4; m <= 12; m++) {
    const [gx] = toScreen(m, 0);
    ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, H); ctx.stroke();
  }
  for (let m = -4; m <= 4; m++) {
    const [, gy] = toScreen(0, m);
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(W, gy); ctx.stroke();
  }

  if (Array.isArray(s.path_xy) && s.path_xy.length > 1) {
    ctx.strokeStyle = '#58a6ff'; ctx.lineWidth = 2;
    ctx.beginPath();
    s.path_xy.forEach(([x, y], i) => {
      const [sx, sy] = toScreen(x, y);
      if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }
  if (Array.isArray(s.lidar_xy)) {
    ctx.fillStyle = '#d29922';
    s.lidar_xy.forEach(([x, y]) => {
      const [sx, sy] = toScreen(x, y);
      ctx.fillRect(sx - 2, sy - 2, 4, 4);
    });
  }
  if (s.pose && s.pose.position) {
    const [rx, ry] = toScreen(s.pose.position.x, s.pose.position.y);
    const yaw = (s.pose.orientation && s.pose.orientation.yaw) || 0;
    ctx.save(); ctx.translate(rx, ry); ctx.rotate(-yaw);
    ctx.fillStyle = '#3fb950';
    ctx.beginPath(); ctx.moveTo(11, 0); ctx.lineTo(-8, 6); ctx.lineTo(-8, -6); ctx.closePath();
    ctx.fill(); ctx.restore();
  }
}
function render(s) {
  document.getElementById('robot-name').textContent = s.robot_name || 'RustRbo';
  const st = (s.health && s.health.state) || 'Unknown';
  const badge = document.getElementById('safety-badge');
  badge.textContent = st;
  badge.className = 'badge ' + ((st === 'Autonomous' || st === 'ManualOverride') ? 'ok' : (st === 'EmergencyStop' || st === 'Fault') ? 'bad' : 'warn');
  const faultBanner = document.getElementById('fault-banner');
  if (s.health && s.health.active_fault) {
    faultBanner.style.display = 'block';
    faultBanner.textContent = 'ACTIVE FAULT: ' + s.health.active_fault;
  } else {
    faultBanner.style.display = 'none';
  }
  document.getElementById('mode').textContent = s.mode || '—';
  document.getElementById('ticks').textContent = 'ticks: ' + (s.tick_count ?? 0);
  if (s.pose && s.pose.position) {
    const p = s.pose.position, o = s.pose.orientation || {};
    document.getElementById('pose').textContent = `${fmt(p.x)}, ${fmt(p.y)}, ${fmt(p.z)}`;
    document.getElementById('rpy').textContent = `rpy: ${fmt(o.roll)}, ${fmt(o.pitch)}, ${fmt(o.yaw)} rad`;
  }
  if (s.twist) {
    document.getElementById('twist').textContent = `${fmt(s.twist.linear_x)} m/s, ${fmt(s.twist.angular_z)} rad/s`;
  }
  document.getElementById('obstacle').textContent = 'min obs: ' + (s.min_obstacle_distance != null ? fmt(s.min_obstacle_distance) + ' m' : '—');
  if (s.battery) {
    document.getElementById('battery').textContent = `${fmt(s.battery.voltage)} V / ${fmt(s.battery.current)} A`;
    document.getElementById('soc').textContent = `SoC: ${fmt((s.battery.state_of_charge ?? 0) * 100)}%`;
  }
  document.getElementById('ai').textContent = s.perception_active ? 'AI Active' : 'LiDAR Only';
  document.getElementById('ts').textContent = `ts: ${s.timestamp ?? 0} ns`;
  drawMap(s);
}
function connectWs() {
  const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
  const ws = new WebSocket(proto + location.host + '/ws');
  const cs = document.getElementById('conn-status');
  ws.onopen = () => { cs.textContent = 'WebSocket live'; };
  ws.onmessage = (ev) => { try { render(JSON.parse(ev.data)); } catch (_) {} };
  ws.onclose = () => { cs.textContent = 'Reconnecting…'; setTimeout(connectWs, 1500); };
  ws.onerror = () => { ws.close(); };
}
fetch('/state').then(r => r.json()).then(render).catch(() => {});
connectWs();
</script>
</body>
</html>
"#;
