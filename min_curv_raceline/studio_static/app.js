// Raceline Studio front end for min_curv_raceline (served by studio.py).
'use strict';

const FIELDS = [
  ['Vehicle', 'vehicle', [
    ['max_steer', 'max steer', 'rad', 0.15, 0.50, 0.005, true],
    ['safety_margin', 'safety margin', 'm', 0.0, 0.8, 0.01, true],
    ['width', 'car width', 'm', 0.1, 0.6, 0.01, false],
    ['wheelbase', 'wheelbase', 'm', 0.1, 0.6, 0.001, false],
  ]],
  ['Limits', 'limits', [
    ['mu', 'friction mu', '', 0.1, 1.5, 0.01, true],
    ['v_max', 'v_max', 'm/s', 0.5, 10, 0.05, true],
    ['a_x_max', 'accel a_x_max', 'm/s²', 0.5, 10, 0.1, true],
    ['a_brake_max', 'brake a_brake_max', 'm/s²', 0.5, 10, 0.1, true],
  ]],
  ['Discretization', 'discretization', [
    ['ds_opt', 'ds_opt (QP spacing)', 'm', 0.1, 1.0, 0.05, false],
    ['ds_out', 'ds_out (output)', 'm', 0.02, 0.5, 0.01, false],
    ['smoothing_sigma', 'smoothing sigma', 'm', 0.0, 0.3, 0.01, false],
  ]],
  ['Optimizer', 'optimizer', [
    ['max_iters', 'max iterations', '', 1, 50, 1, false],
    ['tol', 'tolerance', 'm', 0.0005, 0.05, 0.0005, false],
    ['clearance_repairs', 'clearance repairs', '', 0, 20, 1, false],
  ]],
];
const G = 9.81;            // gravity: fixed (the server uses the same value), not a form field
const PALETTE = ['#60a5fa', '#f59e0b', '#34d399', '#f472b6', '#a78bfa', '#f87171', '#22d3ee', '#facc15'];
const RAMP = [[220, 38, 38], [249, 115, 22], [234, 179, 8], [34, 197, 94], [6, 182, 212]];

let STATE = null;
let PRESET = null;          // params dict of the loaded preset (keeps output_dir, waypoints_dir...)
let slots = [];             // {id, kind:'run'|'file', name, color, visible, d, job, prm}
let active = -1;
let mapInfo = null;         // {path, meta, img}
let centerline = null;      // {x, y} of the selected centerline CSV
let view = {cx: 0, cy: 0, scale: 20};
let job = null, logN = 0, pollTimer = null;
let ncMap = null;           // tilde path of the source map picked in "New centerline"
let ncStart = null;         // [x, y] start marker
let picking = false;        // next click on the map sets ncStart
let ncStash = null;         // slot visibility + active slot from before the source-map preview
let charts = {};
let slotSeq = 0;

// ───────────────────────── helpers ─────────────────────────
async function api(url, opts) {
  try { const r = await fetch(url, opts); return await r.json(); }
  catch (e) { return {error: e.message}; }
}
function post(url, body) {
  return api(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
}
function toast(msg, type = 'info') {
  const t = document.getElementById('toast');
  t.textContent = msg; t.className = 'toast show ' + type;
  clearTimeout(t._h); t._h = setTimeout(() => t.className = 'toast', type === 'error' ? 7000 : 3500);
}
function esc(s) { return String(s).replace(/[&<>"]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;'}[c])); }
function fmt(x, n = 2) { return (x === null || x === undefined || !isFinite(x)) ? '–' : Number(x).toFixed(n); }
function speedColor(r) {
  r = Math.max(0, Math.min(1, r)) * (RAMP.length - 1);
  const i = Math.min(Math.floor(r), RAMP.length - 2), f = r - i;
  const c = RAMP[i].map((a, k) => Math.round(a + (RAMP[i + 1][k] - a) * f));
  return `rgb(${c[0]},${c[1]},${c[2]})`;
}
function trackPrefix() {
  const p = document.getElementById('track_csv').value || '';
  return p.split('/').pop().replace(/_centerline\.csv$/, '').replace(/\.csv$/, '');
}
function numTag(x) {   // 5.4 -> 54, 5 -> 50, 3.75 -> 375 (the existing file-name style)
  const s = (Math.round(x * 10) === x * 10) ? x.toFixed(1) : String(+x.toFixed(2));
  return s.replace('.', '');
}

// ───────────────────────── init ─────────────────────────
async function init() {
  buildForm();
  initCharts();
  initMapControls();
  document.querySelectorAll('.tab').forEach(t => t.onclick = () => showTab(t.dataset.pane));
  window.addEventListener('resize', () => { draw(); });
  await refreshState();
  if (!STATE || !STATE.presets.length) return;
  // The server's start preset (the race3_final race-day one unless --preset says otherwise),
  // else the newest one whose files are here.
  const usable = STATE.presets.filter(p => !p.missing.length);
  const pick = STATE.presets.find(p => p.name === STATE.start_preset) ||
               usable.slice().sort((a, b) => b.mtime - a.mtime)[0] || STATE.presets[0];
  await loadPreset(pick.name);
}

async function refreshState() {
  const s = await api('/api/state');
  if (s.error) { toast(s.error, 'error'); return; }
  STATE = s;
  const pl = document.getElementById('presets');
  pl.innerHTML = '';
  for (const p of s.presets) {
    const d = document.createElement('div');
    d.className = 'item' + (PRESET && PRESET._name === p.name ? ' active' : '') + (p.missing.length ? ' missing' : '');
    d.textContent = p.name.replace(/^params_/, '').replace(/\.yaml$/, '');
    d.dataset.name = p.name;
    d.title = p.name + (p.missing.length ? '\nnot on this machine:\n  ' + p.missing.join('\n  ') : '');
    d.onclick = () => loadPreset(p.name);
    pl.appendChild(d);
  }
  fillSelect('track_csv', s.centerlines);
  document.getElementById('nc-maps').innerHTML =
    s.source_maps.map(m => `<option value="${esc(m.path)}">${esc(m.name)}</option>`).join('');
  fillSelect('map_yaml', [{path: '', name: '(no map: centerline widths only)'}].concat(s.maps));
  const rl = document.getElementById('racelines');
  rl.innerHTML = '';
  for (const [root, info] of Object.entries(s.racelines)) {
    const groups = {};
    for (const f of info.files) {
      const i = f.lastIndexOf('/');
      (groups[i < 0 ? '' : f.slice(0, i)] ||= []).push(f);
    }
    const top = document.createElement('div');
    top.className = 'folder'; top.textContent = '▾ ' + root; top.title = info.path;
    rl.appendChild(top);
    const box = document.createElement('div');
    rl.appendChild(box);
    top.onclick = () => { box.style.display = box.style.display === 'none' ? '' : 'none';
                          top.textContent = (box.style.display === 'none' ? '▸ ' : '▾ ') + root; };
    for (const g of Object.keys(groups).sort()) {
      let parent = box;
      if (g) {
        const fd = document.createElement('div');
        fd.className = 'folder'; fd.style.paddingLeft = '14px'; fd.textContent = '▸ ' + g;
        const sub = document.createElement('div'); sub.style.display = 'none';
        fd.onclick = () => { sub.style.display = sub.style.display === 'none' ? '' : 'none';
                             fd.textContent = (sub.style.display === 'none' ? '▸ ' : '▾ ') + g; };
        box.appendChild(fd); box.appendChild(sub); parent = sub;
        if (trackPrefix() && g.split('/').pop() === trackPrefix()) fd.onclick();
      }
      for (const f of groups[g]) {
        const d = document.createElement('div');
        d.className = 'item'; d.style.paddingLeft = g ? '26px' : '14px';
        d.textContent = f.split('/').pop(); d.title = info.path + '/' + f;
        d.onclick = () => loadRaceline(root, f);
        parent.appendChild(d);
      }
    }
  }
}

function fillSelect(id, items) {
  const el = document.getElementById(id), cur = el.value;
  el.innerHTML = '';
  for (const it of items) {
    const o = document.createElement('option');
    o.value = it.path; o.textContent = it.path ? it.name : it.name; o.title = it.path;
    el.appendChild(o);
  }
  if (cur && [...el.options].some(o => o.value === cur)) el.value = cur;
}
function setSelect(id, path) {
  const el = document.getElementById(id);
  if (path && ![...el.options].some(o => o.value === path)) {
    const o = document.createElement('option'); o.value = path; o.textContent = path.split('/').pop() + ' (not on this machine)';
    o.dataset.missing = '1';
    el.appendChild(o);
  }
  el.value = path || '';
}

// ───────────────────────── form ─────────────────────────
function buildForm() {
  const f = document.getElementById('form');
  for (const [title, group, fields] of FIELDS) {
    const g = document.createElement('div'); g.className = 'grp';
    g.innerHTML = `<h3>${title}</h3>`;
    for (const [key, label, unit, min, max, step, slider] of fields) {
      const id = `${group}.${key}`;
      const row = document.createElement('div'); row.className = 'row';
      row.innerHTML = `<span class="lbl">${label} <small>${unit}</small></span>` +
        (slider ? `<input type="range" min="${min}" max="${max}" step="${step}" data-for="${id}">` : '') +
        `<input type="number" id="${id}" step="${step}">`;
      g.appendChild(row);
      const num = row.querySelector('input[type=number]'), rng = row.querySelector('input[type=range]');
      num.oninput = () => { if (rng) rng.value = num.value; formChanged(); };
      if (rng) rng.oninput = () => { num.value = rng.value; formChanged(); };
    }
    f.appendChild(g);
  }
}
function setField(id, v) {
  const el = document.getElementById(id); if (!el) return;
  el.value = v;
  const r = document.querySelector(`input[type=range][data-for="${id}"]`);
  if (r) r.value = v;
}
function getForm() {
  const prm = {};
  for (const [, group, fields] of FIELDS) {
    prm[group] = {};
    for (const [key] of fields) prm[group][key] = parseFloat(document.getElementById(`${group}.${key}`).value);
  }
  prm.track_csv = document.getElementById('track_csv').value;
  prm.map_yaml = document.getElementById('map_yaml').value;
  prm.output_dir = PRESET ? (PRESET.output_dir || '') : '';
  prm.waypoints_dir = PRESET ? (PRESET.waypoints_dir || '') : '';
  return prm;
}
function formChanged() { updateDerived(); }
function updateDerived() {
  const p = getForm(), v = p.vehicle, l = p.limits;
  const ay = l.mu * G, kmax = Math.tan(v.max_steer) / v.wheelbase, need = v.width / 2 + v.safety_margin;
  document.getElementById('derived').innerHTML =
    `a_y max = mu·g = <b>${fmt(ay)}</b> m/s²<br>` +
    `kappa max = tan(steer)/L = <b>${fmt(kmax, 3)}</b> 1/m (min radius <b>${fmt(1 / kmax)}</b> m)<br>` +
    `speed at min radius = <b>${fmt(Math.sqrt(ay / kmax))}</b> m/s<br>` +
    `kept from walls = width/2 + margin = <b>${fmt(need, 3)}</b> m<br>` +
    `suggested name: <b>${esc(suggestName())}</b>`;
}
function suggestName() {
  const p = getForm(), v = p.vehicle, l = p.limits;
  return `${trackPrefix() || 'track'}_s${Math.round(v.max_steer * 100)}_m${Math.round(v.safety_margin * 100)}` +
         `_mu${Math.round(l.mu * 100)}_v${numTag(l.v_max)}_b${numTag(l.a_brake_max)}`;
}

async function loadPreset(name) {
  const p = await api('/api/preset?name=' + encodeURIComponent(name));
  if (p.error) { toast(p.error, 'error'); return; }
  PRESET = p; PRESET._name = name;
  for (const [, group, fields] of FIELDS)
    for (const [key] of fields)
      if (p[group] && p[group][key] !== undefined) setField(`${group}.${key}`, p[group][key]);
  setSelect('track_csv', tilde(p.track_csv));
  setSelect('map_yaml', tilde(p.map_yaml || ''));
  const pn = document.getElementById('preset-name');
  pn.textContent = name.replace(/^params_/, '').replace(/\.yaml$/, ''); pn.title = 'config/' + name;
  document.querySelectorAll('#presets .item').forEach(d => d.classList.toggle('active', d.dataset.name === name));
  const info = STATE.presets.find(x => x.name === name);
  if (info && info.missing.length)
    toast(`${name}: not on this machine: ${info.missing.join(', ')}. Pick a centerline and map below.`, 'error');
  document.getElementById('mpc-dir').textContent = (p.waypoints_dir || '<waypoints_dir>') + '/<name>.csv';
  document.getElementById('copy-dir').value = STATE.mppi_waypoints + '/' + trackPrefix();
  document.getElementById('save-name').value = p.output_name || suggestName();
  updateDerived();
  await trackChanged(false);
  await mapChanged();
  // Show the line this preset made, if it was saved, so there is something to compare against.
  const lev = p.lev_blocked_csv ? tilde(p.lev_blocked_csv) : '';
  const rl = STATE.racelines['racelines'];
  if (lev && rl && lev.startsWith(rl.path + '/')) {
    const rel = lev.slice(rl.path.length + 1);
    if (rl.files.includes(rel) && !slots.some(s => s.path === lev)) await loadRaceline('racelines', rel);
  }
}
function tilde(p) {   // the server sends ~/... paths; presets may hold absolute /home/<user>/... ones
  if (!p || !STATE) return p;
  return p.replace(/^\/home\/[^/]+\//, '~/');
}

async function trackChanged(rename = true) {
  const sel = document.getElementById('track_csv'), path = sel.value;
  centerline = null;
  if (path && !sel.selectedOptions[0]?.dataset.missing) {
    const c = await api('/api/centerline?path=' + encodeURIComponent(path));
    if (!c.error) centerline = c;
  }
  if (rename) document.getElementById('save-name').value = suggestName();
  updateDerived(); draw();
}
async function mapChanged() {
  const sel = document.getElementById('map_yaml'), path = sel.value;
  if (!path || sel.selectedOptions[0]?.dataset.missing) { mapInfo = null; fitView(); return; }
  const m = await loadMap(path);
  if (m.error) { toast(m.error, 'error'); mapInfo = null; return; }
  mapInfo = m;
  fitView();
}
async function loadMap(path) {
  const meta = await api('/api/map?path=' + encodeURIComponent(path));
  if (meta.error) return meta;
  const img = new Image();
  await new Promise(res => { img.onload = res; img.onerror = res; img.src = '/api/map.png?path=' + encodeURIComponent(path); });
  return {path, meta, img};
}

// ───────────────────────── runs ─────────────────────────
async function runOptimizer() {
  const r = await post('/api/run', getForm());
  if (r.error) { toast(r.error, 'error'); return; }
  job = {id: r.job, kind: 'run', prm: r.params, preset: PRESET ? PRESET._name : ''};
  logN = 0;
  document.getElementById('log').innerHTML = '';
  appendLog(`── run ${r.job}: ${suggestName()} ──`);
  setRunning(true);
  showTab('logp');
  pollTimer = setInterval(poll, 400);
}
function setRunning(on) {
  document.getElementById('run-btn').disabled = on;
  document.getElementById('nc-run').disabled = on;
  document.getElementById('cancel-btn').disabled = !on;
  if (!on) document.getElementById('status').textContent = '';
}
function appendLog(line) {
  const el = document.getElementById('log');
  const cls = /^(ERROR|Traceback|  File)/.test(line) ? 'err' : (/^!!|^note/.test(line) ? 'warn' : '');
  el.insertAdjacentHTML('beforeend', `<span class="${cls}">${esc(line)}</span>\n`);
  el.scrollTop = el.scrollHeight;
}
async function poll() {
  if (!job) return;
  const r = await api(`/api/job?id=${job.id}&since=${logN}`);
  if (r.error) { clearInterval(pollTimer); setRunning(false); toast(r.error, 'error'); return; }
  r.log.forEach(appendLog); logN = r.n;
  document.getElementById('status').textContent = `running… ${fmt(r.elapsed, 0)} s`;
  if (r.state === 'running') return;
  clearInterval(pollTimer); setRunning(false);
  if (r.state === 'done' && job.kind === 'centerline') {
    const full = await api(`/api/job?id=${job.id}&since=${logN}&result=1`);
    appendLog(`── finished in ${fmt(full.elapsed, 1)} s ──`);
    await centerlineBuilt(full.result, job.name);
  } else if (r.state === 'done') {
    const full = await api(`/api/job?id=${job.id}&since=${logN}&result=1`);
    appendLog(`── finished in ${fmt(full.elapsed, 1)} s ──`);
    const name = suggestName();
    addSlot({kind: 'run', name: 'run: ' + name, d: full.result, job: job.id, prm: job.prm, suggested: name});
    document.getElementById('save-name').value = name;
    showTab('speed');
    toast(`Lap ~ ${fmt(full.result.lap_time)} s, ${fmt(full.result.length)} m`, 'ok');
  } else if (r.state === 'error') {
    toast((job.kind === 'centerline' ? 'The centerline build' : 'The optimizer') + ' stopped: see the Log tab', 'error');
  } else if (r.state === 'cancelled') {
    toast('Run cancelled');
  }
  job = null;
}
async function cancelRun() {
  if (job) await post('/api/cancel', {job: job.id});
}

// ───────────────────────── slots ─────────────────────────
function addSlot(s) {
  s.id = ++slotSeq;
  const used = new Set(slots.map(x => x.color));
  s.color = PALETTE.find(c => !used.has(c)) || PALETTE[s.id % PALETTE.length];
  s.visible = true;
  slots.push(s);
  active = slots.length - 1;
  slotsChanged(slots.length === 1);
}
function removeSlot(i) {
  const s = slots[i];
  if (s.kind === 'run') post('/api/forget', {job: s.job});
  slots.splice(i, 1);
  if (active >= slots.length) active = slots.length - 1;
  slotsChanged(false);
}
function slotsChanged(fit) {
  renderSlots(); renderResult(); updateCharts();
  if (fit) fitView(); else draw();
}
function renderSlots() {
  const bar = document.getElementById('slotbar');
  if (!slots.length) {
    bar.innerHTML = '<span style="color:#64748b;font-size:11.5px">Run the optimizer or click a saved raceline to show it here.</span>';
    return;
  }
  bar.innerHTML = '';
  slots.forEach((s, i) => {
    const el = document.createElement('div');
    el.className = 'slot' + (i === active ? ' active' : '') + (s.visible ? '' : ' hidden-slot');
    const lap = s.d.lap_time ?? s.d.predicted_lap;
    el.innerHTML = `<span class="dot" style="background:${s.color}"></span>` +
      `<span>${esc(s.name)}</span><b>${fmt(lap)} s</b>` +
      `<span class="eye" title="show / hide">${s.visible ? '◉' : '○'}</span><span class="x" title="remove">✕</span>`;
    el.onclick = (e) => {
      if (e.target.classList.contains('x')) { removeSlot(i); return; }
      if (e.target.classList.contains('eye')) { s.visible = !s.visible; slotsChanged(false); return; }
      active = i; slotsChanged(false);
    };
    bar.appendChild(el);
  });
}
async function loadRaceline(root, rel) {
  const m = document.getElementById('map_yaml').value;
  const d = await api(`/api/raceline?root=${encodeURIComponent(root)}&rel=${encodeURIComponent(rel)}` +
                      (m ? `&map=${encodeURIComponent(m)}` : ''));
  if (d.error) { toast(d.error, 'error'); return; }
  addSlot({kind: 'file', name: d.name, d, path: d.path});
}
function renderResult() {
  const el = document.getElementById('result'), up = document.getElementById('use-params');
  const s = slots[active];
  up.innerHTML = '';
  document.getElementById('save-btn').disabled = !(s && s.kind === 'run');
  document.getElementById('save-note').textContent = (s && s.kind === 'run')
    ? 'Saves the selected run (its own settings, not the form if you changed it since).'
    : 'Select a run (▶ Run optimizer) to save it.';
  if (!s) { el.innerHTML = '<span style="color:#64748b">No line selected.</span>'; document.getElementById('res-name').textContent = ''; return; }
  const d = s.d;
  document.getElementById('res-name').textContent = s.kind === 'run' ? 'optimizer run' : 'saved file';
  const lap = d.lap_time ?? d.predicted_lap;
  let h = `<div class="big">${fmt(lap)} s <span style="font-size:12px;color:#94a3b8">lap</span></div>`;
  if (s.kind === 'file' && d.predicted_lap && d.lap_time) h += `header says ${fmt(d.predicted_lap)} s<br>`;
  h += `length <b>${fmt(d.length)}</b> m · <b>${d.n_out}</b> points<br>`;
  h += `speed <b>${fmt(d.v_min)}</b> … <b>${fmt(d.v_max)}</b> m/s<br>`;
  h += `max |kappa| <b>${fmt(d.kappa_abs_max, 3)}</b>` + (d.kappa_limit ? ` (limit ${fmt(d.kappa_limit, 3)})` : '') + ' 1/m<br>';
  if (d.min_clear !== undefined && d.min_clear !== null)
    h += `closest to a wall <b>${fmt(d.min_clear, 3)}</b> m` + (d.shrink ? ` (kept ${fmt(d.shrink, 3)})` : '') + '<br>';
  if (s.kind === 'run') {
    const p = s.prm;
    h += `<span style="color:#64748b">mu ${p.limits.mu}, v_max ${p.limits.v_max}, a_x ${p.limits.a_x_max}, brake ${p.limits.a_brake_max}, ` +
         `steer ${p.vehicle.max_steer}, margin ${p.vehicle.safety_margin}</span>`;
  } else {
    h += `<span style="color:#64748b;word-break:break-all">${esc(d.path)}<br>${esc(d.info || '')}</span>`;
    if (d.params) {
      const b = document.createElement('button');
      b.className = 'btn btn-secondary btn-sm'; b.textContent = 'Load its params: ' + d.params;
      b.onclick = () => loadPreset(d.params);
      up.appendChild(b);
    }
  }
  el.innerHTML = h;
}

// ───────────────────────── map drawing ─────────────────────────
function canvasSize() {
  const c = document.getElementById('map'), w = c.parentElement;
  const dpr = window.devicePixelRatio || 1;
  if (c.width !== Math.round(w.clientWidth * dpr) || c.height !== Math.round(w.clientHeight * dpr)) {
    c.width = Math.round(w.clientWidth * dpr); c.height = Math.round(w.clientHeight * dpr);
    c.style.width = w.clientWidth + 'px'; c.style.height = w.clientHeight + 'px';
  }
  return {c, dpr, W: w.clientWidth, H: w.clientHeight};
}
function sx(x) { const {W} = canvasSize(); return W / 2 + (x - view.cx) * view.scale; }
function sy(y) { const {H} = canvasSize(); return H / 2 - (y - view.cy) * view.scale; }
function fitView() {
  let xs = [], ys = [];
  for (const s of slots) if (s.visible) { xs = xs.concat(s.d.x); ys = ys.concat(s.d.y); }
  if (!xs.length && centerline) { xs = centerline.x; ys = centerline.y; }
  if (!xs.length && mapInfo) {
    const m = mapInfo.meta;
    xs = [m.origin[0], m.origin[0] + m.width * m.resolution]; ys = [m.origin[1], m.origin[1] + m.height * m.resolution];
  }
  if (!xs.length) { draw(); return; }
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const {W, H} = canvasSize();
  view.cx = (x0 + x1) / 2; view.cy = (y0 + y1) / 2;
  view.scale = 0.9 * Math.min(W / Math.max(x1 - x0 + 2, 1), H / Math.max(y1 - y0 + 2, 1));
  draw();
}
function polyline(ctx, xs, ys, closed) {
  ctx.beginPath();
  for (let i = 0; i < xs.length; i++) {
    if (xs[i] === null || ys[i] === null) continue;
    i === 0 ? ctx.moveTo(sx(xs[i]), sy(ys[i])) : ctx.lineTo(sx(xs[i]), sy(ys[i]));
  }
  if (closed) ctx.closePath();
  ctx.stroke();
}
let hoverIdx = -1;
function draw() {
  const {c, dpr, W, H} = canvasSize();
  const ctx = c.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  if (mapInfo && mapInfo.img.complete && document.getElementById('show-map').checked) {
    const m = mapInfo.meta, wm = m.width * m.resolution, hm = m.height * m.resolution;
    ctx.imageSmoothingEnabled = false;
    ctx.globalAlpha = 0.9;
    ctx.drawImage(mapInfo.img, sx(m.origin[0]), sy(m.origin[1] + hm), wm * view.scale, hm * view.scale);
    ctx.globalAlpha = 1;
  }
  const act = slots[active];
  if (document.getElementById('show-center').checked) {
    const cl = (act && act.kind === 'run') ? act.d.center : centerline;
    if (cl) { ctx.setLineDash([6, 5]); ctx.strokeStyle = '#94a3b8'; ctx.lineWidth = 1; polyline(ctx, cl.x, cl.y, true); ctx.setLineDash([]); }
  }
  if (act && act.d.walls) {
    ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 1.5;
    for (const w of act.d.walls) polyline(ctx, w.x, w.y, true);
  }
  if (act && act.kind === 'run' && document.getElementById('show-band').checked) {
    const b = act.d.band;
    ctx.strokeStyle = 'rgba(45,212,191,0.75)'; ctx.lineWidth = 1.2;
    polyline(ctx, b.lo_x, b.lo_y, true); polyline(ctx, b.hi_x, b.hi_y, true);
  }
  if (document.getElementById('show-others').checked) {
    slots.forEach((s, i) => {
      if (i === active || !s.visible) return;
      ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.globalAlpha = 0.85;
      polyline(ctx, s.d.x, s.d.y, true); ctx.globalAlpha = 1;
    });
  }
  if (act && act.visible) {
    const d = act.d, n = d.x.length;
    const vmin = d.v_min, vmax = d.v_max, span = Math.max(vmax - vmin, 1e-6);
    ctx.lineWidth = 3.5; ctx.lineCap = 'round';
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      ctx.strokeStyle = speedColor((d.v[i] - vmin) / span);
      ctx.beginPath(); ctx.moveTo(sx(d.x[i]), sy(d.y[i])); ctx.lineTo(sx(d.x[j]), sy(d.y[j])); ctx.stroke();
    }
    document.getElementById('vrange').textContent = `${fmt(vmin, 1)} – ${fmt(vmax, 1)} m/s`;
    // start / direction arrow
    const k = Math.min(8, n - 1), x0 = sx(d.x[0]), y0 = sy(d.y[0]);
    const ang = Math.atan2(sy(d.y[k]) - y0, sx(d.x[k]) - x0);
    ctx.fillStyle = '#f8fafc'; ctx.strokeStyle = '#0f172a'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(x0, y0, 6, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(x0 + 22 * Math.cos(ang), y0 + 22 * Math.sin(ang));
    ctx.lineTo(x0 + 10 * Math.cos(ang + 0.5), y0 + 10 * Math.sin(ang + 0.5));
    ctx.lineTo(x0 + 10 * Math.cos(ang - 0.5), y0 + 10 * Math.sin(ang - 0.5));
    ctx.closePath(); ctx.fill(); ctx.stroke();
    if (hoverIdx >= 0 && hoverIdx < n) {
      ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(sx(d.x[hoverIdx]), sy(d.y[hoverIdx]), 5, 0, 2 * Math.PI); ctx.fill();
    }
  } else {
    document.getElementById('vrange').textContent = '';
  }
  if (ncStart && document.getElementById('newc').style.display !== 'none') {
    const x = sx(ncStart[0]), y = sy(ncStart[1]);
    ctx.strokeStyle = '#f472b6'; ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(x - 9, y - 9); ctx.lineTo(x + 9, y + 9); ctx.moveTo(x + 9, y - 9); ctx.lineTo(x - 9, y + 9); ctx.stroke();
    ctx.fillStyle = '#f472b6'; ctx.font = '11px system-ui'; ctx.fillText('start', x + 11, y - 6);
  }
}
function initMapControls() {
  const c = document.getElementById('map');
  let drag = null;
  c.addEventListener('mousedown', e => {
    if (picking) {
      const r = c.getBoundingClientRect(), {W, H} = canvasSize();
      setStart(view.cx + (e.clientX - r.left - W / 2) / view.scale, view.cy - (e.clientY - r.top - H / 2) / view.scale);
      picking = false; c.classList.remove('picking'); document.getElementById('nc-pick').textContent = 'pick the start on the map';
      return;
    }
    drag = {x: e.clientX, y: e.clientY, cx: view.cx, cy: view.cy}; c.style.cursor = 'grabbing';
  });
  window.addEventListener('mouseup', () => { drag = null; c.style.cursor = ''; });
  c.addEventListener('mousemove', e => {
    if (drag) {
      view.cx = drag.cx - (e.clientX - drag.x) / view.scale;
      view.cy = drag.cy + (e.clientY - drag.y) / view.scale;
      draw(); return;
    }
    hover(e);
  });
  c.addEventListener('mouseleave', () => { document.getElementById('tip').style.display = 'none'; hoverIdx = -1; draw(); });
  c.addEventListener('wheel', e => {
    e.preventDefault();
    const r = c.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
    const {W, H} = canvasSize();
    const wx = view.cx + (mx - W / 2) / view.scale, wy = view.cy - (my - H / 2) / view.scale;
    view.scale *= Math.exp(-e.deltaY * 0.0015);
    view.cx = wx - (mx - W / 2) / view.scale; view.cy = wy + (my - H / 2) / view.scale;
    draw();
  }, {passive: false});
  c.addEventListener('dblclick', fitView);
}
function hover(e) {
  const s = slots[active], tip = document.getElementById('tip');
  if (!s) return;
  const c = document.getElementById('map'), r = c.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top, d = s.d;
  let best = -1, bd = 14 * 14;
  for (let i = 0; i < d.x.length; i++) {
    const dx = sx(d.x[i]) - mx, dy = sy(d.y[i]) - my, q = dx * dx + dy * dy;
    if (q < bd) { bd = q; best = i; }
  }
  if (best !== hoverIdx) { hoverIdx = best; draw(); }
  if (best < 0) { tip.style.display = 'none'; return; }
  let t = `#${best}  s ${fmt(d.s[best])} m\nv  ${fmt(d.v[best])} m/s\nkappa ${fmt(d.kappa[best], 3)} 1/m\na_x ${fmt(d.ax[best])} m/s²`;
  if (d.clear) t += `\nwall ${fmt(d.clear[best], 3)} m`;
  t += `\nx ${fmt(d.x[best])}  y ${fmt(d.y[best])}`;
  tip.textContent = t; tip.style.display = 'block';
  tip.style.left = (mx + 16) + 'px'; tip.style.top = (my + 12) + 'px';
}

// ───────────────────────── new centerline ─────────────────────────
function toggleNewCenter() {
  const box = document.getElementById('newc'), open = box.style.display === 'none';
  box.style.display = open ? '' : 'none';
  document.getElementById('nc-toggle').textContent = open ? '✕ close' : '＋ new from a map';
  if (!open) {
    picking = false; document.getElementById('map').classList.remove('picking');
    if (ncStash) {   // show the slots again, as they were
      slots.forEach((sl, i) => { if (i < ncStash.vis.length) sl.visible = ncStash.vis[i]; });
      active = Math.min(ncStash.active, slots.length - 1); ncStash = null; slotsChanged(false);
    }
    trackChanged(false); mapChanged();
  }
  else if (ncMap) ncMapChanged();
  draw();
}
async function ncMapChanged() {
  const typed = document.getElementById('nc-map').value.trim();
  if (!typed) return;
  const r = await post('/api/add-map', {path: typed});
  if (r.error) { toast(r.error, 'error'); return; }
  ncMap = r.path;
  document.getElementById('nc-map').value = r.path;
  const nm = document.getElementById('nc-name');
  if (!nm.value || nm.dataset.auto === '1') { nm.value = r.name.replace(/\.ya?ml$/, ''); nm.dataset.auto = '1'; }
  // Preview the source map alone, so the start can be picked on it.
  const m = await loadMap(ncMap);
  if (m.error) { toast(m.error, 'error'); return; }
  if (!ncStash) ncStash = {vis: slots.map(sl => sl.visible), active};
  mapInfo = m; centerline = null; active = -1; slots.forEach(sl => sl.visible = false);
  slotsChanged(false); fitView();
}
function setStart(x, y) {
  ncStart = [x, y];
  document.getElementById('nc-sx').value = x.toFixed(2); document.getElementById('nc-sy').value = y.toFixed(2);
  draw();
}
function ncStartTyped() {
  const x = parseFloat(document.getElementById('nc-sx').value), y = parseFloat(document.getElementById('nc-sy').value);
  ncStart = (isFinite(x) && isFinite(y)) ? [x, y] : null; draw();
}
function pickStart() {
  picking = !picking;
  document.getElementById('map').classList.toggle('picking', picking);
  document.getElementById('nc-pick').textContent = picking ? 'click on the map… (again to stop)' : 'pick the start on the map';
}
async function buildCenterline(overwrite) {
  if (!ncMap) { toast('Pick a source map first', 'error'); return; }
  const name = document.getElementById('nc-name').value.trim();
  const num = id => { const v = document.getElementById(id).value; return v === '' ? null : parseFloat(v); };
  const body = {map_yaml: ncMap, name, cut_x: num('nc-cut'), cap: num('nc-cap'),
                start: ncStart ? ncStart : null, overwrite};
  const r = await post('/api/centerline-run', body);
  if (r.error) { toast(r.error, 'error'); return; }
  if (r.exists) {
    if (confirm('These files already exist:\n\n' + r.exists.join('\n') + '\n\nOverwrite them?')) return buildCenterline(true);
    return;
  }
  job = {id: r.job, kind: 'centerline', name};
  logN = 0;
  document.getElementById('log').innerHTML = '';
  appendLog(`── centerline ${name} from ${ncMap} ──`);
  setRunning(true); showTab('logp');
  pollTimer = setInterval(poll, 400);
}
async function centerlineBuilt(res, name) {
  ncStash = null;
  await refreshState();
  setSelect('track_csv', res.centerline);
  setSelect('map_yaml', res.map);
  await trackChanged(true);
  await mapChanged();
  appendLog(`centerline -> ${res.centerline}\nmap        -> ${res.map}\nplot       -> ${res.png}`);
  appendLog('Selected both in Track: set the parameters and run the optimizer.');
  toast(`Centerline ${name} built and selected`, 'ok');
}

// ───────────────────────── charts ─────────────────────────
function chartOpts(xTitle, yTitle, y2Title) {
  const ax = (t, pos) => ({type: 'linear', position: pos, title: {display: !!t, text: t, color: '#94a3b8'},
                            grid: {color: '#334155'}, ticks: {color: '#94a3b8'}});
  const o = {animation: false, responsive: true, maintainAspectRatio: false, parsing: false, normalized: true,
    interaction: {mode: 'nearest', axis: 'x', intersect: false},
    plugins: {legend: {labels: {color: '#cbd5e1', boxWidth: 12, font: {size: 11}}},
              tooltip: {callbacks: {label: c => `${c.dataset.label}: ${fmt(c.parsed.y, 3)}`}}},
    scales: {x: ax(xTitle, 'bottom'), y: ax(yTitle, 'left')}};
  if (y2Title) { o.scales.y2 = ax(y2Title, 'right'); o.scales.y2.grid = {drawOnChartArea: false}; }
  return o;
}
function initCharts() {
  const mk = (id, opts) => new Chart(document.getElementById(id), {type: 'line', data: {datasets: []}, options: opts});
  charts.speed = mk('ch-speed', chartOpts('s [m]', 'v [m/s]', 'a_x [m/s²]'));
  charts.kappa = mk('ch-kappa', chartOpts('s [m]', 'kappa [1/m]'));
  charts.alpha = mk('ch-alpha', chartOpts('optimization point', 'offset alpha [m] (+ = left)'));
  charts.clear = mk('ch-clear', chartOpts('s [m]', 'distance to nearest wall [m]'));
}
function xy(xs, ys) { const o = []; for (let i = 0; i < xs.length; i++) if (ys[i] !== null) o.push({x: xs[i], y: ys[i]}); return o; }
function line(label, data, color, extra = {}) {
  return Object.assign({label, data, borderColor: color, backgroundColor: color, pointRadius: 0, borderWidth: 1.5}, extra);
}
function updateCharts() {
  const vis = slots.map((s, i) => [s, i]).filter(([s]) => s.visible);
  const act = slots[active];
  const w = i => (i === active ? 2.5 : 1.3);
  // speed
  const sp = vis.map(([s, i]) => line(s.name + ' v', xy(s.d.s, s.d.v), s.color, {borderWidth: w(i)}));
  if (act) sp.push(line(act.name + ' a_x', xy(act.d.s, act.d.ax), act.color, {borderDash: [4, 3], borderWidth: 1, yAxisID: 'y2'}));
  charts.speed.data.datasets = sp; charts.speed.update();
  // curvature
  const kd = vis.map(([s, i]) => line(s.name, xy(s.d.s, s.d.kappa), s.color, {borderWidth: w(i)}));
  if (act && act.d.kappa_limit) {
    const L = act.d.kappa_limit, s0 = act.d.s[0], s1 = act.d.s[act.d.s.length - 1];
    kd.push(line('steering limit', [{x: s0, y: L}, {x: s1, y: L}], '#ef4444', {borderDash: [6, 4], borderWidth: 1}));
    kd.push(line('', [{x: s0, y: -L}, {x: s1, y: -L}], '#ef4444', {borderDash: [6, 4], borderWidth: 1}));
  }
  charts.kappa.data.datasets = kd; charts.kappa.update();
  // offset vs bounds (runs only)
  if (act && act.kind === 'run') {
    const idx = act.d.alpha.map((_, i) => i);
    charts.alpha.data.datasets = [
      line('upper bound (left wall)', xy(idx, act.d.alpha_hi), '#2dd4bf', {borderWidth: 1}),
      line('lower bound (right wall)', xy(idx, act.d.alpha_lo), '#2dd4bf', {borderWidth: 1, borderDash: [4, 3]}),
      line('alpha', xy(idx, act.d.alpha), act.color, {borderWidth: 2}),
    ];
  } else charts.alpha.data.datasets = [];
  charts.alpha.update();
  document.getElementById('alpha-note').style.display = (act && act.kind === 'run') ? 'none' : '';
  // clearance
  const cd = vis.filter(([s]) => s.d.clear).map(([s, i]) => line(s.name, xy(s.d.s, s.d.clear), s.color, {borderWidth: w(i)}));
  if (act && act.d.shrink) {
    const s0 = act.d.s[0], s1 = act.d.s[act.d.s.length - 1];
    cd.push(line('required (width/2 + margin)', [{x: s0, y: act.d.shrink}, {x: s1, y: act.d.shrink}], '#ef4444', {borderDash: [6, 4], borderWidth: 1}));
  }
  charts.clear.data.datasets = cd; charts.clear.update();
}
function toggleLegend() {
  const lg = document.getElementById('legend');
  lg.classList.toggle('collapsed');
  document.getElementById('lg-toggle').textContent = lg.classList.contains('collapsed') ? '▸' : '▾';
}
function showTab(name) {
  document.querySelectorAll('.tab').forEach(t => t.classList.toggle('active', t.dataset.pane === name));
  document.querySelectorAll('.pane').forEach(p => p.classList.toggle('active', p.id === 'pane-' + name));
  const ch = {speed: 'speed', kappa: 'kappa', alpha: 'alpha', clear: 'clear'}[name];
  if (ch) charts[ch].resize();
}

// ───────────────────────── save ─────────────────────────
async function saveRun(overwrite) {
  const s = slots[active];
  if (!s || s.kind !== 'run') { toast('Select a run to save', 'error'); return; }
  const g = id => document.getElementById(id).checked;
  const body = {job: s.job, name: document.getElementById('save-name').value.trim(), overwrite,
    outputs: {params: g('o-params'), lev: g('o-lev'), tum: g('o-tum'), png: g('o-png'), mpc: g('o-mpc'), copy: g('o-copy')},
    copy_dir: document.getElementById('copy-dir').value};
  document.getElementById('save-btn').disabled = true;
  const r = await post('/api/save', body);
  document.getElementById('save-btn').disabled = false;
  if (r.error) { toast(r.error, 'error'); (r.log || []).forEach(appendLog); return; }
  if (r.exists) {
    if (confirm('These files already exist:\n\n' + r.exists.join('\n') + '\n\nOverwrite them?')) return saveRun(true);
    return;
  }
  appendLog(`── saved ${body.name} ──`); r.log.forEach(appendLog);
  s.name = body.name; renderSlots();
  toast(`Saved ${r.written.length} file(s) as ${body.name}`, 'ok');
  await refreshState();
}

init();
