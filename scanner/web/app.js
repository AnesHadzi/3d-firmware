import * as api from './api.js';

const $ = (id) => document.getElementById(id);
const MODES = {
  auto: { label: 'Auto', desc: 'Recommended. A quick first pass picks the number of stops and the exposure for this object.' },
  detailed: { label: 'Detailed', desc: 'More frames per stop. Slower, finest detail.' },
  quick: { label: 'Quick', desc: 'Single frame per stop. Fast check that the object scans well.' },
};
const KIND = { scan: 'Scan', calib: 'Calibration', plane: 'Laser plane' };
const INFO_ICON = '<span class="tip" aria-hidden="true"><svg width="15" height="15" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9" fill="none" stroke="currentColor" stroke-width="2"/><path d="M12 11v6M12 7.5v.5" stroke="currentColor" stroke-width="2" stroke-linecap="round"/></svg></span>';

const S = {
  view: 'scan', calMode: 'manual', mode: sessionStorage.getItem('mode') || 'auto',
  status: null, calib: null, viewer: null, viewerKey: '', poller: null,
  savedStops: {}, lastJobState: '',
};
if (!MODES[S.mode]) S.mode = 'auto';

// ---------- small helpers ----------
function el(tag, props, ...kids) {
  const e = document.createElement(tag);
  Object.assign(e, props || {});
  for (const k of kids) e.append(k);
  return e;
}
function setKv(box, rows) {
  box.replaceChildren(...rows.map(([k, v, mono]) =>
    el('div', { className: 'kv' }, el('span', { textContent: k }), el('span', { textContent: v, className: mono ? 'mono' : '' }))));
}
const fmtDate = (iso) => { const d = new Date(iso); return isNaN(d) ? (iso || '–') : d.toLocaleString(); };
const project = () => (S.status && S.status.project) || null;
const jobOf = () => (S.status && S.status.job) || { state: 'idle', log: [] };
const running = () => jobOf().state === 'running';

let toastTimer;
function toast(msg, info) {
  const t = $('toast');
  t.textContent = msg;
  t.className = 'toast' + (info ? ' info' : '');
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.hidden = true; }, 5000);
}
// Runs an API action; shows the error as a toast. Returns undefined on failure.
async function act(fn) {
  try {
    const r = await fn();
    if (S.poller) S.poller.pollNow();
    return r ?? true;
  } catch (e) {
    toast(e.message);
    if (S.poller) S.poller.pollNow();
    return undefined;
  }
}

// ---------- dialogs ----------
function askName({ title, value = '', ok = 'OK', note = '' }) {
  return new Promise((resolve) => {
    const d = $('nameDialog');
    $('nameTitle').textContent = title;
    $('nameInput').value = value;
    $('nameNote').textContent = note || 'Letters, digits, - and _ (up to 40 characters).';
    $('nameOk').textContent = ok;
    d.addEventListener('close', () => resolve(d.returnValue === 'ok' ? $('nameInput').value.trim() : null), { once: true });
    d.returnValue = 'cancel';
    d.showModal();
    $('nameInput').select();
  });
}
$('nameCancel').addEventListener('click', () => $('nameDialog').close('cancel'));
function confirmBox({ title, text, ok = 'OK', danger = false }) {
  return new Promise((resolve) => {
    const d = $('confirmDialog');
    $('confirmTitle').textContent = title;
    $('confirmText').textContent = text;
    const b = $('confirmOk');
    b.textContent = ok;
    b.className = 'btn ' + (danger ? 'danger' : 'primary');
    d.addEventListener('close', () => resolve(d.returnValue === 'ok'), { once: true });
    d.returnValue = 'cancel';
    d.showModal();
  });
}

// ---------- navigation ----------
function showView(v) {
  S.view = v;
  for (const id of ['scan', 'library', 'advanced', 'about', 'calib']) $('view-' + id).hidden = id !== v;
  document.querySelectorAll('.navbtn').forEach((b) => {
    if (b.dataset.view === v) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current');
  });
  if (v === 'scan' && S.viewer) S.viewer.resize();
  loadView();
  history.replaceState(null, '', '#' + v);
}
// Data for a view is only requested once the first status poll has made this tab the owner.
function loadView() {
  if (!S.status) return;
  if (S.view === 'library') loadLibrary();
  if (S.view === 'advanced') loadConfig();
  if (S.view === 'about') loadAbout();
  if (S.view === 'calib') loadCalib();
}
document.querySelectorAll('.navbtn').forEach((b) => b.addEventListener('click', () => showView(b.dataset.view)));
$('calibChip').addEventListener('click', () => showView('calib'));
$('mCalib').addEventListener('click', () => showView('calib'));

// ---------- status handling ----------
function onStatus(st) {
  $('connLost').hidden = true;
  if (!st.owner) { renderInUse(st); return; }
  $('inUse').hidden = true;
  const firstTime = !S.status;
  S.status = st;
  if (firstTime) loadView();
  const p = st.project;
  if (p && !(p.name in S.savedStops)) S.savedStops[p.name] = p.stops;
  renderHeader();
  renderScan();
  renderMaintenanceJob();
  const js = st.job.state;
  if (S.lastJobState === 'running' && js !== 'running') {
    if (S.view === 'library') loadLibrary();
  }
  S.lastJobState = js;
  if (S.view === 'calib') loadCalib();
  syncViewer();
}
function onStatusError() {
  $('connLost').hidden = false;
}

function renderInUse(st) {
  S.status = null;
  const u = st.in_use || {};
  const j = st.job || {};
  let status = 'Idle';
  if (j.state === 'running') status = 'Busy · ' + (j.name || 'job') + (j.log && j.log.length ? ' · ' + j.log[j.log.length - 1] : '');
  const rows = [['Used by', [u.agent, u.ip].filter(Boolean).join(' · ') || 'unknown'], ['Since', fmtDate(u.since), true], ['Status', status]];
  if (st.project) rows.push(['Project', st.project.name, true]);
  setKv($('inUseInfo'), rows);
  $('inUse').hidden = false;
}

function renderHeader() {
  const p = project();
  $('projName').textContent = p ? p.name : 'No project';
  const dirty = p && p.stops !== S.savedStops[p.name];
  const d = $('projDirty');
  d.textContent = !p ? '' : (dirty ? '● unsaved changes' : 'saved');
  d.className = 'small ' + (dirty ? 'dirty' : 'muted');
  for (const id of ['btnSave', 'btnSaveAs', 'btnExport']) $(id).disabled = !p;
  const ok = S.status.calib && S.status.calib.cameras && S.status.calib.plane;
  $('calibChip').className = 'chip' + (ok ? ' ok' : '');
  $('calibChipText').textContent = ok ? 'Calibrated' : 'Requires calibration';
}

// ---------- scan view ----------
function renderModes() {
  const box = $('modes');
  box.replaceChildren(...Object.entries(MODES).map(([k, m]) => {
    const b = el('button', { className: 'mode', title: m.desc, type: 'button' });
    b.append(m.label);
    b.insertAdjacentHTML('beforeend', INFO_ICON);
    b.setAttribute('aria-pressed', String(S.mode === k));
    b.setAttribute('aria-label', m.label + '. ' + m.desc);
    b.addEventListener('click', () => {
      S.mode = k; sessionStorage.setItem('mode', k);
      renderModes(); if (S.status) renderScan();
    });
    return b;
  }));
}

function renderScan() {
  const st = S.status;
  const job = jobOf();
  const run = job.state === 'running';
  const scanRun = run && job.name === 'scan';
  const p = project();
  const lastLine = job.log && job.log.length ? job.log[job.log.length - 1] : '';
  document.querySelectorAll('#modes .mode').forEach((b) => { b.disabled = run; });

  const btn = $('scanBtn');
  if (scanRun) { btn.textContent = 'Stop'; btn.className = 'btn big-btn danger'; btn.disabled = false; }
  else if (run) { btn.textContent = 'Busy: ' + (job.name || 'job'); btn.className = 'btn big-btn'; btn.disabled = true; }
  else { btn.textContent = 'Scan · ' + MODES[S.mode].label; btn.className = 'btn big-btn primary'; btn.disabled = false; }

  const fill = $('scanBar');
  const done = !run && job.name === 'scan' && job.state === 'done';
  fill.className = 'bar-fill' + (run ? ' busy' : (done ? ' ok' : ''));
  fill.style.width = done ? '100%' : '';

  let text;
  const calOk = st.calib && st.calib.cameras && st.calib.plane;
  if (scanRun) text = 'Scanning stop ' + ((p ? p.stops : 0) + 1) + ' · ' + (lastLine || 'starting…');
  else if (run) text = 'Scanner is busy: ' + (job.name || 'job');
  else if (job.name === 'scan' && job.state === 'done') text = 'Done · ' + (p ? p.stops : 0) + ' stops captured. Turn the object, then scan the next stop.';
  else if (job.name === 'scan' && job.state === 'failed') text = (job.cancelled ? 'Stopped' : 'Failed (exit code ' + job.exit_code + ')') + (lastLine ? ' · ' + lastLine : '');
  else text = calOk ? 'Ready' : 'Calibrate first for accurate results';
  $('scanText').textContent = text;

  const logBox = $('scanLogBox');
  const showLog = job.name === 'scan' && job.log && job.log.length > 0;
  logBox.hidden = !showLog;
  if (showLog) $('scanLog').textContent = job.log.join('\n');

  $('viewerEmpty').hidden = !!(p && p.stops > 0) || run;
}

$('scanBtn').addEventListener('click', async () => {
  $('scanBtn').disabled = true; // renderScan re-enables it on the next poll
  const job = jobOf();
  if (job.state === 'running') {
    if (job.name === 'scan') await act(() => api.post('/api/job/cancel'));
    return;
  }
  let p = project();
  if (!p || p.kind !== 'scan') {
    const n = new Date(), z = (v) => String(v).padStart(2, '0');
    const name = 'scan-' + n.getFullYear() + z(n.getMonth() + 1) + z(n.getDate()) + '-' + z(n.getHours()) + z(n.getMinutes()) + z(n.getSeconds());
    if (!(await act(() => api.post('/api/projects', { name })))) return;
  }
  await act(() => api.post('/api/scan', { mode: S.mode }));
});
$('rotL').addEventListener('click', () => S.viewer && S.viewer.rotate(-30));
$('rotR').addEventListener('click', () => S.viewer && S.viewer.rotate(30));
$('rotReset').addEventListener('click', () => S.viewer && S.viewer.resetView());

async function initViewer() {
  try {
    const { createViewer } = await import('./viewer.js');
    S.viewer = createViewer($('viewer'));
    syncViewer();
  } catch (e) {
    console.error(e);
    $('viewerErrorText').textContent = 'The 3D library could not be loaded (' + e.message + '). Scanning still works.';
    $('viewerError').hidden = false;
    $('viewerEmpty').hidden = true;
  }
}

// Reload the stop clouds whenever the project or its stop count changes.
async function syncViewer() {
  const p = project();
  if (!S.viewer) return;
  const key = p ? p.name + ':' + p.stops : '';
  if (key === S.viewerKey) return;
  const prevName = S.viewerKey.split(':')[0];
  S.viewerKey = key;
  try {
    const urls = p && p.stops > 0 ? await api.get('/api/projects/' + encodeURIComponent(p.name) + '/stops') : [];
    const r = await S.viewer.setStops(urls, { resetCamera: !p || p.name !== prevName });
    if (r === null) return;
    $('viewInfo').textContent = r.size
      ? 'Size ' + r.size.map((v) => v.toFixed(0)).join(' × ') + ' mm · ' + urls.length + ' stops · ' + r.points.toLocaleString() + ' points'
      : '';
  } catch (e) {
    S.viewerKey = ''; // retry on the next poll
    if (e.status !== 403) console.error(e);
  }
}

// ---------- header actions ----------
$('btnSave').addEventListener('click', async () => {
  const p = project(); if (!p) return;
  if (await act(() => api.post('/api/project/save', { mode: S.mode }))) {
    S.savedStops[p.name] = p.stops;
    renderHeader();
    toast('Saved ' + p.name, true);
  }
});
$('btnSaveAs').addEventListener('click', async () => {
  const p = project(); if (!p) return;
  const to = await askName({ title: 'Save as', value: p.name + '_copy', ok: 'Save', note: 'Copies the project on the scanner: raw frames, stop clouds and settings.' });
  if (to && await act(() => api.post('/api/projects/' + encodeURIComponent(p.name) + '/copy', { to }))) {
    S.savedStops[to] = p.stops;
    toast('Saved as ' + to, true);
  }
});
$('btnExport').addEventListener('click', () => {
  const p = project(); if (!p) return;
  $('exportTitle').textContent = 'Export ' + p.name;
  $('exportText').textContent = p.stops ? '' : 'This project has no stops yet';
  $('exportDialog').showModal();
});
$('exportGo').addEventListener('click', async () => {
  const p = project(); if (!p) return;
  const fmt = document.querySelector('input[name=fmt]:checked').value;
  $('exportText').textContent = 'Preparing…';
  try {
    await api.download('/api/export?project=' + encodeURIComponent(p.name) + '&format=' + fmt, p.name + '.' + fmt);
    $('exportText').textContent = 'Downloaded ' + p.name + '.' + fmt;
  } catch (e) { $('exportText').textContent = e.message; }
});

// ---------- library ----------
async function loadLibrary() {
  let list;
  try { list = await api.get('/api/projects'); } catch (e) { toast(e.message); return; }
  const body = $('libBody');
  if (!list.length) {
    body.replaceChildren(el('tr', {}, el('td', { colSpan: 5, className: 'muted', textContent: 'No projects yet. Press New project.' })));
    return;
  }
  body.replaceChildren(...list.map((p) => {
    const link = (label, fn, cls) => { const b = el('button', { className: 'linkbtn ' + (cls || ''), textContent: label, type: 'button' }); b.setAttribute('aria-label', label + ' ' + p.name); b.addEventListener('click', fn); return b; };
    return el('tr', {},
      el('td', { className: 'mono', textContent: p.name }),
      el('td', { textContent: KIND[p.kind] || p.kind }),
      el('td', { textContent: String(p.stops) }),
      el('td', { className: 'muted', textContent: fmtDate(p.modified) }),
      el('td', {}, el('div', { className: 'acts' },
        link('Open', async () => { if (await act(() => api.post('/api/projects/' + encodeURIComponent(p.name) + '/open'))) showView('scan'); }),
        link('Rename', async () => {
          const to = await askName({ title: 'Rename ' + p.name, value: p.name, ok: 'Rename' });
          if (to && await act(() => api.post('/api/projects/' + encodeURIComponent(p.name) + '/rename', { to }))) loadLibrary();
        }),
        link('Delete', async () => {
          if (await confirmBox({ title: 'Delete ' + p.name + '?', text: 'The project and all its frames are removed from the scanner. This cannot be undone.', ok: 'Delete', danger: true })
            && await act(() => api.del('/api/projects/' + encodeURIComponent(p.name)))) loadLibrary();
        }, 'bad'))));
  }));
}
$('btnNewProject').addEventListener('click', async () => {
  const name = await askName({ title: 'New project', value: '', ok: 'Create' });
  if (name && await act(() => api.post('/api/projects', { name }))) showView('scan');
});

// ---------- advanced ----------
const titleCase = (s) => s.replace(/_/g, ' ').replace(/^./, (c) => c.toUpperCase());
function flatten(obj, prefix = '') {
  const rows = [];
  for (const [k, v] of Object.entries(obj)) {
    if (v && typeof v === 'object' && !Array.isArray(v)) rows.push(...flatten(v, prefix + k + '.'));
    else rows.push([prefix + k, Array.isArray(v) ? JSON.stringify(v) : String(v), true]);
  }
  return rows;
}
async function loadConfig() {
  let cfg;
  try { cfg = await api.get('/api/config'); } catch (e) { toast(e.message); return; }
  const general = [];
  const cards = [];
  for (const [k, v] of Object.entries(cfg)) {
    if (v && typeof v === 'object' && !Array.isArray(v)) {
      const box = el('div');
      setKv(box, flatten(v));
      cards.push(el('section', { className: 'panel pad' }, el('h2', { textContent: titleCase(k) }), box));
    } else general.push([k, Array.isArray(v) ? JSON.stringify(v) : String(v), true]);
  }
  if (general.length) {
    const box = el('div'); setKv(box, general);
    cards.unshift(el('section', { className: 'panel pad' }, el('h2', { textContent: 'General' }), box));
  }
  cards.push(el('div', { className: 'dashed span-all', textContent: 'Settings are read-only here. Edit scanner.json on the scanner to change them.' }));
  $('configCards').replaceChildren(...cards);
}
function renderMaintenanceJob() {
  const job = jobOf();
  const show = (job.name === 'hwcheck' || job.name === 'off') && S.view === 'advanced';
  $('mJob').hidden = !show;
  if (!show) return;
  $('mJobHead').textContent = job.name + ' · ' + job.state + (job.exit_code != null ? ' (exit ' + job.exit_code + ')' : '');
  $('mJobLog').textContent = (job.log || []).join('\n');
}
$('mHw').addEventListener('click', () => act(() => api.post('/api/hwcheck')));
$('mOff').addEventListener('click', () => act(() => api.post('/api/off')).then((r) => r && toast('Laser and PWM off', true)));
$('mLogs').addEventListener('click', async () => {
  try {
    const text = await api.getText('/api/logs');
    const blob = new Blob([text], { type: 'text/plain' });
    const a = el('a', { href: URL.createObjectURL(blob), download: 'scanner-web.log' });
    document.body.append(a); a.click(); a.remove();
  } catch (e) { toast(e.message); }
});
for (const [id, action, label] of [['mReboot', 'reboot', 'Reboot'], ['mShutdown', 'shutdown', 'Shut down']]) {
  $(id).addEventListener('click', async () => {
    if (await confirmBox({ title: label + ' the scanner?', text: action === 'reboot' ? 'The scanner restarts. This page reconnects when it is back.' : 'The scanner powers down. You must switch it on again by hand.', ok: label, danger: true })) {
      if (await act(() => api.post('/api/power', { action }))) toast(label + ' requested', true);
    }
  });
}

// ---------- about ----------
let aboutText = '';
async function loadAbout() {
  let s;
  try { s = await api.get('/api/system'); } catch (e) { toast(e.message); return; }
  const hw = [['Computer', (s.model || 'unknown') + (s.ram_gb ? ' · ' + s.ram_gb + ' GB' : '')], ['Cameras', '2 × InnoMaker IMX296 mono'], ['Laser', '450 nm line'], ['Motion controller', 'SKR Pico · not connected'], ['Serial number', s.serial || 'unknown', true], ['Hostname', s.hostname || 'unknown', true]];
  const sw = [['OS image', s.image || 'unknown', true], ['Base', s.base || 'unknown'], ['Kernel', s.kernel || 'unknown', true], ['scanner', s.scanner || 'unknown', true], ['libcamera', s.libcamera || 'unknown', true], ['OpenCV', s.opencv || 'unknown', true], ['libgpiod', s.libgpiod || 'unknown', true]];
  setKv($('aboutHw'), hw);
  setKv($('aboutSw'), sw);
  aboutText = [...hw, ...sw].map(([k, v]) => k + ': ' + v).join('\n');
}
$('copyInfo').addEventListener('click', async () => {
  let ok = false;
  try { await navigator.clipboard.writeText(aboutText); ok = true; } catch (e) {
    // http://scanner3d.local is not a secure context, so fall back to execCommand.
    const ta = el('textarea', { value: aboutText });
    ta.style.position = 'fixed'; ta.style.opacity = '0';
    document.body.append(ta); ta.select();
    try { ok = document.execCommand('copy'); } catch (e2) { ok = false; }
    ta.remove();
  }
  $('copyNote').textContent = ok ? 'Copied' : 'Copy failed';
});

// ---------- calibration ----------
const POSES_MAX = 40, PLANE_MAX = 6;
const MIN_POSES = 10, MIN_PLANE = 3;
async function loadCalib() {
  try { S.calib = await api.get('/api/calib/state'); } catch (e) { return; }
  renderCalib();
}
function stepBadge(node, ok) {
  node.textContent = ok ? 'Pass' : 'Not done';
  node.style.color = ok ? 'var(--okfg)' : 'var(--warn)';
}
const num = (v, d) => (typeof v === 'number' ? v.toFixed(d) : '–');
function renderCalib() {
  const c = S.calib; if (!c) return;
  const busy = running();
  const poses = c.poses || 0, pos = c.plane_positions || 0;
  $('poseCount').textContent = poses + ' / ' + POSES_MAX;
  const pb = $('poseBar');
  pb.style.width = Math.min(100, poses / POSES_MAX * 100) + '%';
  pb.className = 'bar-fill' + (poses >= 25 ? ' ok' : '');
  $('planeCount').textContent = pos + ' / ' + PLANE_MAX;
  stepBadge($('camStep'), c.cameras_ok);
  stepBadge($('planeStep'), c.plane_ok);
  $('btnPose').disabled = busy;
  $('btnNewCalib').disabled = busy;
  $('btnNewPlane').disabled = busy;
  $('btnCalib').disabled = busy || poses < MIN_POSES;
  $('btnCalib').className = 'btn big-btn' + (poses >= MIN_POSES && !c.cameras_ok ? ' ok' : '');
  $('btnPlanePos').disabled = busy || !c.cameras_ok;
  $('btnFit').disabled = busy || pos < MIN_PLANE;
  $('btnFit').className = 'btn big-btn' + (pos >= MIN_PLANE && !c.plane_ok ? ' ok' : '');
  const r = c.report || {};
  $('rmsText').textContent = [num(r.rms0, 2), num(r.rms1, 2), num(r.rms_stereo, 2)].join(' · ') + ' px';
  $('residualText').textContent = num(r.plane_rms_mm, 2) + ' mm';
  const job = jobOf();
  const box = $('calJobBox');
  box.hidden = !/^(calib|plane)-/.test(job.name || '');
  if (!box.hidden) {
    $('calJobHead').textContent = job.name + ' · ' + job.state + (job.exit_code != null && job.state !== 'running' ? ' (exit ' + job.exit_code + ')' : '');
    $('calJobLog').textContent = (job.log || []).join('\n');
  }
}
function setCalMode(m) {
  S.calMode = m;
  $('calManual').className = m === 'manual' ? 'on' : '';
  $('calAuto').className = m === 'auto' ? 'on' : '';
  $('calManual').setAttribute('aria-pressed', String(m === 'manual'));
  $('calAuto').setAttribute('aria-pressed', String(m === 'auto'));
  $('calManualBox').hidden = m !== 'manual';
  $('calAutoBox').hidden = m !== 'auto';
  $('calModeText').textContent = m === 'manual' ? 'Hold and move the board by hand' : 'Motors move the board (needs turntable)';
}
$('calManual').addEventListener('click', () => setCalMode('manual'));
$('calAuto').addEventListener('click', () => setCalMode('auto'));
for (const [id, path] of [['btnPose', '/api/calib/pose'], ['btnCalib', '/api/calib/run'], ['btnPlanePos', '/api/plane/position'], ['btnFit', '/api/plane/fit']]) {
  $(id).addEventListener('click', () => act(() => api.post(path)));
}

for (const [id, kind, label] of [['btnNewCalib', 'calib', 'camera calibration poses'], ['btnNewPlane', 'plane', 'laser plane positions']]) {
  $(id).addEventListener('click', async () => {
    if (confirm('Start over? This begins a new, empty set of ' + label + '. The old set stays in the Library.')) {
      await act(() => api.post('/api/calib/new', { kind }));
      loadCalib();
    }
  });
}

// ---------- start ----------
renderModes();
const first = location.hash.slice(1);
showView(['scan', 'library', 'advanced', 'about', 'calib'].includes(first) ? first : 'scan');
S.poller = api.startPolling(onStatus, onStatusError);
initViewer();
