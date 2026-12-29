import * as api from './api.js';
import { RecordStream, PointCloud } from './cloud.js';
import { stationsFromPoses, posesCsv, buildScanFile, parseScanFile, binaryStl } from './scanfile.js';

const $ = (id) => document.getElementById(id);
const MODES = {
  auto: { label: 'Auto', desc: 'Recommended. A quick first pass picks the number of stops and the exposure for this object.' },
  detailed: { label: 'Detailed', desc: 'More frames per stop. Slower, finest detail.' },
  quick: { label: 'Quick', desc: 'Single frame per stop. Fast check that the object scans well.' },
};
const KIND = { scan: 'Scan', calib: 'Calibration', plane: 'Laser plane' };
const INFO_ICON = '<span class="tip" aria-hidden="true"><svg width="15" height="15" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9" fill="none" stroke="currentColor" stroke-width="2"/><path d="M12 11v6M12 7.5v.5" stroke="currentColor" stroke-width="2" stroke-linecap="round"/></svg></span>';

const S = {
  view: 'scan', calMode: 'manual', mode: 'auto',
  status: null, calib: null, viewer: null, meshViewer: null, poller: null,
  scanView: { id: null, n: 0, busy: false, meshed: null, file: null, mesh: null, inputs: null, build: 0, worker: null, add: null },
  savedStops: {}, lastJobState: '', net: null, updating: false,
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
const scanning = () => running() && jobOf().name === 'scan';   // the points are still coming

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

// The scanner remembers the last scan mode, object finish and export format for every browser.
const touched = new Set();   // keys changed on this page before the stored settings arrived win over them
function saveSetting(key, value) { touched.add(key); api.post('/api/settings', { [key]: value }).catch(() => {}); }
// The scanner's name (its host name) at the top left and in the browser tab.
function setBrand(name) {
  if (!name) return;
  $('brandName').textContent = name;
  document.title = name;
}
async function loadSettings() {
  let st;
  try { st = await api.get('/api/settings'); } catch (e) { return; }
  setBrand(st.name);
  if (MODES[st.mode] && !touched.has('mode')) { S.mode = st.mode; renderModes(); renderScan(); }
  if (st.finish && !touched.has('finish')) $('finish').value = st.finish;
  const r = document.querySelector('input[name=fmt][value="' + st.export_format + '"]');
  if (r && !r.disabled && !touched.has('export_format')) r.checked = true;
}
const fmtBytes = (n) => n == null ? '–' : n >= 1e9 ? (n / 1e9).toFixed(1) + ' GB' : n >= 1e6 ? (n / 1e6).toFixed(1) + ' MB' : Math.max(1, Math.round(n / 1e3)) + ' kB';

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
  if (v !== 'preview' && PV.on) pvStop();
  S.view = v;
  if (v === 'preview' && S.status && !S.status.bench) v = 'advanced';
  for (const id of ['scan', 'library', 'network', 'settings', 'advanced', 'preview', 'about', 'calib']) $('view-' + id).hidden = id !== v;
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
  if (S.view === 'network') loadNetwork();
  if (S.view === 'settings') loadSettingsView();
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
  if (firstTime) { loadView(); loadSettings(); }
  const p = st.project;
  if (p && !(p.name in S.savedStops)) S.savedStops[p.name] = p.stops;
  renderHeader();
  renderScan();
  renderMaintenanceJob();
  $('navPreview').hidden = !st.bench;
  if (!st.bench && S.view === 'preview') showView('advanced');
  renderPreviewState();
  const js = st.job.state;
  if (S.lastJobState === 'running' && js !== 'running') {
    S.covKey = null;   // the calibration views refresh after every job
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
      S.mode = k; saveSetting('mode', k);
      renderModes(); if (S.status) renderScan();
    });
    return b;
  }));
}

// How a scan job ended.
function outcome(job) {
  if (job.state === 'done') return 'Done · scan saved.';
  const log = job.log || [], why = [...log].reverse().find((l) => /^scanner:/.test(l)) || log[log.length - 1] || '';
  return (job.cancelled ? 'Stopped · scan saved' : 'Failed (exit code ' + job.exit_code + ')') + (why ? ' · ' + why : '');
}

function renderScan() {
  const st = S.status;
  const job = jobOf();
  const run = job.state === 'running';
  const scanRun = run && job.name === 'scan';
  const poseRun = run && job.name === 'pose';
  const tiltRun = run && job.name === 'tilt';
  const homeRun = run && job.name === 'home';
  const scanBefore = job.name === 'home' && st.last_scan ? outcome(st.last_scan) + ' · ' : '';
  const p = project();
  const lastLine = job.log && job.log.length ? job.log[job.log.length - 1] : '';
  document.querySelectorAll('#modes .mode').forEach((b) => { b.disabled = run; });

  const btn = $('scanBtn');
  if (scanRun || poseRun || tiltRun || homeRun) { btn.textContent = 'Stop'; btn.className = 'btn big-btn danger'; btn.disabled = false; }
  else if (run) { btn.textContent = 'Busy: ' + (job.name || 'job'); btn.className = 'btn big-btn'; btn.disabled = true; }
  else { btn.textContent = 'Scan · ' + MODES[S.mode].label; btn.className = 'btn big-btn primary'; btn.disabled = false; }

  const fill = $('scanBar');
  const done = !run && job.name === 'scan' && job.state === 'done';
  fill.className = 'bar-fill' + (run ? ' busy' : (done ? ' ok' : ''));
  fill.style.width = done ? '100%' : '';

  let text;
  const calOk = st.calib && st.calib.cameras && st.calib.plane;
  // The full scan alternates pose, scan-pose and move (and tilts between turns): the last line with one of their prefixes says which is running.
  const phase = [...(job.log || [])].reverse().find((l) => /^(pose|scan|move|tilt):/.test(l)) || '';
  const why = [...(job.log || [])].reverse().find((l) => /^scanner:/.test(l)) || lastLine;   // `scanner off` logs after the error
  const station = (job.log || []).map((l) => (l.match(/^station: (\d+\/\d+)/) || [])[1]).filter(Boolean).pop();
  const at = station ? ' · station ' + station : '';
  if (poseRun) text = 'Turning the disc…';
  else if (tiltRun) text = 'Tilting…';
  else if (homeRun) text = scanBefore + 'moving home…';
  else if (job.name === 'home') text = scanBefore + (job.state === 'done' ? 'at home' : (job.cancelled ? 'home stopped' : 'home failed' + (why ? ' · ' + why : '')));
  else if (scanRun && phase.startsWith('move:')) text = 'Turning' + at;
  else if (scanRun && phase.startsWith('tilt:')) text = 'Tilting' + at;
  else if (scanRun && !phase.startsWith('scan:')) text = 'Measuring the pose · laser off' + at + ' · ' + (lastLine || 'starting…');
  else if (scanRun) text = 'Scanning · laser on' + at + ' · ' + (lastLine || 'starting…');
  else if (run) text = 'Scanner is busy: ' + (job.name || 'job');
  else if (job.name === 'pose' && job.state === 'failed') text = (job.cancelled ? 'Turn stopped' : 'Turn failed') + (why ? ' · ' + why : '');
  else if (job.name === 'tilt' && job.state === 'failed') text = (job.cancelled ? 'Tilt stopped' : 'Tilt failed') + (why ? ' · ' + why : '');
  else if (job.name === 'scan') text = outcome(job);
  else text = calOk ? 'Ready' : 'Calibrate first for accurate results';
  $('scanText').textContent = text;

  const logBox = $('scanLogBox');
  const showLog = ['scan', 'pose', 'tilt', 'home'].includes(job.name) && job.log && job.log.length > 0;
  logBox.hidden = !showLog;
  if (showLog) $('scanLog').textContent = job.log.join('\n');

  $('viewerEmpty').hidden = !!S.scanView.file || !!(st.scan && st.scan.points > 0) || run;

  // Pose turns the disc one step (debug).
  $('poseBtn').disabled = run || !st.motor;
  $('tiltBtn').disabled = run || !st.motor;
  $('homeBtn').disabled = run || !st.motor;
  const po = st.pose && st.pose.ok ? st.pose : null;
  $('poseText').textContent = po
    ? 'Pose: turn ' + po.turn_deg.toFixed(2) + '° · tilt ' + po.tilt_deg.toFixed(2) + '° · shift ' + po.shift_mm.map((v) => v.toFixed(1)).join(' / ') + ' mm' +
      (typeof po.moved_deg === 'number' ? ' · moved since the last pose ' + po.moved_deg.toFixed(2) + '° / ' + po.moved_mm.toFixed(1) + ' mm' : '')
    : '';
}

$('scanBtn').addEventListener('click', async () => {
  $('scanBtn').disabled = true; // renderScan re-enables it on the next poll
  const job = jobOf();
  if (job.state === 'running') {
    if (['scan', 'pose', 'tilt', 'home'].includes(job.name)) await act(() => api.post('/api/job/cancel'));
    return;
  }
  await act(() => api.post('/api/scan'));
});
$('poseBtn').addEventListener('click', async () => {
  $('poseBtn').disabled = true;
  await act(() => api.post('/api/pose'));
});
$('tiltBtn').addEventListener('click', async () => {
  $('tiltBtn').disabled = true;
  await act(() => api.post('/api/tilt', { deg: Number($('tiltDeg').value) }));
});
$('homeBtn').addEventListener('click', async () => {
  $('homeBtn').disabled = true;
  await act(() => api.post('/api/home'));
});
$('rotL').addEventListener('click', () => S.viewer && S.viewer.rotate(-30));
$('rotR').addEventListener('click', () => S.viewer && S.viewer.rotate(30));
$('rotReset').addEventListener('click', () => S.viewer && S.viewer.resetView());
$('meshReset').addEventListener('click', () => S.meshViewer && S.meshViewer.resetView());

async function initViewer() {
  try {
    const { createViewer } = await import('./viewer.js');
    S.viewer = createViewer($('viewer'));
    S.meshViewer = createViewer($('meshViewer'));
    syncViewer();
  } catch (e) {
    console.error(e);
    $('viewerErrorText').textContent = 'The 3D library could not be loaded (' + e.message + '). Scanning still works.';
    $('viewerError').hidden = false;
    $('viewerEmpty').hidden = true;
  }
}

// The Mesh choice -> what buildMesh takes.
const MESH_STYLES = { real: { voxel: 0.4, fine: 0.4, flat: {} }, smooth: { voxel: 0.4, smooth: 5 }, fine: {} };

const scannerInputs = () => Promise.all([api.getText('/files/poses.csv'), api.get('/api/scan/rig')]);

// When a scan has ended: the mesh is built in a worker from the cloud (two-camera points) and the poses of its frames.
async function buildMeshView(id, inputs = scannerInputs) {
  const sv = S.scanView;
  if (sv.meshed === id) return;
  const cloud = S.viewer.scanCloud();
  if (!cloud) return;
  stopMesh();
  const run = sv.build;
  sv.meshed = id;
  sv.inputs = inputs;
  const info = $('meshInfo');
  info.textContent = 'Building the mesh…';
  try {
    const [poses, rig] = await inputs();
    if (run !== sv.build) return;
    const worker = sv.worker = new Worker('./mesh_worker.js', { type: 'module' });
    const how = { dots: $('useDots').checked, icp: $('useIcp').checked };
    const m = await new Promise((resolve, reject) => {
      worker.onmessage = (e) => {
        if (e.data.progress) info.textContent = e.data.progress;
        else if (e.data.processed && !e.data.verts) {
          if (run === sv.build) { S.viewer.processedSet(e.data.processed.pos, e.data.processed.col); showScanSize(); }
        }
        else if (e.data.error) reject(new Error(e.data.error));
        else resolve(e.data);
      };
      worker.onerror = (e) => reject(new Error(e.message || 'the mesh worker failed'));
      const add = sv.add && { cloud: sv.add.cloud, poses: sv.add.poses, rig: sv.add.rig, matches: sv.add.matches, index: sv.add.index };
    const cut = Number($('cutMm').value) || 0;
      worker.postMessage({ cloud, poses, rig, opts: MESH_STYLES[$('meshStyle').value], how, add, cut, gaps: fillChoice(), reflect: $('noReflect').checked }, [cloud.pos.buffer, cloud.col.buffer, cloud.w.buffer, cloud.src.buffer, cloud.frame.buffer]);
    });
    worker.terminate();
    if (run !== sv.build) return; // a newer build or a new scan has started meanwhile
    showStations(m.table);
    if (sv.add && m.matches) { sv.add.matches = m.matches; showMatch(); }
    if (!m.tris.length) { info.textContent = 'No surface found: too few points seen by both cameras'; return; }
    const size = S.meshViewer.meshSet(m.draw);
    delete m.draw;   // on the graphics card now
    sv.mesh = m;
    renderFileButtons();
    $('meshEmpty').hidden = true;
    info.textContent = 'Size ' + size.map((v) => v.toFixed(0)).join(' × ') + ' mm · ' + (m.tris.length / 3).toLocaleString() + ' triangles · ' + (m.ms / 1000).toFixed(1) + ' s';
  } catch (e) {
    console.error(e);
    if (run === sv.build) info.textContent = 'Mesh failed: ' + e.message;
  }
}

// The Fill lines choice, or null when it is off (fill.js).
function fillChoice() {
  return $('fillOn').checked ? { gap: Number($('fillGap').value) || 0, depth: Number($('fillDepth').value) || 0 } : null;
}

// Stops a mesh being built and drops the one on screen.
function stopMesh() {
  const sv = S.scanView;
  sv.build++;
  if (sv.worker) { sv.worker.terminate(); sv.worker = null; }
  sv.mesh = null;
  renderFileButtons();
}

function showStations(table) {
  const off = table.filter((r) => r.marked).length;
  $('stationBox').hidden = false;
  $('stationSum').textContent = 'Stations' + (off ? ' · ' + off + ' where dots and motor differ by more than 0.5°' : '');
  $('stationBody').replaceChildren(...table.map((r, k) => el('tr', {},
    ...[String(k + 1), r.deg.toFixed(2) + '°', r.mm.toFixed(2) + ' mm', r.marked ? 'dots ≠ motor' : ''].map((t) => el('td', { textContent: t })))));
}

function clearMesh() {
  stopMesh();
  const sv = S.scanView;
  sv.meshed = null; sv.inputs = null; sv.add = null; $('mergeBar').hidden = true;
  S.meshViewer.meshClear(); if (S.viewer) S.viewer.processedClear(); $('meshEmpty').hidden = false; $('meshInfo').textContent = ''; $('stationBox').hidden = true;
}

// The same scan again, placed differently.
function rebuildMesh() {
  const sv = S.scanView;
  if (!sv.inputs) return;
  const key = sv.meshed;
  sv.meshed = null;
  buildMeshView(key, sv.inputs);
}
$('meshStyle').addEventListener('change', rebuildMesh);
for (const id of ['useDots', 'useIcp']) {
  $(id).addEventListener('change', () => {
    if (S.scanView.add) S.scanView.add.matches = null;   // the points moved: match again
    rebuildMesh();
    liveReset();
  });
}

// ---------- the second scan, of the object turned over ----------
function showMatch() {
  const { name, matches, index } = S.scanView.add, m = matches[index];
  const weak = m.score < 0.5 || m.gap > 0.2;
  $('mergeInfo').textContent = name + ' · match ' + (index + 1) + ' of ' + matches.length + ' · gap ' + m.gap.toFixed(2) + ' mm' +
    (weak ? ' · weak match, check the mesh' : '');
  $('nextMatch').disabled = matches.length < 2;
}
$('addScan').addEventListener('click', () => $('addScanFile').click());
$('addScanFile').addEventListener('change', async () => {
  const f = $('addScanFile').files[0];
  $('addScanFile').value = '';
  if (!f || !S.scanView.inputs) return;
  try {
    const scan = parseScanFile(await f.arrayBuffer());
    const sv = S.scanView, points = new PointCloud(), dv = new DataView(scan.records), rec = scan.recordBytes;
    for (let o = 0; o + rec <= scan.records.byteLength; o += rec) {
      points.add(dv.getFloat32(o, true), dv.getFloat32(o + 4, true), dv.getFloat32(o + 8, true), dv.getFloat32(o + 12, true),
        0, 0, 0, dv.getUint8(o + 16), dv.getUint32(o + 17, true));
    }
    const n = points.n;
    sv.add = {
      name: f.name, poses: posesCsv(scan.meta.stations), rig: { ...scan.meta.rig, step_deg: scan.meta.step_deg }, matches: null, index: 0,
      cloud: { pos: points.pos.slice(0, n * 3), w: points.w.slice(0, n), src: points.src.slice(0, n), frame: points.frame.slice(0, n), n },
    };
    $('mergeBar').hidden = false;
    $('mergeInfo').textContent = f.name + ' · matching…';
    $('nextMatch').disabled = true;
    rebuildMesh();
  } catch (e) {
    toast(e.message);
  }
});
$('nextMatch').addEventListener('click', () => {
  const add = S.scanView.add;
  if (!add || !add.matches) return;
  add.index = (add.index + 1) % add.matches.length;
  showMatch();
  rebuildMesh();
});
$('cutMm').addEventListener('change', rebuildMesh);
for (const id of ['noReflect', 'fillOn', 'fillGap', 'fillDepth']) $(id).addEventListener('change', () => { rebuildMesh(); liveReset(); });
$('removeScan').addEventListener('click', () => { S.scanView.add = null; $('mergeBar').hidden = true; rebuildMesh(); });

// While a scan runs, the processed cloud is made anew every few seconds from the points so far: the finished stations
// aligned (Dots, ICP), filtered; only the mesh waits for the end. The last one stays on screen until the next is ready.
const live = { worker: null, id: null, busy: false, n: 0, at: 0, still: false };
async function liveProcess() {
  const sv = S.scanView;
  if (!S.viewer || sv.file || !running() || jobOf().name !== 'scan' || $('pointsShown').value !== 'processed') return;
  if (live.busy || Date.now() - live.at < 3000) return;
  const still = sv.n === live.n;   // no new points since the last time: the scanner is taking the next pose
  if (!sv.n || (still && live.still)) return;
  const id = sv.id;
  if (live.id !== id) { if (live.worker) live.worker.terminate(); live.worker = null; live.id = id; }
  if (!live.worker) live.worker = new Worker('./filter_worker.js', { type: 'module' });
  live.busy = true;
  live.n = sv.n;
  live.still = still;
  live.at = Date.now();
  const worker = live.worker;
  worker.onmessage = (e) => {
    live.busy = false;
    if (e.data.error) { console.error(e.data.error); return; }
    if (sv.id !== id || !scanning()) return;   // another scan, or it has ended: the mesh build has its own
    S.viewer.processedSet(e.data.pos, e.data.col);
    showScanSize();
  };
  try {
    const [poses, rig] = await scannerInputs();
    const cloud = S.viewer.scanCloud();
    if (!cloud || sv.id !== id || live.worker !== worker) { live.busy = false; return; }
    const how = { dots: $('useDots').checked, icp: $('useIcp').checked };
    worker.postMessage({ cloud, cut: Number($('cutMm').value) || 0, poses, rig, how, still, gaps: fillChoice(), reflect: $('noReflect').checked }, [cloud.pos.buffer, cloud.col.buffer, cloud.w.buffer, cloud.src.buffer, cloud.frame.buffer]);
  } catch (e) {
    console.error(e);
    live.busy = false;
  }
}
// Dots or ICP changed: the finished stations are fitted anew.
function liveReset() { if (live.worker) live.worker.terminate(); Object.assign(live, { worker: null, busy: false, n: 0, at: 0, still: false }); liveProcess(); }

function showScanSize() {
  const s = S.viewer.shown();
  if (s) $('viewInfo').textContent = 'Size ' + s.size.map((v) => v.toFixed(0)).join(' × ') + ' mm · ' + s.points.toLocaleString() + ' points';
}
$('pointsShown').addEventListener('change', () => {
  if (!S.viewer) return;
  S.viewer.showProcessed($('pointsShown').value === 'processed');
  showScanSize();
  liveProcess();
});

// ---------- the scan as a file on the user's computer ----------
function renderFileButtons() {
  const sv = S.scanView, sc = S.status && S.status.scan;
  $('saveScan').disabled = running() || !!sv.file || !(sc && sc.points > 0);
  $('openScan').disabled = running() || !S.viewer;
  $('stlBtn').disabled = !sv.mesh;
  $('addScan').disabled = running() || !sv.inputs;
}
const stamp = () => {
  const d = new Date(), p = (v) => String(v).padStart(2, '0');
  return d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate()) + '-' + p(d.getHours()) + p(d.getMinutes());
};

$('saveScan').addEventListener('click', async () => {
  $('saveScan').disabled = true;
  try {
    const [ply, [csv, rig]] = await Promise.all([api.getBuffer('/files/scan.ply'), scannerInputs()]);
    const parts = buildScanFile(new Uint8Array(ply), { rig: { stereo: rig.stereo, axis: rig.axis }, step_deg: rig.step_deg, stations: stationsFromPoses(csv) });
    api.saveBlob(new Blob(parts, { type: 'application/octet-stream' }), 'scan-' + stamp() + '.ply');
  } catch (e) {
    toast('Saving the scan failed: ' + e.message);
  }
  renderFileButtons();
});

$('openScan').addEventListener('click', () => $('openScanFile').click());
$('openScanFile').addEventListener('change', async () => {
  const f = $('openScanFile').files[0];
  $('openScanFile').value = '';   // the same file can be opened again
  if (!f || !S.viewer) return;
  const sv = S.scanView;
  try {
    const scan = parseScanFile(await f.arrayBuffer());
    const sc = S.status && S.status.scan;
    sv.file = { liveId: sc ? sc.id : null };
    sv.id = 'file';
    S.viewer.scanReset();
    clearMesh();
    sv.n = S.viewer.scanAppend(scan.records, scan.recordBytes, (S.status && S.status.calib && S.status.calib.fx) || 0);
    $('viewerEmpty').hidden = true;
    showScanSize();
    S.viewer.fitScan();
    const csv = posesCsv(scan.meta.stations);
    buildMeshView('file:' + f.name + ':' + Date.now(), async () => [csv, { ...scan.meta.rig, step_deg: scan.meta.step_deg }]);
  } catch (e) {
    toast(e.message);
  }
  renderFileButtons();
});

$('stlBtn').addEventListener('click', () => {
  const m = S.scanView.mesh;
  if (m) api.saveBlob(new Blob([binaryStl(m.verts, m.tris)], { type: 'model/stl' }), 'scan-' + stamp() + '.stl');
});

// The scan cloud lives in RAM on the scanner and grows while a scan runs. The viewer receives it as raw records from
// /api/scan/stream and appends them: only new points cross the network. A new scan (id) starts the cloud over.
async function syncViewer() {
  if (!S.viewer) return;
  const sc = S.status && S.status.scan;
  const sv = S.scanView;
  renderFileButtons();
  liveProcess();
  if (sv.file) {
    if (!sc || sc.id === sv.file.liveId) return;
    sv.file = null;   // a new scan replaces the opened one
  }
  if (!sc || sc.id !== sv.id) {
    if (sv.n || sv.id !== null) S.viewer.scanReset();
    clearMesh();
    sv.id = sc ? sc.id : null; sv.n = 0;
    $('viewInfo').textContent = '';
  }
  if (!sc || sv.busy) return;
  if (sv.n >= sc.points) {   // everything is here: once the job is over, make the mesh (the stream may end a poll before the job state does)
    const key = sc.id + ':' + sc.points;   // a resumed scan has more points: the mesh is built again
    if (sv.n && !scanning() && sv.meshed !== key) { S.viewer.fitScan(); buildMeshView(key); }
    return;
  }
  sv.busy = true;
  try {
    const rec = sc.record_bytes, fx = (S.status.calib && S.status.calib.fx) || 0;
    const res = await api.stream('/api/scan/stream?from=' + sv.n);
    const records = new RecordStream(rec); // one per stream: a broken stream's cut-off bytes are not carried over
    const reader = res.body.getReader();
    for (;;) {
      const { done, value } = await reader.read();
      if (done || sv.file) break;   // a file was opened meanwhile
      const whole = records.push(value);
      if (whole) {
        sv.n = S.viewer.scanAppend(whole, rec, fx);
        const s = S.viewer.scanSize();
        showScanSize();
        liveProcess();
      }
    }
    if (!sv.file && !scanning()) { S.viewer.fitScan(); buildMeshView(sc.id); } // finished: aim at the whole cloud, make the mesh
  } catch (e) {
    if (e.status !== 403 && e.status !== 409) console.error(e); // 409: another stream is still closing; retry next poll
  } finally {
    sv.busy = false;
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
$('finish').addEventListener('change', () => saveSetting('finish', $('finish').value));
document.querySelectorAll('input[name=fmt]').forEach((r) => r.addEventListener('change', () => { if (r.checked) saveSetting('export_format', r.value); }));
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
// One read-only group of scanner.json, laid out like the other rows.
const configRow = (title, box) => el('section', { className: 'sec' },
  el('div', { className: 'sec-head' }, el('h2', { textContent: title }), el('p', { textContent: 'From scanner.json, read-only.' })),
  el('div', { className: 'panel pad' }, box));
async function loadConfig() {
  let cfg;
  try { cfg = await api.get('/api/config'); } catch (e) { toast(e.message); return; }
  const general = [];
  const cards = [];
  for (const [k, v] of Object.entries(cfg)) {
    if (v && typeof v === 'object' && !Array.isArray(v)) {
      const box = el('div');
      setKv(box, flatten(v));
      cards.push(configRow(titleCase(k), box));
    } else general.push([k, Array.isArray(v) ? JSON.stringify(v) : String(v), true]);
  }
  if (general.length) {
    const box = el('div'); setKv(box, general);
    cards.unshift(configRow('General', box));
  }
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
// ---------- live camera preview (Preview page, bench tools) ----------
// `scanner preview` runs as a job on the scanner; this page fetches the two views up to 15 times a second, which also
// keeps the job alive (it stops by itself about 15 s after the page goes away).
const PV = { on: false, loop: 0, best: [0, 0], urls: [null, null], saved: '' };
const expFromSlider = (v) => {   // 50 us .. 50 ms, logarithmic, 2 significant digits
  const e = 50 * Math.pow(1000, v / 300), m = Math.pow(10, Math.floor(Math.log10(e)) - 1);
  return Math.round(e / m) * m;
};
const sliderFromExp = (e) => Math.round(300 * Math.log(e / 50) / Math.log(1000));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
function pvLabels() {
  const e = expFromSlider(+$('pvExp').value);
  $('pvExpV').textContent = e >= 1000 ? +(e / 1000).toFixed(1) + ' ms' : e + ' µs';
  $('pvGainV').textContent = (+$('pvGain').value).toFixed(1) + '×';
}
$('pvExp').value = sliderFromExp(2000);   // 2.0 ms
pvLabels();
$('pvExp').addEventListener('input', pvLabels);
$('pvGain').addEventListener('input', pvLabels);
for (const id of ['pvExp', 'pvGain']) {
  $(id).addEventListener('change', () => {
    if (!PV.on) return;
    PV.best = [0, 0];
    act(() => api.post('/api/preview/settings', { exp_us: expFromSlider(+$('pvExp').value), gain: +$('pvGain').value }));
  });
}
$('pvCross').addEventListener('change', () => $('pv').classList.toggle('nocross', !$('pvCross').checked));
$('pvZoom').addEventListener('change', () => { if (PV.on) act(() => api.post('/api/preview/settings', { zoom: $('pvZoom').checked })); });
$('pvClip').addEventListener('change', () => { if (PV.on) act(() => api.post('/api/preview/settings', { mark_clipped: $('pvClip').checked })); });
$('pvSave').addEventListener('click', () => act(() => api.post('/api/preview/settings', { save: true })).then((r) => r && toast('Saving the pair…', true)));
$('pvToggle').addEventListener('click', () => (PV.on ? pvStop() : pvStart()));
async function pvStart() {
  const r = await act(() => api.post('/api/preview/start', { exp_us: expFromSlider(+$('pvExp').value), gain: +$('pvGain').value, mark_clipped: $('pvClip').checked, zoom: $('pvZoom').checked }));
  if (!r) return;
  PV.best = [0, 0];
  pvRun();
}
async function pvStop() {
  PV.on = false;
  ++PV.loop;
  renderPreviewState();
  await act(() => api.post('/api/preview/stop'));
}
function pvRun() {
  PV.on = true;
  renderPreviewState();
  pvLoop(++PV.loop);
}
async function pvLoop(id) {
  while (PV.on && id === PV.loop) {
    const t0 = performance.now();
    const bufs = await Promise.all([0, 1].map((cam) => api.getBuffer('/api/preview/view?cam=' + cam).catch(() => null)));
    if (id !== PV.loop) return;
    bufs.forEach((buf, cam) => {
      if (!buf) return;   // no view yet (404)
      const url = URL.createObjectURL(new Blob([buf], { type: 'image/jpeg' }));
      $('pvImg' + cam).src = url;
      if (PV.urls[cam]) URL.revokeObjectURL(PV.urls[cam]);
      PV.urls[cam] = url;
    });
    try {
      const s = await api.get('/api/preview/stats');
      if (id !== PV.loop) return;
      if (!s.running) {
        PV.on = false;
        renderPreviewState();
        const log = (s.job && s.job.log) || [];
        const last = log.filter((l) => /error|no frames/i.test(l)).pop() || log[log.length - 1];
        if (s.job && s.job.name === 'preview' && s.job.state === 'failed' && !s.job.cancelled) toast('Preview stopped: ' + (last || 'failed'));
        return;
      }
      if (s.stats) renderPreviewStats(s.stats);
    } catch (e) { /* the status poll shows a lost connection */ }
    await sleep(Math.max(0, 66 - (performance.now() - t0)));   // up to 15 views per second
  }
}
function renderPreviewStats(st) {
  (st.cams || []).forEach((c, i) => {
    if (!c) { $('pvCap' + i).textContent = '· no frames yet'; return; }
    PV.best[i] = Math.max(PV.best[i], c.sharpness);
    $('pvCap' + i).textContent = '· sharpness ' + Math.round(c.sharpness) + ' (best ' + Math.round(PV.best[i]) + ') · mean ' +
      c.mean.toFixed(0) + ' · p99 ' + c.p99 + ' · full-scale px ' + c.clipped;
  });
  $('pvFps').textContent = 'capture ' + (st.capture_fps || 0).toFixed(0) + ' / ' + (st.capture_fps_cam1 || 0).toFixed(0) + ' fps · view ' + (st.view_fps || 0).toFixed(0) + ' fps';
  $('pvInfo').textContent = 'trigger ' + st.fps.toFixed(0) + ' fps · exposure ' + Math.round(st.exp_us) + ' µs · gain ' + st.gain.toFixed(1) +
    '× · pair Δt ' + (st.dt_us == null ? '–' : st.dt_us.toFixed(1) + ' µs') + (st.save_pending ? ' · saving…' : '');
  const files = (st.saved && st.saved.files) || [];
  const key = files.join(',');
  if (key && key !== PV.saved) {
    PV.saved = key;
    $('pvSaved').replaceChildren(el('span', { className: 'muted', textContent: 'Saved on the scanner:' }),
      ...files.map((n) => el('button', { className: 'btn', textContent: 'Download ' + n.replace(/^.*_(cam\d)\.png$/, '$1'),
        onclick: () => api.download('/api/preview/file?name=' + encodeURIComponent(n), n).catch((e) => toast(e.message)) })));
    $('pvSaved').hidden = false;
  }
}
function renderPreviewState() {
  const job = jobOf();
  const mine = job.name === 'preview' && job.state === 'running';
  if (mine && !PV.on && S.view === 'preview') pvRun();   // page reloaded while the preview job runs
  const busy = running() && !mine;
  $('pvToggle').textContent = PV.on ? 'Stop preview' : 'Start preview';
  $('pvToggle').className = 'btn ' + (PV.on ? 'danger' : 'primary');
  $('pvToggle').disabled = busy && !PV.on;
  $('pvSave').disabled = !PV.on;
}
document.addEventListener('visibilitychange', () => { if (document.hidden && PV.on) pvStop(); });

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

// ---------- network ----------
const LOCK_ICON = '<svg width="14" height="14" viewBox="0 0 24 24" aria-label="secured" role="img"><rect x="5" y="10" width="14" height="10" rx="2" fill="none" stroke="currentColor" stroke-width="2"/><path d="M8 10V7a4 4 0 0 1 8 0v3" fill="none" stroke="currentColor" stroke-width="2"/></svg>';
let netBusy = false;
function stateText(d, kind) {
  const st = (d && d.state) || '';
  if (st === 'connected') return 'Connected';
  if (st.startsWith('connecting')) return 'Connecting…';
  if (st === 'disconnected') return 'Not connected';
  if (st === 'unavailable') return kind === 'lan' ? 'Cable unplugged' : 'Off';
  if (st === 'unmanaged') return 'Not managed';
  return st || 'unknown';
}
function setNetBusy(b) {
  netBusy = b;
  for (const id of ['netRefresh', 'wifiScan', 'wifiCountrySet']) $(id).disabled = b;
  document.querySelectorAll('#wifiList button, #wifiSaved button').forEach((x) => { x.disabled = b; });
}
function renderNetwork(n) {
  S.net = n;
  const lan = n.lan;
  if (!lan) setKv($('lanInfo'), [['Status', 'No Ethernet port found']]);
  else setKv($('lanInfo'), [
    ['Status', stateText(lan, 'lan') + (n.via === 'lan' ? ' · this browser' : '')],
    ['Address', lan.ipv4.join(', ') || '–', true],
    ['Gateway', lan.gateway || '–', true],
    ['DNS', lan.dns.join(', ') || '–', true],
    ['MAC', lan.mac || '–', true],
  ]);
  const w = n.wifi;
  $('wifiCountryForm').hidden = !w;
  $('wifiScan').parentElement.hidden = !w || !w.country;
  if (!w) {
    setKv($('wifiInfo'), [['Status', 'No Wi-Fi device found']]);
    $('wifiList').replaceChildren();
    $('wifiSavedBox').hidden = true;
    return;
  }
  const status = !w.country ? 'Off · set the country first' : !w.radio ? 'Off' : stateText(w, 'wifi');
  setKv($('wifiInfo'), [
    ['Status', status + (n.via === 'wifi' ? ' · this browser' : '')],
    ['Network', w.ssid ? w.ssid + (w.signal != null ? ' · ' + w.signal + '%' : '') : '–'],
    ['Address', w.ipv4.join(', ') || '–', true],
    ['Country', w.country || 'not set', true],
    ['MAC', w.mac || '–', true],
  ]);
  if (document.activeElement !== $('wifiCountry')) $('wifiCountry').value = w.country || '';
  $('wifiSavedBox').hidden = !w.saved.length;
  $('wifiSaved').replaceChildren(...w.saved.map((name) => el('div', { className: 'row between gap8' },
    el('span', { className: 'ssid', textContent: name + (name === w.ssid ? ' (connected)' : '') }),
    el('button', { className: 'linkbtn bad', textContent: 'Forget', disabled: netBusy, onclick: () => forgetWifi(name) }))));
}
async function loadNetwork() {
  try { renderNetwork(await api.get('/api/network')); } catch (e) { toast(e.message); }
}
async function netAction(fn, busyText) {
  if (netBusy) return undefined;
  setNetBusy(true);
  if (busyText) $('wifiScanNote').textContent = busyText;
  try { return await act(fn); } finally {
    setNetBusy(false);
    $('wifiScanNote').textContent = '';
    loadNetwork();
  }
}
// Changing Wi-Fi while this page is reached over Wi-Fi may cut it off; ask first.
async function okToChangeWifi(what) {
  if (!S.net || S.net.via !== 'wifi') return true;
  return confirmBox({ title: what, text: 'This browser reaches the scanner over Wi-Fi. The page may lose its connection; it comes back by itself if the scanner gets a network. If not, use Ethernet or http://scanner3d.local after joining the same network.', ok: 'Continue', danger: true });
}
function askWifiPassword(ssid) {
  return new Promise((resolve) => {
    const d = $('wifiDialog');
    $('wifiTitle').textContent = 'Connect to ' + ssid;
    $('wifiPass').value = '';
    $('wifiPass').type = 'password';
    $('wifiShow').checked = false;
    $('wifiNote').hidden = true;
    d.addEventListener('close', () => resolve(d.returnValue === 'ok' ? $('wifiPass').value : null), { once: true });
    d.returnValue = 'cancel';
    d.showModal();
    $('wifiPass').focus();
  });
}
$('wifiShow').addEventListener('change', () => { $('wifiPass').type = $('wifiShow').checked ? 'text' : 'password'; });
$('wifiCancel').addEventListener('click', () => $('wifiDialog').close('cancel'));
async function connectWifi(net) {
  let password = '';
  if (net.secure) {
    password = await askWifiPassword(net.ssid);
    if (password === null) return;
  }
  if (!(await okToChangeWifi('Connect to ' + net.ssid + '?'))) return;
  const r = await netAction(() => api.post('/api/wifi/connect', { ssid: net.ssid, password }), 'Connecting to ' + net.ssid + '… (up to 40 s)');
  if (r) toast('Connected to ' + net.ssid, true);
}
async function forgetWifi(name) {
  const current = S.net && S.net.wifi && S.net.wifi.ssid === name;
  if (!(await confirmBox({ title: 'Forget ' + name + '?', text: 'The scanner deletes the saved password and stops joining this network.' + (current ? ' It is the network in use now.' : ''), ok: 'Forget', danger: true }))) return;
  if (current && !(await okToChangeWifi('Disconnect from ' + name + '?'))) return;
  if (await netAction(() => api.post('/api/wifi/forget', { name }))) toast('Forgot ' + name, true);
}
$('netRefresh').addEventListener('click', () => netAction(async () => true));
$('wifiCountryForm').addEventListener('submit', async (ev) => {
  ev.preventDefault();
  const code = $('wifiCountry').value.trim().toUpperCase();
  if (await netAction(() => api.post('/api/wifi/country', { code }))) toast('Wi-Fi country set to ' + code, true);
});
$('wifiScan').addEventListener('click', async () => {
  const r = await netAction(() => api.get('/api/wifi/scan'), 'Scanning…');
  if (!r) return;
  const nets = r.networks || [];
  $('wifiList').replaceChildren(...(nets.length ? nets.map((n) => {
    const b = el('button', { className: 'netrow' + (n.in_use ? ' cur' : ''), type: 'button', onclick: () => connectWifi(n) },
      el('span', { className: 'ssid', textContent: n.ssid }));
    if (n.in_use) b.append(el('span', { className: 'tag', textContent: 'Connected' }));
    if (n.secure) b.insertAdjacentHTML('beforeend', LOCK_ICON);
    b.append(el('span', { className: 'sig', textContent: n.signal + '%' }));
    return b;
  }) : [el('div', { className: 'muted small', textContent: 'No networks found.' })]));
});

// ---------- settings ----------
function loadSettingsView() { loadName(); loadStorage(); loadUpdate(); }
async function loadName() {
  try {
    const st = await api.get('/api/settings');
    setBrand(st.name);
    if (document.activeElement !== $('scannerName')) $('scannerName').value = st.name || '';
    $('scannerNameUrl').textContent = $('scannerName').value || 'name';
  } catch (e) { toast(e.message); }
}
$('scannerName').addEventListener('input', () => { $('scannerNameUrl').textContent = $('scannerName').value.toLowerCase() || 'name'; });
$('nameForm').addEventListener('submit', async (ev) => {
  ev.preventDefault();
  const name = $('scannerName').value.trim();
  if (!(await confirmBox({ title: 'Rename the scanner to ' + name.toLowerCase() + '?', text: 'The scanner will be at http://' + name.toLowerCase() + '.local/. Bookmarks to the old name stop working after the next restart.', ok: 'Rename' }))) return;
  const r = await act(() => api.post('/api/scanner/name', { name }));
  if (!r) return;
  toast('Renamed to ' + r.name, true);
  setBrand(r.name);
  if (!location.hostname.endsWith('.local')) { loadName(); return; }
  // Move to the new name once it answers (mDNS needs a moment after the avahi restart); give up after 20 s.
  const target = 'http://' + r.name + '.local' + (location.port ? ':' + location.port : '') + '/';
  $('scannerNameNote').textContent = 'Waiting for ' + target + ' …';
  for (let i = 0; i < 20; i++) {
    try { await fetch(target + 'index.html', { mode: 'no-cors', cache: 'no-store' }); location.href = target + location.hash; return; } catch (e) { /* not yet */ }
    await new Promise((res) => setTimeout(res, 1000));
  }
  $('scannerNameNote').textContent = 'The scanner is renamed, but ' + target + ' does not answer yet. Open it later, or use the IP address.';
});
async function loadStorage() {
  let st;
  try { st = await api.get('/api/storage'); } catch (e) { toast(e.message); return; }
  const used = st.total_bytes != null ? st.total_bytes - st.free_bytes : null;
  const pct = used != null && st.total_bytes ? Math.round(100 * used / st.total_bytes) : 0;
  $('storageBar').style.width = pct + '%';
  $('storageBar').className = 'bar-fill' + (pct < 85 ? ' ok' : '');
  $('storageBarBox').setAttribute('aria-label', 'Disk ' + pct + '% used');
  $('storageText').textContent = used != null ? fmtBytes(used) + ' used of ' + fmtBytes(st.total_bytes) + ' · ' + fmtBytes(st.free_bytes) + ' free' : 'Disk size unknown';
  const rows = st.projects.map((p) => el('div', { className: 'srow' },
    el('span', { className: 'ssid', textContent: p.name }),
    el('span', { className: 'muted small', textContent: (KIND[p.kind] || p.kind) + ' · ' + fmtBytes(p.bytes) }),
    el('button', { className: 'linkbtn bad', textContent: 'Delete', onclick: async () => {
      if (await confirmBox({ title: 'Delete ' + p.name + '?', text: 'The project and all its frames are removed from the scanner. This cannot be undone.', ok: 'Delete', danger: true })
        && await act(() => api.del('/api/projects/' + encodeURIComponent(p.name)))) loadStorage();
    } })));
  $('storageList').replaceChildren(...(rows.length ? rows : [el('div', { className: 'muted small', textContent: 'No projects yet.' })]));
}
$('storageRefresh').addEventListener('click', loadStorage);
function renderUpdate(u) {
  const last = u.last;
  const rows = [['Installed version', u.version, true]];
  if (last) rows.push(['Last update', (last.ok ? 'Installed ' + last.version : 'Failed') + (last.finished_at ? ' · ' + fmtDate(last.finished_at) : '')]);
  if (last && !last.ok && last.message) rows.push(['Reason', last.message]);
  setKv($('updInfo'), rows);
  $('updLogBox').hidden = !u.log;
  $('updLog').textContent = u.log || '';
  $('updPick').disabled = !!u.installing || S.updating;
  if (u.installing) $('updStatus').textContent = 'An update is installing…';
}
async function loadUpdate() {
  try { renderUpdate(await api.get('/api/update')); } catch (e) { toast(e.message); }
}
// Compares dotted versions numerically ("0.10.0" > "0.9.1"); only for the status text.
function cmpVer(a, b) {
  const x = String(a).split(/[.\-+~]/), y = String(b).split(/[.\-+~]/);
  for (let i = 0; i < Math.max(x.length, y.length); i++) {
    const p = parseInt(x[i] || '0', 10), q = parseInt(y[i] || '0', 10);
    if (p !== q) return p < q ? -1 : 1;
  }
  return 0;
}
$('updPick').addEventListener('click', () => { $('updFile').value = ''; $('updFile').click(); });
$('updFile').addEventListener('change', async () => {
  const f = $('updFile').files[0];
  if (!f) return;
  if (running()) { toast('Wait until the running job has finished'); return; }
  if (!(await confirmBox({ title: 'Install ' + f.name + '?', text: 'The scanner checks the file, installs the new app and restarts it. This page reconnects by itself. Your projects, calibration and settings are kept.', ok: 'Install' }))) return;
  S.updating = true;
  $('updPick').disabled = true;
  $('updStatus').textContent = 'Uploading and checking ' + f.name + '…';
  let r, before = null;
  try {
    const u0 = await api.get('/api/update');
    before = u0.last ? u0.last.finished_at : null;   // a new result.json is the end of this install (no clock compare)
    r = await api.postFile('/api/update', f);
  } catch (e) {
    S.updating = false; $('updPick').disabled = false;
    $('updStatus').textContent = '';
    toast(e.message);
    return;
  }
  const older = r.installed && r.version !== r.installed ? (cmpVer(r.version, r.installed) < 0 ? ' (older than ' + r.installed + ')' : '') : (r.version === r.installed ? ' (same version again)' : '');
  $('updStatus').textContent = 'Installing ' + r.version + older + '… The scanner restarts; this page reconnects.';
  const t0 = Date.now();
  const poll = async () => {
    let u = null;
    try { u = await api.get('/api/update'); } catch (e) { /* restarting */ }
    if (u && !u.installing && u.last && u.last.finished_at !== before) {
      S.updating = false;
      renderUpdate(u);
      if (u.last.ok) { $('updStatus').textContent = ''; toast('Updated to ' + (u.last.version || u.version), true); setTimeout(() => location.reload(), 1200); }
      else $('updStatus').textContent = 'Update failed: ' + (u.last.message || 'see the update log');
      return;
    }
    if (Date.now() - t0 > 180000) { S.updating = false; $('updStatus').textContent = 'No answer from the scanner after 3 minutes. Check the update log.'; loadUpdate(); return; }
    setTimeout(poll, 2000);
  };
  setTimeout(poll, 2000);
});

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
const r0Key = (c) => (c.report ? c.report.created : '') + '|' + (c.turntable ? c.turntable.date : '');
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
  stepBadge($('ttStep'), c.turntable_ok);
  const ttRun = busy && jobOf().name === 'calib-turntable';
  $('btnTurntable').disabled = !ttRun && (busy || !c.cameras_ok);
  $('btnTurntable').textContent = ttRun ? 'Stop' : 'Calibrate turntable';
  $('btnTurntable').className = 'btn big-btn' + (ttRun ? ' danger' : (c.cameras_ok && !c.turntable_ok ? ' ok' : ''));
  $('ttHint').textContent = 'Empty disc, laser off. ' + (S.status && S.status.motor ? 'Press the button: the motor turns the disc once (about 40 seconds).'
    : 'Press the button, then turn the disc once by hand, slowly (about 10° per second).') + ' Needs step 1. Measures every white dot of the disc and the axis.';
  const tt = c.turntable || {};
  $('ttText').textContent = c.turntable_ok ? num(tt.rms_px, 2) + ' px · ' + num(tt.tilt_std_deg, 2) + '° · ' + num(tt.shift_std_mm, 2) + ' mm' : '–';
  renderTurntableDetail();
  const covKey = poses + ':' + (r0Key(c));
  if (S.covKey !== covKey) { S.covKey = covKey; loadCoverage(); loadReport(); }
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
// Where the corners of the poses so far are in each camera's image (4 x 4 cells; every cell should hold some).
function drawCoverage(cam, d) {
  const cv = $('cov' + cam), g = cv.getContext('2d'), c = d.cams[cam];
  const W = cv.width, H = cv.height, sx = W / (d.w || 1456), sy = H / (d.h || 1088);
  g.clearRect(0, 0, W, H);
  for (let i = 0; i < 16; i++) {
    const x = (i % 4) * W / 4, y = Math.floor(i / 4) * H / 4;
    g.fillStyle = c.cells[i] > 0 ? 'rgba(62,207,142,0.16)' : 'rgba(240,195,90,0.10)';
    g.fillRect(x, y, W / 4, H / 4);
  }
  g.strokeStyle = '#343c48'; g.lineWidth = 1;
  for (let i = 1; i < 4; i++) { g.beginPath(); g.moveTo(i * W / 4, 0); g.lineTo(i * W / 4, H); g.moveTo(0, i * H / 4); g.lineTo(W, i * H / 4); g.stroke(); }
  g.fillStyle = '#7fb0ff';
  for (const p of c.pts) g.fillRect(p[0] * sx - 1, p[1] * sy - 1, 2, 2);
  g.fillStyle = '#f0c35a'; g.font = '11px sans-serif';
  for (let i = 0; i < 16; i++) if (!c.cells[i]) g.fillText('empty', (i % 4) * W / 4 + 6, Math.floor(i / 4) * H / 4 + 16);
}
async function loadCoverage() {
  let d;
  try { d = await api.get('/api/calib/coverage'); } catch (e) { return; }
  for (let i = 0; i < 2; i++) {
    drawCoverage(i, d);
    const cov = d.cams[i].coverage;
    const t = $('cov' + i + 'Text');
    t.textContent = Math.round(cov * 100) + '% (need ' + Math.round(d.min_coverage * 100) + '%)';
    t.style.color = cov >= d.min_coverage ? 'var(--okfg)' : 'var(--warn)';
  }
  const chips = $('poseChips');
  chips.replaceChildren(...d.poses.map((p, i) => {
    const low = (n) => n !== null && n < d.min_corners;
    const cls = 'c' + (p.n0 === null ? '' : (low(p.n0) || low(p.n1) ? ' bad' : ' good'));
    return el('span', { className: cls, title: p.name + ': cam0 ' + p.n0 + ' corners, cam1 ' + p.n1 + ' corners (a camera needs ' + d.min_corners + ')' },
              (i + 1) + ': ' + (p.n0 === null ? '?' : p.n0 + '/' + p.n1));
  }));
  const usable0 = d.poses.filter((p) => p.n0 !== null && p.n0 >= d.min_corners).length, usable1 = d.poses.filter((p) => p.n1 !== null && p.n1 >= d.min_corners).length;
  const empty = (i) => d.cams[i].cells.filter((v) => !v).length;
  const hints = [];
  if (d.poses.length) hints.push('Usable poses: cam0 ' + usable0 + ', cam1 ' + usable1 + ' (need ' + d.min_poses + ' each). Chips: corners cam0/cam1, red = too few to use.');
  if (d.poses.length && (empty(0) || empty(1))) hints.push('Empty cells: cam0 ' + empty(0) + ', cam1 ' + empty(1) + '. Put the board where the cells are empty (the turntable dots are in the lower part of the images).');
  $('covHint').textContent = hints.join(' ');
}
async function loadReport() {
  let r;
  try { r = await api.get('/api/calib/report'); } catch (e) { return; }
  const box = $('repBox');
  box.hidden = !r;
  if (!r) return;
  $('repSum').textContent = 'Last calibration report · ' + r.folder + (r.ok ? '' : ' · FAILED');
  const rows = r.views.map((v) => '<tr><td>' + v.name + '</td><td>' + v.corners0 + '</td><td>' + (v.err0 >= 0 ? v.err0.toFixed(3) : '–') + '</td><td>' + v.corners1 + '</td><td>' + (v.err1 >= 0 ? v.err1.toFixed(3) : '–') + '</td><td>' + (v.used_pair ? 'pair' : '') + '</td><td class="note">' + (v.note || '') + '</td></tr>').join('');
  const f = (x, d) => (typeof x === 'number' ? x.toFixed(d) : '–');
  const cams = r.cams.map((c, i) => 'cam' + i + ': f ' + f(c.fx, 0) + ' px, centre ' + f(c.cx, 0) + ',' + f(c.cy, 0) + ', distortion ' + c.dist.map((x) => f(x, 3)).join(' '));
  $('repBody').innerHTML =
    (r.error ? '<div class="warn-note">' + r.error + '</div>' : '') +
    '<div>Images ' + r.images + ' · used cam0 ' + r.used0 + ', cam1 ' + r.used1 + ', pairs ' + r.used_pairs + '</div>' +
    '<div>RMS ' + f(r.rms0, 3) + ' · ' + f(r.rms1, 3) + ' · stereo ' + f(r.rms_stereo, 3) + ' px · baseline ' + f(r.baseline_mm, 1) + ' mm · optical-axis angle ' + f(r.axis_angle_deg, 1) + '°</div>' +
    '<div>Coverage cam0 ' + Math.round(r.coverage0 * 100) + '% · cam1 ' + Math.round(r.coverage1 * 100) + '%</div>' +
    '<div class="muted">' + cams.join('<br>') + '</div>' +
    (r.warnings.length ? '<div class="warn-note">' + r.warnings.join('<br>') + '</div>' : '') +
    '<table class="rep-table"><tr><th>pose</th><th>c0</th><th>err0</th><th>c1</th><th>err1</th><th></th><th></th></tr>' + rows + '</table>';
}
function renderTurntableDetail() {
  const t = (S.calib && S.calib.turntable) || null;
  const box = $('ttDots'), det = $('ttDetail');
  if (!t) { det.textContent = ''; box.hidden = true; return; }
  const s = t.dot_sights || [];
  const f = (x, d) => (typeof x === 'number' ? x.toFixed(d) : '–');
  const mx = Math.max(1, ...s);
  const weak = s.filter((v) => v < 0.3 * mx).length;
  const lines = ['Frames ' + t.frames + ' over ' + f(t.turn_deg, 0) + '°, ring radius ' + f(t.ring_radius_mm, 2) + ' mm (CAD 87.5)'];
  if (t.rms_px > 0) lines.push('Dot error ' + f(t.rms_px, 2) + ' px');
  if (s.length) lines.push('Dot sightings (one bar per dot, yellow = seen rarely): ' + weak + ' of ' + s.length + ' dots weak. Weak dots mean part of the ring was hidden or out of view.');
  det.textContent = lines.join(' · ');
  box.hidden = !s.length;
  box.replaceChildren(...s.map((v, i) => el('i', { className: v < 0.3 * mx ? 'weak' : '', title: 'dot ' + i + ': ' + v + ' frames', style: 'height:' + Math.max(5, v / mx * 100) + '%' })));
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
for (const [id, path] of [['btnPose', '/api/calib/pose'], ['btnCalib', '/api/calib/run'], ['btnPlanePos', '/api/plane/position'], ['btnFit', '/api/plane/fit'], ['btnTurntable', '/api/turntable/calib']]) {
  // The turntable button reads Stop while its job runs.
  $(id).addEventListener('click', () => act(() => api.post(id === 'btnTurntable' && running() && jobOf().name === 'calib-turntable' ? '/api/job/cancel' : path)));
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
showView(['scan', 'library', 'network', 'settings', 'advanced', 'preview', 'about', 'calib'].includes(first) ? first : 'scan');
S.poller = api.startPolling(onStatus, onStatusError);
initViewer();
