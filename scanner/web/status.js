// What the scan page says about the scanner's state (/api/status). Nothing here touches the page, so node can test it.

const reason = (log) => [...log].reverse().find((l) => /^scanner:/.test(l)) || log[log.length - 1] || '';   // `scanner off` logs after the error
const because = (log) => { const why = reason(log); return why ? ' · ' + why : ''; };

// A scan needs both calibrations, and the cameras where they were then.
export const calibrated = (calib) => !!(calib && calib.cameras && calib.turntable && !calib.cameras_moved);

// What to do when a camera was bumped ('' when none was). The scanner sees it with the white dots.
export function movedText(calib) {
  const m = calib && calib.cameras_moved;
  if (!m) return '';
  return 'A camera has moved since the calibration' + (typeof m.deg === 'number' ? ' (' + m.deg.toFixed(2) + '°)' : '') +
    '. Check its screws and cable, press Start over, take new pictures and calibrate the cameras, then the turntable';
}

// How a scan ended. The scan is in the scanner's memory only, until the next scan or power off: say so until it is saved.
export function outcome(job, saved) {
  const log = job.log || [], kept = saved ? 'saved on this computer' : 'not saved yet: press Save scan to keep it on this computer';
  // A tilt angle that was left out, or came out different.
  const notes = [...new Set(log.filter((l) => l.startsWith('scan: NOTE ')).map((l) => l.slice(11)))].join(' · ');
  const light = log.map((l) => /^scan: laser pictures: (exposure [\d.]+ ms, gain [\d.]+)/.exec(l)).find(Boolean);   // capture.auto_exposure
  if (job.state === 'done') return 'Done · ' + kept + (light ? ' · ' + light[1] : '') + (notes ? ' · ' + notes.replace(/(-?[\d.]+) deg/g, '$1°') : '');
  return (job.cancelled ? 'Stopped · ' + kept : 'Failed (exit code ' + job.exit_code + ')') + because(log);
}

// What the tilt box shows: what the user typed, else the settings' angles. Only level until the tilt is calibrated, and the
// settings' angles as soon as it is, also when the page was open all along.
export const tiltsShown = (can, scanDeg, typed) => !can ? '0' : typed != null ? typed : [0, ...scanDeg].join(', ');

// The tilt angles typed for a scan ('0, 20') -> { angles } or { error }. Level is always scanned: a 0 says nothing new.
export function parseTilts(text, min, max) {
  const words = text.replace(/°/g, ' ').split(/[\s,;]+/).filter(Boolean), all = words.map(Number);
  if (all.some((a) => !Number.isFinite(a))) return { error: 'The tilt angles must be numbers, for example 0, 20' };
  const angles = [...new Set(all.filter((a) => a !== 0))];
  if (angles.some((a) => a < min || a > max)) return { error: 'The tilt angles must be from ' + min + '° to ' + max + '°' };
  if (angles.some((a) => Math.abs(a) < 5)) return { error: 'A tilt angle must be at least 5°' };
  if (angles.length > 4) return { error: 'At most 4 tilt angles besides level' };
  return { angles };
}

// Seconds a job has been running, between the scanner's answers too. Counts from the scanner's own elapsed_s, so the two
// clocks need not agree; of all answers the one that came quickest says best when the job started.
export function jobClock() {
  let id = null, start = 0;
  return {
    set(job, nowMs) {
      const s = nowMs - (job.elapsed_s || 0) * 1000;
      start = job.started_at === id ? Math.min(start, s) : s;
      id = job.started_at;
    },
    now: (nowMs) => (nowMs - start) / 1000,
  };
}

// '3:42 · about 6 min left' while a scan runs, else ''. The time left goes by the stations done so far, from two on.
export function scanTime(job, seconds) {
  if (job.name !== 'scan' || job.state !== 'running') return '';
  const s = Math.max(0, Math.floor(seconds)), h = Math.floor(s / 3600), two = (v) => String(v).padStart(2, '0');
  const text = (h ? h + ':' + two(Math.floor(s / 60) % 60) : Math.floor(s / 60)) + ':' + two(s % 60);
  const [k, n] = (job.station || '').split('/').map(Number);
  if (!(k >= 3 && n >= k)) return text;
  const each = job.station_s / (k - 1), left = each * (n - k) + Math.max(0, each - (seconds - job.station_s));
  return text + ' · ' + (left < 60 ? 'less than 1' : 'about ' + Math.round(left / 60)) + ' min left';
}

// The line under the Scan button. saved: the scan on the scanner has been saved with Save scan.
export function scanText(st, saved) {
  const { job } = st, log = job.log || [], last = log[log.length - 1] || 'starting…', run = job.state === 'running';
  const ended = job.cancelled ? ' stopped' : ' failed';
  if (job.name === 'home') {
    return (st.last_scan ? outcome(st.last_scan, saved) + ' · ' : '') +
      (run ? 'moving home…' : job.state === 'done' ? 'at home' : 'home' + ended + because(log));
  }
  if (job.name === 'pose' && job.state !== 'done') return run ? 'Turning the disc…' : 'Turn' + ended + because(log);
  if (job.name === 'tilt' && job.state !== 'done') return run ? 'Tilting…' : 'Tilt' + ended + because(log);
  if (job.name === 'scan' && run) {
    // The full scan alternates pose, scan and move (and tilts between turns): the last line with one of their prefixes says which is running.
    const phase = [...log].reverse().find((l) => /^(pose|scan|move|tilt):/.test(l)) || '';
    const station = job.station || log.map((l) => (l.match(/^station: (\d+\/\d+)/) || [])[1]).filter(Boolean).pop(), at = station ? ' · station ' + station : '';
    if (phase.startsWith('move:')) return 'Turning' + at;
    if (phase.startsWith('tilt:')) return 'Tilting' + at;
    return (phase.startsWith('scan:') ? 'Scanning · laser on' : 'Measuring the pose · laser off') + at + ' · ' + last;
  }
  if (job.name === 'scan') return outcome(job, saved);
  if (run) return 'Scanner is busy: ' + job.name;
  if (movedText(st.calib)) return 'A camera has moved: calibrate again';
  return calibrated(st.calib) ? 'Ready' : st.calib && st.calib.cameras ? 'Calibrate the turntable first' : 'Calibrate the cameras first';
}
