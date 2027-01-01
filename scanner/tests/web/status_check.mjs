// Run: node tests/web/status_check.mjs
import assert from 'node:assert/strict';
import { scanText, parseTilts, tiltsShown, scanTime, jobClock, outcome, calibrated, notCalibrated, cameraText, turntableText } from '../../web/status.js';

const job = (name, state, log = [], more = {}) => ({ name, state, log, exit_code: state === 'done' ? 0 : 1, cancelled: false, ...more });
const st = (j, more = {}) => ({ job: j, calib: { cameras: true, turntable: true, camera_check: { ok: true } }, ...more });

// a scan stays in the scanner's memory only until it is saved: the text says so, and stops saying so once it is saved
const done = job('scan', 'done', ['scan: 5 points']);
assert.match(scanText(st(done), false), /^Done · .*Save scan/);
assert.equal(scanText(st(done), true), 'Done · saved on this computer');
assert.match(outcome(job('scan', 'failed', [], { cancelled: true }), false), /^Stopped · .*Save scan/);

// the point limit ended it: the reason is there, and that the points so far can be kept
const full = scanText(st(job('scan', 'failed', ['station: 9/15', 'scanner: scan: the limit of 16000000 points is reached: the scan ends here', 'all off'])), false);
assert.match(full, /^Failed .*limit of 16000000 points/);

// while it runs
assert.match(scanText(st(job('scan', 'running', ['station: 3/15', 'scan: 100 points'])), false), /laser on · station 3\/15/);
assert.match(scanText(st(job('scan', 'running', ['station: 3/15', 'pose: 5 frames'])), false), /laser off · station 3\/15/);
assert.equal(scanText(st(job('scan', 'running', ['station: 3/15', 'move: 24'])), false), 'Turning · station 3/15');
assert.match(scanText(st(job('home', 'running'), { last_scan: done }), true), /^Done · saved on this computer · moving home/);

// the station line may have left the log: the server remembers it
assert.match(scanText(st(job('scan', 'running', ['scan: 100 points'], { station: '3/15' })), false), /laser on · station 3\/15/);

// the timer: time so far, and from station 3 on about how long it will still take
const at = (station, station_s) => job('scan', 'running', [], { station, station_s });
assert.equal(scanTime(at('', 0), 4.9), '0:04');
assert.equal(scanTime(at('2/15', 40), 62), '1:02');
assert.equal(scanTime(at('6/15', 200), 222), '3:42 · about 6 min left');   // 40 s a station, 10 to go, 22 s of them gone
assert.equal(scanTime(at('6/15', 200), 260), '4:20 · about 6 min left');   // a slow station: never less than the stations after it
assert.equal(scanTime(at('15/15', 560), 590), '9:50 · less than 1 min left');
assert.equal(scanTime(at('3/90', 80), 3723), '1:02:03 · about 58 min left');
assert.equal(scanTime(job('scan', 'done'), 560), '');
assert.equal(scanTime(job('pose', 'running'), 5), '');

// the clock runs on between two answers of the scanner, does not jump back when an answer was slow, and starts anew with a new job
const clock = jobClock(), run = (started_at, elapsed_s) => ({ ...job('scan', 'running'), started_at, elapsed_s });
clock.set(run('a', 10), 1000);
assert.equal(clock.now(3000), 12);
clock.set(run('a', 12), 3700);
assert.equal(clock.now(4000), 13);
clock.set(run('a', 100), 5000);   // the computer slept
assert.equal(clock.now(5000), 100);
clock.set(run('b', 1), 6000);
assert.equal(clock.now(7000), 2);

// what a scan needs is the cameras and the turntable
assert.equal(scanText(st(job(null, 'idle')), false), 'Ready');
assert.equal(calibrated({ cameras: true, turntable: true, camera_check: { ok: true } }), true);
assert.equal(calibrated({ cameras: true, turntable: false, plane: true }), false);
assert.equal(calibrated(null), false);
// What the checks say: the calibration on its own board pictures, and the dots about the cameras and the turntable.
const camOk = { ok: true, pictures: 30, size_pct: -0.009, lines_px: 0.087, size_then_pct: -0.009, lines_then_px: 0.087 }, camBad = { ...camOk, ok: false, size_pct: 0.172, lines_px: 0.177 };
const both = { cameras: true, turntable: true, camera_check: camOk }, idle = (calib) => scanText({ job: job(null, 'idle'), calib }, false);
const ttOk = { ok: true, lean_deg: 0.2, center_mm: 0.1, height_mm: -0.2, rms_px: 0.3, cam_turn_deg: 0.015, date: '2027-01-01T11:00:00+0000' }, ttBad = { ...ttOk, ok: false, lean_deg: 1.8, height_mm: -3.49 };
assert.deepEqual(notCalibrated(both), []);
assert.deepEqual(notCalibrated(null), []);
assert.equal(calibrated({ ...both, turntable_check: ttOk, cameras_moved: null }), true);
assert.equal(calibrated({ ...both, camera_check: camBad }), false);
assert.equal(calibrated({ ...both, camera_check: null }), false);   // from before the check
assert.equal(calibrated({ ...both, turntable_check: ttBad }), false);
assert.match(notCalibrated({ ...both, camera_check: camBad })[0], /^Camera calibration has changed: .* sizes \+0\.17% and 0\.18 px .*at the calibration -0\.01% and 0\.09 px.*Start over/);
assert.match(notCalibrated({ ...both, camera_check: null })[0], /older version and cannot be checked/);
assert.match(notCalibrated({ ...both, turntable_check: ttBad })[0], /^Turntable not calibrated: the disc leans 1\.8° and sits -3\.5 mm in height/);
assert.equal(notCalibrated({ ...both, camera_check: camBad, turntable_check: ttBad, cameras_moved: { deg: 0.1 } }).length, 3);
const bumped = { ...both, cameras_moved: { deg: 0.1 } };   // old pictures still fit: only the dots see it
assert.equal(calibrated(bumped), false);
assert.match(notCalibrated(bumped)[0], /^A camera has moved since the calibration \(0\.10° by the white dots\)\. Press Start over/);
assert.match(notCalibrated({ ...both, cameras_moved: { deg: null } })[0], /since the calibration\. Press/);
assert.equal(idle(bumped), 'A camera has moved: calibrate again');
assert.equal(idle({ ...both, camera_check: camBad }), 'Cameras not calibrated');
assert.equal(idle({ ...both, turntable_check: ttBad }), 'Turntable not calibrated');
assert.equal(idle({ ...both, turntable_check: ttOk }), 'Ready');
assert.match(cameraText({ ...both, turntable_check: ttOk }), /^unchanged on its own 30 pictures: sizes -0\.01%, 0\.09 px between the cameras · not moved \(0\.01° by the dots, .*2027|^unchanged.*not moved \(0\.02°/);
assert.match(cameraText(both), /movement not checked yet$/);
assert.match(cameraText(bumped), /a camera has moved by 0\.10°$/);
assert.equal(turntableText(null), 'Not checked since the calibration');
assert.match(turntableText(ttBad), /^Not calibrated · lean 1\.80°, center \+0\.1 mm, height -3\.5 mm, dots 0\.30 px/);
assert.equal(scanText({ job: job(null, 'idle'), calib: { cameras: true, turntable: false } }, false), 'Calibrate the turntable first');
assert.equal(scanText({ job: job(null, 'idle'), calib: { cameras: false, turntable: false } }, false), 'Calibrate the cameras first');
// the tilt angles typed for a scan; 0 is always scanned, so it may be there or not
// The page was open before the calibration: the settings' angles appear once the tilt is calibrated.
assert.equal(tiltsShown(false, [15, -15], null), '0');
assert.equal(tiltsShown(true, [15, -15], null), '0, 15, -15');
assert.equal(tiltsShown(true, [15, -15], '0'), '0');     // typed: level only
assert.equal(tiltsShown(true, [15, -15], ''), '');       // cleared while typing
assert.deepEqual(parseTilts('0, 20', -30, 30), { angles: [20] });
assert.deepEqual(parseTilts(' -15 ; 0 15°', -30, 30), { angles: [-15, 15] });
assert.deepEqual(parseTilts('', -30, 30), { angles: [] });
assert.deepEqual(parseTilts('20, 20', -30, 30), { angles: [20] });
assert.match(parseTilts('40', -30, 30).error, /-30.*30/);
assert.match(parseTilts('2', -30, 30).error, /5/);
assert.match(parseTilts('a', -30, 30).error, /number/);
assert.match(parseTilts('5 6 7 8 9', -30, 30).error, /4/);

// an angle that was left out is told with the result
assert.match(outcome(job('scan', 'done', ['scan: laser pictures: exposure 11.5 ms, gain 4.0, chosen by the scanner']), true), /^Done · saved .* · exposure 11.5 ms, gain 4.0$/);
const left = job('scan', 'done', ['scan: 9 points', 'scan: NOTE 25 deg left out: the dots are not visible there', 'scan: NOTE 25 deg left out: the dots are not visible there', 'scan: NOTE 28 deg scanned at 26.5 deg: the arm came no closer']);
assert.equal(scanText(st(left), true), 'Done · saved on this computer · 25° left out: the dots are not visible there · 28° scanned at 26.5°: the arm came no closer');
console.log('status ok');
