// Run: node tests/web/status_check.mjs
import assert from 'node:assert/strict';
import { scanText, scanTime, jobClock, outcome, calibrated } from '../../web/status.js';

const job = (name, state, log = [], more = {}) => ({ name, state, log, exit_code: state === 'done' ? 0 : 1, cancelled: false, ...more });
const st = (j, more = {}) => ({ job: j, calib: { cameras: true, turntable: true }, ...more });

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
assert.equal(calibrated({ cameras: true, turntable: true, plane: false }), true);
assert.equal(calibrated({ cameras: true, turntable: false, plane: true }), false);
assert.equal(calibrated(null), false);
assert.equal(scanText({ job: job(null, 'idle'), calib: { cameras: true, turntable: false } }, false), 'Calibrate the turntable first');
assert.equal(scanText({ job: job(null, 'idle'), calib: { cameras: false, turntable: false } }, false), 'Calibrate the cameras first');
console.log('status ok');
