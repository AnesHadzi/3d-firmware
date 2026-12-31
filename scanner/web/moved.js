// Did the object move on the disc during the scan? ICP (align.js, or src/mesh/align.cpp on the scanner) says how each station has to be
// moved to fit the others; the first turn of the disc is what the rest is compared with.
// Nothing here touches the page, so node can test it.
import { apply, between, compose, invert, rotExp, rotLog } from './align.js';

const TURN_DEG = 3;      // a tilt that differs more than this starts a new turn of the disc
const RUN = 3;           // stations in a row that must agree: one alone is not reliable
export const MOVED_DEG = 0.4, MOVED_MM = 0.5;   // eight saved scans: up to 0.17 deg and 0.36 mm when nothing moved, 1.24 deg when a ring slid
export const MIN_GRIP = 0.12;   // align.js gripOf: 0.18 to 0.29 for the saved scans, 0.01 for a cylinder or the top of a plate
const median = (v) => { const s = [...v].sort((a, b) => a - b), n = s.length; return n % 2 ? s[(n - 1) / 2] : (s[n / 2 - 1] + s[n / 2]) / 2; };
const middle = (list) => list[0].map((_, a) => median(list.map((v) => v[a])));

// The runs of stations with the same tilt: [first, end).
export function turnsOf(stations) {
  const out = [];
  stations.forEach((s, k) => {
    const f = out.length && stations[out[out.length - 1][0]];
    if (f && Math.hypot(s.tilt_x_deg - f.tilt_x_deg, s.tilt_y_deg - f.tilt_y_deg) <= TURN_DEG) out[out.length - 1][1] = k + 1;
    else out.push([k, k + 1]);
  });
  return out;
}

// Fitting the stations to each other says nothing about where all of them are together: they can tip or drift as one, and the disc cut
// would then be crooked. So the first turn stays, on average, where it was. mid: the middle of the object.
export function anchored(moves, stations, mid) {
  if (!moves.length) return moves;
  const [a, b] = turnsOf(stations)[0], w = [0, 0, 0], to = [0, 0, 0];
  for (let k = a; k < b; k++) {
    const r = rotLog(between(moves[a], moves[k]).R), q = apply(moves[k], mid);
    for (let i = 0; i < 3; i++) { w[i] += r[i] / (b - a); to[i] += q[i] / (b - a); }
  }
  const mean = compose(moves[a], { R: rotExp(w), t: [0, 0, 0] }), at = apply({ R: mean.R, t: [0, 0, 0] }, mid);
  const back = invert({ R: mean.R, t: to.map((v, i) => v - at[i]) });
  return moves.map((T) => compose(back, T));
}

// moves: the stations' corrections {R, t}, anchored -> { deg, mm: the largest turn about the disc's axis and slide across it of RUN
// stations in a row against the first turn, from: the first station (0-based) of the first run that moved, or -1, clear: the shape can
// show a movement }. A station that is tipped is not counted: that is how an unsure pose looks, not an object that slides.
export function movement(moves, stations, mid, grip) {
  const turns = turnsOf(stations), out = { deg: 0, mm: 0, from: -1, clear: grip >= MIN_GRIP };
  if (moves.length < 2) return out;
  const parts = moves.map((T) => { const q = apply(T, mid); return [rotLog(T.R)[2] * 180 / Math.PI, q[0] - mid[0], q[1] - mid[1]]; });
  const zero = middle(parts.slice(...turns[0]));
  for (const [a, b] of turns) {
    for (let k = a; k + RUN <= b; k++) {
      const v = middle(parts.slice(k, k + RUN)).map((x, i) => x - zero[i]), deg = Math.abs(v[0]), mm = Math.hypot(v[1], v[2]);
      if (out.from < 0 && (deg > MOVED_DEG || mm > MOVED_MM)) {   // the first of the run that is off itself
        out.from = k;
        while (out.from < k + RUN - 1 && Math.abs(parts[out.from][0] - zero[0]) <= MOVED_DEG && Math.hypot(parts[out.from][1] - zero[1], parts[out.from][2] - zero[2]) <= MOVED_MM) out.from++;
      }
      out.deg = Math.max(out.deg, deg); out.mm = Math.max(out.mm, mm);
    }
  }
  return out;
}

// What the page says about it; '' = nothing to say. tilted: the scan has turns with a tilt, where a movement is likely.
export function movedText({ deg, mm, from, clear }, tilted) {
  if (!clear) return tilted ? 'The object is round or flat: its shape cannot show whether it moved on the disc.' : '';
  if (from < 0) return '';
  return `The object moved on the disc by about ${deg.toFixed(1)}° and ${mm.toFixed(1)} mm, seen from position ${from + 1} on. ICP has corrected it as well as the shape allows; for the best result fix the object to the disc and scan again.`;
}
