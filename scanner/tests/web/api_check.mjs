// Run: node tests/web/api_check.mjs
// The status poll: a request that hangs is given up and asked again, so the scanner keeps hearing from the page.
import assert from 'node:assert/strict';
const realTimeout = AbortSignal.timeout.bind(AbortSignal), asked = [];
AbortSignal.timeout = (ms) => { asked.push(ms); return realTimeout(30); };   // the test does not wait 4 s
let calls = 0;
globalThis.fetch = (path, init) => {
  assert.equal(path, '/api/status');
  if (++calls === 1) return new Promise((_, no) => init.signal.addEventListener('abort', () => no(init.signal.reason)));   // never answers
  return Promise.resolve(new Response('{"owner": true}'));
};
const { startPolling } = await import('../../web/api.js');
let errors = 0;
const alive = setTimeout(() => {}, 3000);   // AbortSignal.timeout does not keep node running
const st = await new Promise((ok, no) => { setTimeout(() => no(new Error('the poll stopped')), 2500); startPolling(ok, () => errors++, 10); });
clearTimeout(alive);
assert.equal(st.owner, true);
assert.equal(errors, 1);
assert.ok(asked[0] >= 2000 && asked[0] <= 5000, 'well below the 10 s after which the scanner takes the page as gone');
console.log('api: ok');
process.exit(0);
