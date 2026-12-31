// Thin fetch wrapper for the scanner HTTP API plus the 1 s status poll.

function makeClientId() {
  const fresh = () => (crypto.randomUUID ? crypto.randomUUID()
    : Math.random().toString(36).slice(2) + Date.now().toString(36));
  try {
    let id = sessionStorage.getItem('clientId');
    if (!id) { id = fresh(); sessionStorage.setItem('clientId', id); }
    return id;
  } catch (e) {
    return fresh();
  }
}

const clientId = makeClientId();

class ApiError extends Error {
  constructor(message, status) { super(message); this.status = status; }
}

async function send(method, path, body, timeoutMs = 0) {   // timeoutMs 0: waits as long as the browser does
  const headers = { 'X-Client-Id': clientId };
  const init = { method, headers };
  if (timeoutMs) init.signal = AbortSignal.timeout(timeoutMs);
  if (body !== undefined) {
    headers['Content-Type'] = 'application/json';
    init.body = JSON.stringify(body);
  }
  let res;
  try {
    res = await fetch(path, init);
  } catch (e) {
    throw new ApiError('Cannot reach the scanner', 0);
  }
  if (!res.ok) {
    let msg = res.status + ' ' + res.statusText;
    try { const j = await res.json(); if (j && j.error) msg = j.error; } catch (e) { /* not JSON */ }
    throw new ApiError(msg, res.status);
  }
  return res;
}

export const get = async (path) => (await send('GET', path)).json();
export const post = async (path, body) => {
  const res = await send('POST', path, body === undefined ? {} : body);
  const text = await res.text();
  return text ? JSON.parse(text) : null;
};
// Raw file upload (update files); returns the parsed JSON answer.
export async function postFile(path, file) {
  let res;
  try {
    res = await fetch(path, { method: 'POST', headers: { 'X-Client-Id': clientId, 'Content-Type': 'application/octet-stream' }, body: file });
  } catch (e) {
    throw new ApiError('Cannot reach the scanner', 0);
  }
  let j = null;
  try { j = await res.json(); } catch (e) { /* not JSON */ }
  if (!res.ok) throw new ApiError((j && j.error) || res.status + ' ' + res.statusText, res.status);
  return j;
}
// A small JSON question with a file as the answer.
export const postBuffer = async (path, body) => (await send('POST', path, body)).arrayBuffer();
export const del = async (path) => { await send('DELETE', path); };
export const getText = async (path) => (await send('GET', path)).text();
// A response whose body is read as it arrives (the live scan records).
export const stream = (path) => send('GET', path);
export const getBuffer = async (path) => (await send('GET', path)).arrayBuffer();

// Downloads need the X-Client-Id header, so fetch the file and save the blob.
export async function download(path, filename) {
  saveBlob(await (await send('GET', path)).blob(), filename);
}
// Saves a blob as a file on the user's computer.
export function saveBlob(blob, filename) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

// Polls /api/status once per second (next poll starts after the previous one ends). A request that hangs is given up after
// STATUS_TIMEOUT_MS and asked again: the scanner takes a page it does not hear from for 10 s as gone.
const STATUS_TIMEOUT_MS = 4000;
export function startPolling(onStatus, onError, intervalMs = 1000) {
  let timer = null;
  let latest = 0;   // newest request started
  let applied = 0;  // newest response handed to onStatus
  async function tick() {
    const seq = ++latest;
    try {
      const st = await (await send('GET', '/api/status', undefined, STATUS_TIMEOUT_MS)).json();
      if (seq > applied) { applied = seq; onStatus(st); } // drop out-of-order responses
    } catch (e) { if (seq > applied) onError(e); }
    if (seq === latest) { clearTimeout(timer); timer = setTimeout(tick, intervalMs); }
  }
  tick();
  return { pollNow: tick };
}
