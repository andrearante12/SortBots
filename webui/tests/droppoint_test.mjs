#!/usr/bin/env node
/**
 * Headless test for the 3D view's Drop point mode (webui/operator_droppoint.js + operator_cloud.js).
 *
 *     node webui/tests/droppoint_test.mjs [--screenshot DIR] [--port N]
 *
 * Its own file, like splat_test.mjs, and for the same reason: deterministic, no fixture, ROS,
 * GPU or splat worker. A FAKE worker in this process serves a synthetic drop model (a floor
 * and one table, the exact drop.json + drop.bin layout splat/dropmodel.py writes):
 *   1. pure node: parseModel decodes the 10-byte voxels, surfaceGeometry makes 2 triangles a cell;
 *   2. headless Chrome on SwiftShader over the real serve.py: ?recon=drop opens the 3D tab in
 *      Drop point mode, the model loads and draws, the camera is held to it (zoom-out limit,
 *      orbit point kept over the floor plan), a REAL click on the table (projected to the
 *      screen, pointer events on the canvas) opens the confirm, no robot selected means no
 *      Drop, a selected robot gets {drop: {x, y, cls, z, surface}} on its dispatch_task, a
 *      click off every surface does nothing, waypoints show with their heading and place, a
 *      drag on the floor in the waypoint tool adds one with a nearby surface to place on (saved
 *      through the real serve.py), a click on one opens it, Build posts kind "drop" and the
 *      finished model loads by itself, and leaving the mode puts the orbit limits and the
 *      live cloud back.
 * Zero npm dependencies, like the other webui tests: node's WebSocket/fetch drive CDP.
 */
import { spawn } from 'node:child_process';
import http from 'node:http';
import vm from 'node:vm';
import { setTimeout as sleep } from 'node:timers/promises';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const WEBUI_DIR = path.dirname(HERE);
const REPO_ROOT = path.dirname(WEBUI_DIR);

const args = process.argv.slice(2);
const argVal = (name, dflt) => { const i = args.indexOf(name); return i >= 0 && args[i + 1] ? args[i + 1] : dflt; };
const HTTP_PORT = Number(argVal('--port', '8253'));
const WORKER_PORT = HTTP_PORT + 1;
const CDP_PORT = Number(argVal('--cdp-port', '9253'));
const SCREENSHOT_DIR = args.includes('--screenshot')
  ? path.resolve(argVal('--screenshot', path.join(os.tmpdir(), 'sortbots-drop-shots'))) : null;

const results = [];
const check = (name, pass, detail = '') => {
  results.push({ name, pass: !!pass });
  console.log(`${pass ? 'PASS' : 'FAIL'}  ${name}${detail ? `  (${detail})` : ''}`);
};

// ---------------------------------------------------------------- fixture

const MAP = 'seeded_warehouse';
const V = 0.05;
// A 3 x 2 m floor (layer 0) and a table: four legs and a top at layer 14, cells 20..39 x 10..25.
function makeModel() {
  const vox = [];
  for (let i = 0; i < 60; i++) for (let j = 0; j < 40; j++) vox.push([i, j, 0, 90, 90, 95]);
  for (const [li, lj] of [[20, 10], [39, 10], [20, 25], [39, 25]]) for (let k = 1; k < 14; k++) vox.push([li, lj, k, 120, 80, 40]);
  const cells = [];
  for (let i = 20; i < 40; i++) for (let j = 10; j < 26; j++) { vox.push([i, j, 14, 150, 110, 70]); cells.push([i, j]); }
  const buf = Buffer.alloc(vox.length * 10);
  vox.forEach(([i, j, k, r, g, b], n) => {
    const o = n * 10;
    buf.writeInt16LE(i, o); buf.writeInt16LE(j, o + 2); buf.writeInt16LE(k, o + 4);
    buf[o + 6] = r; buf[o + 7] = g; buf[o + 8] = b;
  });
  const meta = {
    schema: 1, frame: 'map', map: MAP, voxel: V, count: vox.length, floor_z: V,
    bounds: { min: [0, 0, 0], max: [3, 2, 0.75] }, keyframes: 12,
    params: { min_height: 0.15, max_height: 1.6 },
    surfaces: [{ id: 0, z: 0.75, height: 0.7, area_m2: cells.length * V * V, center: [1.5, 0.9],
                 bbox: [1.0, 0.5, 2.0, 1.3], cells }],
  };
  return { meta, bin: buf };
}
const MODEL = makeModel();

const tmpDirs = [];
const tmpDir = (prefix) => { const d = fs.mkdtempSync(path.join(os.tmpdir(), prefix)); tmpDirs.push(d); return d; };

// One waypoint beside the table, facing +y, placing on it.
const SEED_WP = { name: 'A', x: 1.5, y: 0.2, yaw: 1.571, place: { x: 1.525, y: 0.525, z: 0.75, cls: 'table', height: 0.7 } };
function seedWaypoints() {
  const f = path.join(tmpDir('sortbots-wps-'), 'nav_waypoints.json');
  fs.writeFileSync(f, JSON.stringify({ sim: [SEED_WP] }));
  return f;
}

function seedMapLibrary() {
  const dir = tmpDir('sortbots-maps-');
  const entry = path.join(dir, MAP);
  fs.mkdirSync(entry);
  fs.writeFileSync(path.join(entry, 'map.db'), Buffer.concat([Buffer.from('SQLite format 3\0'), Buffer.alloc(4080)]));
  fs.writeFileSync(path.join(entry, 'map.json'), JSON.stringify({
    schema: 1, name: MAP, title: 'Seeded warehouse', description: '',
    created: '2026-10-10T00:00:00Z', updated: '2026-10-10T00:00:00Z', scene: 'nvidia',
    robot_ids: ['robot_0'], primary_robot_id: 'robot_0', source: {}, grid: null,
    coverage: null, dbs: { robot_0: { file: 'map.db', bytes: 4096, state: 'complete' } },
    db_state: 'complete', versions: {},
  }));
  return dir;
}

// ---------------------------------------------------------------- 1. pure node

function pureChecks() {
  const win = {};
  const ctx = vm.createContext({ window: win, location: { search: '' }, URL, URLSearchParams, console, DataView, Float32Array });
  vm.runInContext(fs.readFileSync(path.join(WEBUI_DIR, 'operator_droppoint.js'), 'utf8'), ctx);
  const mod = win.sortbotsDrop;
  check('operator_droppoint.js exposes createPanel, parseModel, surfaceGeometry',
        mod && typeof mod.createPanel === 'function' && typeof mod.parseModel === 'function' && typeof mod.surfaceGeometry === 'function');
  const ab = MODEL.bin.buffer.slice(MODEL.bin.byteOffset, MODEL.bin.byteOffset + MODEL.bin.byteLength);
  const m = mod.parseModel(MODEL.meta, ab);
  check('parseModel: one voxel per 10 bytes', m.count === MODEL.meta.count, m.count);
  const last = m.count - 1;
  check('parseModel: a voxel is its cube centre, origin + (i + 0.5) * voxel',
        Math.abs(m.positions[last * 3] - 39.5 * V) < 1e-6 && Math.abs(m.positions[last * 3 + 2] - 14.5 * V) < 1e-6,
        `${m.positions[last * 3]}, ${m.positions[last * 3 + 2]}`);
  check('parseModel: colours come back 0..1, a little darker than life',
        Math.abs(m.colors[last * 3] - (150 / 255) * 0.8) < 1e-6);
  let threw = false;
  try { mod.parseModel({ ...MODEL.meta, count: MODEL.meta.count + 1 }, ab); } catch (e) { threw = true; }
  check('parseModel: a .bin that disagrees with drop.json is refused', threw);
  const tri = mod.surfaceGeometry(MODEL.meta.surfaces[0], V);
  const near = mod.nearbySurfaces(MODEL.meta.surfaces, V, 1.5, 0.2);
  check('nearbySurfaces: the table beside a waypoint, at its nearest cell',
        near.length === 1 && Math.abs(near[0].dist - Math.hypot(0.025, 0.325)) < 1e-6 && Math.abs(near[0].y - 0.525) < 1e-6, JSON.stringify(near.map((n) => [n.dist, n.x, n.y])));
  check('nearbySurfaces: nothing past maxDist', mod.nearbySurfaces(MODEL.meta.surfaces, V, 0.1, 1.9, 0.5).length === 0);
  check('surfaceGeometry: two triangles per cell, just over the top',
        tri.length === MODEL.meta.surfaces[0].cells.length * 18 && Math.abs(tri[2] - 0.76) < 1e-6, `${tri.length} floats, z ${tri[2]}`);
  // The baked robot (scripts/bake_robot_model.py), as committed.
  const rb = fs.readFileSync(path.join(WEBUI_DIR, 'vendor', 'xlerobot.bin'));
  const robot = mod.parseRobot(rb.buffer.slice(rb.byteOffset, rb.byteOffset + rb.byteLength));
  let zmin = Infinity, zmax = -Infinity, imax = 0;
  for (let i = 2; i < robot.positions.length; i += 3) { zmin = Math.min(zmin, robot.positions[i]); zmax = Math.max(zmax, robot.positions[i]); }
  for (const k of robot.index) imax = Math.max(imax, k);
  check('parseRobot: the baked XLeRobot stands on the floor, about 1.2 m tall, indices in range',
        Math.abs(zmin) < 0.01 && zmax > 1.0 && zmax < 1.5 && imax < robot.count && robot.triangles > 1000, JSON.stringify({ zmin, zmax, imax, n: robot.count }));
  threw = false;
  try { mod.parseRobot(rb.buffer.slice(rb.byteOffset, rb.byteOffset + rb.byteLength - 4)); } catch (e) { threw = true; }
  check('parseRobot: a truncated file is refused', threw);
}

// ---------------------------------------------------------------- fake worker

// A few gaussians over the table, in the .splat layout (32 bytes each): the picture behind the model.
function makeSplat(n) {
  const buf = Buffer.alloc(32 * n);
  for (let i = 0; i < n; i++) {
    const o = 32 * i;
    buf.writeFloatLE(1.2 + 0.6 * ((i * 7) % n) / n, o); buf.writeFloatLE(0.6 + 0.6 * ((i * 3) % n) / n, o + 4); buf.writeFloatLE(0.76, o + 8);
    for (let k = 0; k < 3; k++) buf.writeFloatLE(0.05, o + 12 + 4 * k);
    buf.set([200, 60, 60, 255, 255, 128, 128, 128], o + 24);
  }
  return buf;
}
const SPLAT = makeSplat(400);
const worker = { posts: [], jobs: [], polls: 0, dropRequests: [], splats: [], splatRequests: [],
  drops: [{ map: MAP, job: `${MAP}-20261009T120000Z`, source: 'local', kind: 'drop', finished: 1791500000,
            count: MODEL.meta.count, surfaces: 1, url: `/drops/${MAP}/${MAP}-20261009T120000Z.json` }] };
// A NEWER model of another map, listed first: the page must still open the map last looked at.
worker.drops.unshift({ map: 'other_map', job: 'other_map-20261011T000000Z', source: 'local', kind: 'drop',
  finished: 1791600000, count: 5, surfaces: 0, url: '/drops/other_map/other_map-20261011T000000Z.json' });

function startFakeWorker() {
  const srv = http.createServer((req, res) => {
    const cors = { 'Access-Control-Allow-Origin': '*', 'Access-Control-Allow-Methods': 'GET, POST, OPTIONS',
                   'Access-Control-Allow-Headers': 'Content-Type' };
    const json = (obj, code = 200) => { res.writeHead(code, { ...cors, 'Content-Type': 'application/json' }); res.end(JSON.stringify(obj)); };
    const url = new URL(req.url, 'http://x');
    if (req.method === 'OPTIONS') { res.writeHead(204, cors); return res.end(); }
    if (url.pathname === '/api/splats') return json({ splats: worker.splats });
    if (url.pathname.startsWith('/splats/')) {
      worker.splatRequests.push(url.pathname);
      res.writeHead(200, { ...cors, 'Content-Type': 'application/octet-stream', 'Content-Length': SPLAT.length });
      return res.end(SPLAT);
    }
    if (url.pathname === '/api/drops') return json({ drops: worker.drops });
    if (url.pathname === '/api/jobs' && req.method === 'GET') {
      worker.polls++;
      for (const j of worker.jobs) {
        if (j.state === 'queued') j.state = 'modeling';
        else if (j.state === 'modeling') {
          j.state = 'done'; j.finished = Date.now() / 1000; j.drop_url = `/drops/${MAP}/${j.id}.json`;
          worker.drops.unshift({ ...worker.drops.find((d) => d.map === MAP), job: j.id, finished: j.finished, url: j.drop_url });
        }
      }
      return json({ jobs: [...worker.jobs].reverse() });
    }
    if (url.pathname === '/api/jobs' && req.method === 'POST') {
      let body = '';
      req.on('data', (c) => { body += c; });
      req.on('end', () => {
        const b = JSON.parse(body);
        worker.posts.push(b);
        const job = { id: `${b.map}-20261010T000000Z`, map: b.map, source: b.source, kind: b.kind, state: 'queued', created: Date.now() / 1000 };
        worker.jobs.push(job);
        json(job, 201);
      });
      return;
    }
    if (url.pathname.startsWith(`/drops/${MAP}/`)) {
      worker.dropRequests.push(url.pathname);
      if (url.pathname.endsWith('.json')) return json(MODEL.meta);
      res.writeHead(200, { ...cors, 'Content-Type': 'application/octet-stream', 'Content-Length': MODEL.bin.length });
      return res.end(MODEL.bin);
    }
    json({ error: 'no such endpoint' }, 404);
  });
  return new Promise((r) => srv.listen(WORKER_PORT, '127.0.0.1', () => r(srv)));
}

// ---------------------------------------------------------------- processes / CDP

const children = [];
function spawnTracked(cmd, argv, opts = {}) { const p = spawn(cmd, argv, { stdio: 'ignore', ...opts }); children.push(p); return p; }
function cleanup() {
  for (const p of children) { try { p.kill('SIGKILL'); } catch {} }
  for (const d of tmpDirs) { try { fs.rmSync(d, { recursive: true, force: true }); } catch {} }
}
process.on('exit', cleanup);
process.on('SIGINT', () => { cleanup(); process.exit(130); });

async function waitFor(fn, { tries = 60, delay = 250, what = 'condition' } = {}) {
  for (let i = 0; i < tries; i++) { try { if (await fn()) return true; } catch {} await sleep(delay); }
  throw new Error(`timed out waiting for ${what}`);
}

function cdp(wsUrl, onEvent) {
  const ws = new WebSocket(wsUrl);
  let id = 0;
  const pending = new Map();
  const ready = new Promise((r) => ws.addEventListener('open', r));
  ws.addEventListener('message', (ev) => {
    const m = JSON.parse(ev.data);
    if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); return; }
    if (m.method) onEvent?.(m, api);
  });
  const api = {
    ready,
    send(method, params = {}) { const msgId = ++id; return new Promise((res) => { pending.set(msgId, res); ws.send(JSON.stringify({ id: msgId, method, params })); }); },
    async eval(expression) {
      const r = await api.send('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
      const det = r.result?.exceptionDetails;
      if (det) throw new Error(det.exception?.description || det.text);
      return r.result?.result?.value;
    },
  };
  return api;
}

const ROSLIB_STUB = `
window.__topics = {}; window.__published = [];
window.ROSLIB = {
  Ros: function () { this.on = () => {}; this.connect = () => {}; this.close = () => {}; this.callOnConnection = () => {}; },
  Topic: function (o) { let mine = null;
    this.subscribe = (cb) => { mine = cb; (window.__topics[o.name] = window.__topics[o.name] || []).push(cb); };
    this.unsubscribe = () => { if (mine && window.__topics[o.name]) window.__topics[o.name] = window.__topics[o.name].filter((x) => x !== mine); };
    this.advertise = () => {}; this.publish = (m) => window.__published.push({ topic: o.name, msg: m }); },
  Message: function (d) { Object.assign(this, d); },
  Service: function () { this.callService = () => {}; },
  ServiceRequest: function (d) { Object.assign(this, d); },
};
`;
const PRESERVE_BUFFER = `
(() => { const orig = HTMLCanvasElement.prototype.getContext;
  HTMLCanvasElement.prototype.getContext = function (type, attrs) {
    if (type === 'webgl2' || type === 'webgl') attrs = Object.assign({}, attrs, { preserveDrawingBuffer: true });
    return orig.call(this, type, attrs); }; })();
`;
// Pixels that are neither the scene's background (0x0a0c10) nor transparent.
const LIT_PIXELS = `(() => {
  const c = document.querySelector('#cloud canvas:not(.splat-canvas)');
  if (!c || !c.width) return -1;
  const gl = c.getContext('webgl2') || c.getContext('webgl');
  const px = new Uint8Array(c.width * c.height * 4);
  gl.readPixels(0, 0, c.width, c.height, gl.RGBA, gl.UNSIGNED_BYTE, px);
  let lit = 0;
  for (let i = 0; i < px.length; i += 4) if (px[i] + px[i + 1] + px[i + 2] > 3 * 40) lit++;
  return lit;
})()`;
const STATE = `(() => { const q = (s) => document.querySelector(s); const d = window.sortbotsCloud && window.sortbotsCloud.drop;
  return { view: window.__operator.stageView, mode: window.sortbotsCloud && window.sortbotsCloud.mode,
    active: q('#cl-mode [data-m="drop"]').classList.contains('active'),
    ctl: !q('#drop3d-ctl').hidden, splatCtl: !q('#splat-ctl').hidden, hint: !q('#drop3d-hint').hidden,
    info: q('#cloud .cloud-info').textContent, status: q('#drop3d-status').textContent,
    msg: q('#drop3d-msg').textContent, pop: !q('#drop3d-pop').hidden, popGo: q('#drop3d-go').disabled,
    popAt: q('#drop3d-at').textContent, popWho: q('#drop3d-who').textContent,
    picks: [...document.querySelectorAll('#drop3d-pick option')].map((o) => o.value),
    surfaces: d ? d.surfaces.length : -1, voxels: d && d.model ? d.model.count : 0,
    pin: d ? d.pin.visible : null,
    stage: q('#stage').classList.contains('splatting'),
    cloudSubs: (window.__topics['/fleet/recon_cloud'] || []).length }; })()`;
// The table's centre on screen, from the page's own camera: where a real click goes.
const TABLE_ON_SCREEN = `(() => { const c = document.querySelector('#cloud canvas:not(.splat-canvas)'); const r = c.getBoundingClientRect();
  const cam = window.__dropCam; const v = new THREE.Vector3(1.5, 0.9, 0.76).project(cam);
  return { x: r.left + (v.x + 1) / 2 * r.width, y: r.top + (1 - v.y) / 2 * r.height }; })()`;

async function browserChecks() {
  const mapsDir = seedMapLibrary();
  const wpFile = seedWaypoints();
  spawnTracked('python3', [path.join(WEBUI_DIR, 'serve.py'), '--platform', 'sim', '--port', String(HTTP_PORT), '--host', '127.0.0.1'],
               { cwd: REPO_ROOT, env: { ...process.env, SORTBOTS_MAPS_DIR: mapsDir, SORTBOTS_SESSIONS_DIR: tmpDir('sortbots-sessions-'),
                                        SORTBOTS_NAV_WAYPOINTS: wpFile } });
  const fake = await startFakeWorker();
  await waitFor(async () => { const r = await fetch(`http://127.0.0.1:${HTTP_PORT}/operator.html`); await r.arrayBuffer(); return r.ok; },
                { what: `webui/serve.py on :${HTTP_PORT}` });

  const profile = tmpDir('sortbots-chrome-');
  const chromeBin = ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser']
    .find((b) => { try { return spawn(b, ['--version']).pid; } catch { return false; } }) || 'google-chrome';
  spawnTracked(chromeBin, ['--headless=new', `--remote-debugging-port=${CDP_PORT}`, '--enable-unsafe-swiftshader',
    '--use-angle=swiftshader', '--no-first-run', '--no-default-browser-check', '--disable-gpu-sandbox',
    `--user-data-dir=${profile}`, 'about:blank']);
  let target;
  await waitFor(async () => {
    const list = await (await fetch(`http://127.0.0.1:${CDP_PORT}/json/list`)).json();
    target = list.find((t) => t.type === 'page'); return !!target;
  }, { what: `headless chrome on :${CDP_PORT}` });

  const pageErrors = [];
  const page = cdp(target.webSocketDebuggerUrl, (m, api) => {
    if (m.method === 'Runtime.exceptionThrown') { const d = m.params.exceptionDetails; pageErrors.push(d.exception?.description || d.text); return; }
    if (m.method !== 'Fetch.requestPaused') return;
    const { requestId, request } = m.params;
    if (request.url.includes('roslib.min.js')) {
      return api.send('Fetch.fulfillRequest', { requestId, responseCode: 200,
        responseHeaders: [{ name: 'Content-Type', value: 'application/javascript' }], body: Buffer.from(ROSLIB_STUB).toString('base64') });
    }
    if (request.url.includes('/snapshot')) return api.send('Fetch.failRequest', { requestId, errorReason: 'Failed' });
    return api.send('Fetch.continueRequest', { requestId });
  });
  await page.ready;
  await page.send('Page.enable'); await page.send('Runtime.enable');
  await page.send('Fetch.enable', { patterns: [{ urlPattern: '*' }] });
  await page.send('Page.addScriptToEvaluateOnNewDocument', { source: PRESERVE_BUFFER });
  await page.send('Emulation.setDeviceMetricsOverride', { width: 1600, height: 1000, deviceScaleFactor: 1, mobile: false });

  // A. ?recon=drop opens the 3D tab in Drop point mode, whatever tab was last used.
  await page.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/operator.html` });
  await waitFor(() => page.eval(`!!window.__operator`), { what: 'operator view' });
  await page.eval(`localStorage.setItem('sortbots.mapView', 'sim'); localStorage.setItem('sortbots.cloudMode', 'cloud'); localStorage.setItem('sortbots.dropMap', '${MAP}')`);
  await page.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/operator.html?recon=drop&splat_worker=${encodeURIComponent(`http://127.0.0.1:${WORKER_PORT}`)}` });
  await waitFor(() => page.eval(`!!(window.__operator && window.sortbotsCloud && window.sortbotsCloud.drop)`), { what: 'drop panel' });
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.surfaces.length > 0`), { what: 'drop model to load', tries: 80 });
  // The page's camera, for projecting the table to the screen. OrbitControls' object is it.
  await page.eval(`window.__dropCam = window.sortbotsCloud.camera; window.__dropControls = window.sortbotsCloud.controls`);
  let s = await page.eval(STATE);
  check('?recon=drop opens the 3D cloud tab in Drop point mode', s.view === '3d' && s.mode === 'drop' && s.active, JSON.stringify({ view: s.view, mode: s.mode }));
  check('Drop point shows its controls and hint, not the splat\'s', s.ctl && s.hint && !s.splatCtl);
  check('the model is listed and loaded from the worker', s.picks.length === 2 && worker.dropRequests.some((p) => p.endsWith('.bin')), worker.dropRequests.join(','));
  check('it opens the map last looked at, not the newest model of another map',
        worker.dropRequests.every((p) => p.startsWith(`/drops/${MAP}/`)), worker.dropRequests.join(','));
  check('info line counts voxels and surfaces', s.info.includes(MODEL.meta.count.toLocaleString('en-US')) && s.info.includes('1 surface') && !s.info.includes('1 surfaces'), s.info);
  check('one highlightable surface per model surface', s.surfaces === 1, s.surfaces);
  check('Drop point does not subscribe the live cloud', s.cloudSubs === 0, s.cloudSubs);
  check('Drop point hides the waiting-for-robots card (a saved map)', s.stage);
  await sleep(500);
  const lit = await page.eval(LIT_PIXELS);
  check('the model renders pixels', lit > 2000, `${lit} lit px`);

  // B. The camera is held to the model.
  const lim = await page.eval(`(() => { const c = window.__dropControls; return c ? { max: c.maxDistance, polar: c.maxPolarAngle, ssp: c.screenSpacePanning } : null; })()`);
  check('zoom-out is limited to the whole map', lim && isFinite(lim.max) && lim.max <= 10, JSON.stringify(lim));
  check('the camera stays above the floor, looking down', lim && lim.polar < Math.PI / 2 - 0.1, lim && lim.polar);
  check('right-drag slides along the floor, not the screen', lim && lim.ssp === false);
  const clamped = await page.eval(`(() => { const c = window.__dropControls; c.target.set(40, -30, 9); c.dispatchEvent({ type: 'change' }); return [c.target.x, c.target.y, c.target.z]; })()`);
  check('the orbit point cannot leave the floor plan', clamped[0] <= 3 && clamped[1] >= 0 && clamped[2] <= 0.05 + 1.5, clamped.join(','));
  await page.eval(`(() => { const c = window.__dropControls; c.target.set(1.5, 1, 0.05); window.__dropCam.position.set(1.5, -1.5, 3.5); c.update(); })()`);
  await sleep(200);

  // C. A real click on the table, no robot selected: the confirm says so and can't send.
  const click = async (x, y) => {
    for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) {
      await page.send('Input.dispatchMouseEvent', { type, x, y, button: type === 'mouseMoved' ? 'none' : 'left', buttons: type === 'mousePressed' ? 1 : 0, clickCount: 1 });
    }
  };
  const tbl = await page.eval(TABLE_ON_SCREEN);
  await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: tbl.x, y: tbl.y, button: 'none' });
  await sleep(150);
  const cursor = await page.eval(`document.querySelector('#cloud canvas:not(.splat-canvas)').style.cursor`);
  check('hovering the table shows a pointer', cursor === 'pointer', cursor);
  await click(tbl.x, tbl.y);
  await sleep(200);
  s = await page.eval(STATE);
  check('a click on the table opens the confirm at its height', s.pop && s.popAt.includes('0.70 m high'), s.popAt);
  check('the pin stands at the click', s.pin === true);
  check('no robot selected: the confirm says to pick one, Drop is disabled', s.popGo && /Select the robot/.test(s.popWho), s.popWho);
  // A click on the floor (no surface there) closes it and sets nothing.
  const floorPt = await page.eval(`(() => { const c = document.querySelector('#cloud canvas:not(.splat-canvas)'); const r = c.getBoundingClientRect();
    const v = new THREE.Vector3(0.3, 1.8, 0.05).project(window.__dropCam); return { x: r.left + (v.x + 1) / 2 * r.width, y: r.top + (1 - v.y) / 2 * r.height }; })()`);
  await click(floorPt.x, floorPt.y);
  await sleep(200);
  s = await page.eval(STATE);
  check('a click off every surface closes the confirm and drops no pin', !s.pop && s.pin === false, JSON.stringify({ pop: s.pop, pin: s.pin }));

  // D. With a robot selected, Drop sends the 2D Drop tool's task plus the height and surface.
  await page.eval(`window.__operator.addRobot('robot_0'); window.__operator.select('robot_0')`);
  await sleep(200);
  await click(tbl.x, tbl.y);
  await sleep(200);
  s = await page.eval(STATE);
  check('a robot selected: Drop is enabled and names it', s.pop && !s.popGo && /Robot 0 drives/.test(s.popWho), s.popWho);
  await page.eval(`window.__published.length = 0; document.getElementById('drop3d-go').click()`);
  await sleep(200);
  const sent = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/robot_0/dispatch_task').map((x) => JSON.parse(x.msg.data)))`));
  const d = sent[0] && sent[0].drop;
  check('Drop publishes one drop task on the robot\'s dispatch_task', sent.length === 1 && d && sent[0].task_id, JSON.stringify(sent));
  check('the task is where the click was, on the table, with its height and surface',
        d && Math.abs(d.x - 1.5) < 0.15 && Math.abs(d.y - 0.9) < 0.15 && d.cls === 'table' && d.z === 0.75 && d.height === 0.7 && d.surface === 0,
        JSON.stringify(d));
  s = await page.eval(STATE);
  check('after Drop the confirm closes and the pin stays', !s.pop && s.pin === true, JSON.stringify({ pop: s.pop, pin: s.pin }));
  const row = await page.eval(`(() => { const t = window.__operator.tasks.find((x) => x.kind === 'drop'); return t ? t.drop : null; })()`);
  check('the task list has the drop, with its height', row && row.height === 0.7, JSON.stringify(row));
  if (SCREENSHOT_DIR) {
    fs.mkdirSync(SCREENSHOT_DIR, { recursive: true });
    const shot = await page.send('Page.captureScreenshot', { format: 'png' });
    fs.writeFileSync(path.join(SCREENSHOT_DIR, 'droppoint.png'), Buffer.from(shot.result.data, 'base64'));
  }

  // E. Waypoints: shown with heading and place; added by a drag in the waypoint tool; edited by a click.
  const screenOf = async (x, y, z) => page.eval(`(() => { const c = document.querySelector('#cloud canvas:not(.splat-canvas)'); const r = c.getBoundingClientRect();
    const v = new THREE.Vector3(${x}, ${y}, ${z}).project(window.__dropCam); return { x: r.left + (v.x + 1) / 2 * r.width, y: r.top + (1 - v.y) / 2 * r.height }; })()`);
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.waypointObjects.length === 1`), { what: 'seeded waypoint in 3D' });
  const seeded = await page.eval(`(() => { const g = window.sortbotsCloud.drop.waypointObjects[0];
    return { name: g.userData.wp.name, lines: g.children.filter((o) => o.type === 'Line').length, sprite: g.children.some((o) => o.type === 'Sprite') }; })()`);
  check('a waypoint shows in 3D with its name, and a line to its place', seeded.name === 'A' && seeded.lines === 1 && seeded.sprite, JSON.stringify(seeded));
  const yawShown = await page.eval(`(() => { const g = window.sortbotsCloud.drop.waypointObjects[0]; return g.children.find((o) => o.geometry && o.geometry.type === 'ShapeGeometry').rotation.z; })()`);
  check('its arrow points along its heading', Math.abs(yawShown - 1.571) < 1e-3, yawShown);
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.waypointObjects[0].children.some((o) => o.userData && o.userData.robot)`), { what: 'robot model at the waypoint' });
  const bot = await page.eval(`(() => { const r = window.sortbotsCloud.drop.waypointObjects[0].children.find((o) => o.userData && o.userData.robot);
    return { x: r.position.x, y: r.position.y, yaw: r.rotation.z }; })()`);
  check('the robot stands at the waypoint, facing its heading', Math.abs(bot.x - 1.5) < 1e-6 && Math.abs(bot.y - 0.2) < 1e-6 && Math.abs(bot.yaw - 1.571) < 1e-3, JSON.stringify(bot));

  await page.eval(`document.getElementById('drop3d-wp').click()`);
  check('+ Waypoint switches the tool', (await page.eval(`window.sortbotsCloud.drop.tool`)) === 'wp');
  const a = await screenOf(0.4, 1.4, 0.05), b = await screenOf(0.4, 1.9, 0.05);
  await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: a.x, y: a.y, button: 'none' });
  await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: a.x, y: a.y, button: 'left', buttons: 1, clickCount: 1 });
  for (let i = 1; i <= 5; i++) {
    await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: a.x + (b.x - a.x) * i / 5, y: a.y + (b.y - a.y) * i / 5, button: 'left', buttons: 1 });
  }
  await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: b.x, y: b.y, button: 'left', buttons: 0, clickCount: 1 });
  await sleep(200);
  let wp = await page.eval(`(() => { const q = (s) => document.querySelector(s);
    return { open: !q('#drop3d-wpop').hidden, title: q('#drop3d-wp-title').textContent, name: q('#drop3d-wp-name').value,
      head: q('#drop3d-wp-head').textContent, place: q('#drop3d-wp-place').textContent, clear: !q('#drop3d-wp-clear').hidden,
      dropBtn: !q('#drop3d-wp-drop').hidden,
      orbit: window.__dropControls.enabled }; })()`);
  check('a drag on the floor opens a new waypoint, named after the last one', wp.open && wp.title === 'New waypoint' && wp.name === 'B', JSON.stringify(wp));
  check('the drag sets its heading (toward +y: 90°)', /heading 90°/.test(wp.head), wp.head);
  check('the drag did not leave the camera stuck', wp.orbit === true);
  check('one surface class: the Class row is hidden', await page.eval(`document.getElementById('drop3d-wp-cls').closest('label').hidden`));
  check('a new waypoint has no place yet: it asks for a click, no Clear, no Drop here',
        wp.place === 'Click a surface in the view' && !wp.clear && !wp.dropBtn, JSON.stringify(wp));
  // A spot on the table near the waypoint: that exact spot becomes its place.
  const spot = await screenOf(1.1, 1.1, 0.75);
  await click(spot.x, spot.y);
  await sleep(150);
  wp = await page.eval(`(() => { const q = (s) => document.querySelector(s);
    return { open: !q('#drop3d-wpop').hidden, place: q('#drop3d-wp-place').textContent, clear: !q('#drop3d-wp-clear').hidden,
      dropBtn: !q('#drop3d-wp-drop').hidden, drop: !q('#drop3d-pop').hidden, tool: window.sortbotsCloud.drop.tool }; })()`);
  check('a click on the table sets the place, keeps the popover open, opens no drop confirm',
        wp.open && /^0\.70 m high · 0\.\d\d m away$/.test(wp.place) && wp.clear && wp.dropBtn && !wp.drop && wp.tool === 'wp', JSON.stringify(wp));
  await page.eval(`document.getElementById('drop3d-wp-clear').click()`);
  check('Clear takes the place away', (await page.eval(`document.getElementById('drop3d-wp-place').textContent`)) === 'Click a surface in the view');
  await click(spot.x, spot.y);
  await sleep(150);
  await page.eval(`document.getElementById('drop3d-wp-save').click()`);
  await waitFor(async () => (await (await fetch(`http://127.0.0.1:${HTTP_PORT}/api/nav_waypoints`)).json()).waypoints.length === 2, { what: 'waypoint saved' });
  const saved = (await (await fetch(`http://127.0.0.1:${HTTP_PORT}/api/nav_waypoints`)).json()).waypoints.find((w) => w.name === 'B');
  check('Save stores it through serve.py with its heading and place on the table',
        saved && Math.abs(saved.x - 0.4) < 0.06 && Math.abs(saved.yaw - Math.PI / 2) < 0.1 && saved.place && saved.place.z === 0.75 && saved.place.cls === 'table'
          && Math.abs(saved.place.x - 1.1) < 0.06 && Math.abs(saved.place.y - 1.1) < 0.06 && saved.placeSurface === undefined,
        JSON.stringify(saved));
  await sleep(200);
  check('after Save: two waypoints in 3D, back to the drop tool',
        (await page.eval(`window.sortbotsCloud.drop.waypointObjects.length`)) === 2 && (await page.eval(`window.sortbotsCloud.drop.tool`)) === 'drop');
  check('the map\'s waypoint chips have it too', (await page.eval(`window.__operator.waypoints.map((w) => w.name).join(',')`)) === 'A,B');

  const wa = await screenOf(1.5, 0.2, 0.06);
  await click(wa.x, wa.y);
  await sleep(200);
  wp = await page.eval(`(() => { const q = (s) => document.querySelector(s);
    return { open: !q('#drop3d-wpop').hidden, title: q('#drop3d-wp-title').textContent, nameLocked: q('#drop3d-wp-name').disabled,
      place: q('#drop3d-wp-place').textContent, drop: !q('#drop3d-pop').hidden }; })()`);
  check('a click on a waypoint opens it, with its place shown', wp.open && wp.title === 'Waypoint A' && wp.nameLocked && /m high/.test(wp.place) && !wp.drop, JSON.stringify(wp));
  if (SCREENSHOT_DIR) {
    const shot = await page.send('Page.captureScreenshot', { format: 'png' });
    fs.writeFileSync(path.join(SCREENSHOT_DIR, 'waypoints.png'), Buffer.from(shot.result.data, 'base64'));
  }
  // The rotation ring round the open waypoint: grab it on the west side, turn through south to east.
  const ringN = await page.eval(`window.sortbotsCloud.drop.waypointObjects.filter((g) => g.children.some((o) => o.userData && o.userData.rotation)).length`);
  check('the open waypoint has a rotation ring', ringN === 1, ringN);
  const cam0 = await page.eval(`window.__dropCam.position.toArray().map((v) => v.toFixed(4)).join(',')`);
  const path3 = [];
  for (let i = 0; i <= 8; i++) { const a = Math.PI + (i / 8) * Math.PI; path3.push(await screenOf(1.5 + 0.42 * Math.cos(a), 0.2 + 0.42 * Math.sin(a), 0)); }
  await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: path3[0].x, y: path3[0].y, button: 'none' });
  const grabCur = await page.eval(`document.querySelector('#cloud canvas:not(.splat-canvas)').style.cursor`);
  await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: path3[0].x, y: path3[0].y, button: 'left', buttons: 1, clickCount: 1 });
  for (const q of path3.slice(1)) await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: q.x, y: q.y, button: 'left', buttons: 1 });
  await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: path3.at(-1).x, y: path3.at(-1).y, button: 'left', buttons: 0, clickCount: 1 });
  await sleep(150);
  const turned = await page.eval(`(() => ({ head: document.getElementById('drop3d-wp-head').textContent, open: !document.getElementById('drop3d-wpop').hidden,
    orbit: window.__dropControls.enabled, cam: window.__dropCam.position.toArray().map((v) => v.toFixed(4)).join(','),
    yaw: window.sortbotsCloud.drop.waypointObjects.find((g) => g.children.some((o) => o.userData && o.userData.rotation)).children.find((o) => o.geometry && o.geometry.type === 'ShapeGeometry').rotation.z }))()`);
  check('the ring shows a grab cursor', grabCur === 'grab', grabCur);
  check('dragging the ring turns the waypoint (to east: 0°) and its arrow',
        /heading (35[5-9]|[0-5])°/.test(turned.head) && Math.abs(Math.sin(turned.yaw)) < 0.09 && Math.cos(turned.yaw) > 0, JSON.stringify(turned));
  check('turning keeps the popover open, does not orbit the camera, leaves orbit on', turned.open && turned.cam === cam0 && turned.orbit, JSON.stringify({ cam0, ...turned }));
  check('a waypoint with a place offers Drop here', !(await page.eval(`document.getElementById('drop3d-wp-drop').hidden`)));
  await page.eval(`document.getElementById('drop3d-wp-drop').click()`);
  await sleep(200);
  const parked = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/robot_0/dispatch_task').map((x) => JSON.parse(x.msg.data)))`)).at(-1);
  check('Drop here sends a drop on its place, parked at the waypoint\'s pose',
        parked && parked.park && parked.park.name === 'A' && Math.abs(Math.sin(parked.park.yaw)) < 0.09
          && parked.drop && parked.drop.cls === 'table' && parked.drop.z === 0.75, JSON.stringify(parked));
  check('after Drop here the popover closes', await page.eval(`document.getElementById('drop3d-wpop').hidden`));
  const prow = await page.eval(`(() => { const t = window.__operator.tasks.filter((x) => x.kind === 'drop').at(-1); return t && t.park ? t.park.name : null; })()`);
  check('the task list has it, from waypoint A', prow === 'A', prow);
  await page.eval(`(() => { const b = document.getElementById('drop3d-wp'); b.click(); b.click(); })()`); // drop tool, as after a Save

  // F. Build posts a drop job; the finished model is picked and loaded by itself.
  const reqsBefore = worker.dropRequests.length;
  await page.eval(`document.getElementById('drop3d-build').click()`);
  await waitFor(() => worker.posts.length === 1, { what: 'build POST' });
  check('Build posts kind "drop" for the selected map, source "local"',
        worker.posts[0].kind === 'drop' && worker.posts[0].map === MAP && worker.posts[0].source === 'local', JSON.stringify(worker.posts[0]));
  await waitFor(() => worker.dropRequests.length >= reqsBefore + 2, { what: 'auto-load of the new model', tries: 60 });
  s = await page.eval(STATE);
  check('a finished drop job is picked and loaded automatically', s.picks.length === 3 && worker.dropRequests.at(-1).includes('20261010T000000Z'), worker.dropRequests.slice(-2).join(','));

  // G. Back to the point cloud: limits back, polls stop, the cloud subscribed again.
  await page.eval(`document.querySelector('#cl-mode [data-m="cloud"]').click()`);
  await sleep(300);
  const p0 = worker.polls; await sleep(3500);
  s = await page.eval(STATE);
  const lim2 = await page.eval(`(() => { const c = window.__dropControls; return { max: String(c.maxDistance), ssp: c.screenSpacePanning }; })()`);
  check('Point cloud hides the drop controls and the model', !s.ctl && !s.hint && !(await page.eval(`window.sortbotsCloud.drop.pin.parent.visible`)));
  check('Point cloud gets its orbit limits back', lim2.max === 'Infinity' && lim2.ssp === true, JSON.stringify(lim2));
  check('Point cloud stops polling the worker', worker.polls === p0, `${worker.polls - p0} polls after leaving`);
  check('Point cloud subscribes the live cloud again', s.cloudSubs === 1, s.cloudSubs);

  // The map's splat as the picture behind the model.
  const LOOK = `(() => { const q = (s) => document.querySelector(s); const d = window.sortbotsCloud.drop; const sc = q('#cloud canvas.splat-canvas');
    return { seg: !q('#drop3d-look').hidden, on: (q('#drop3d-look button.active') || {}).textContent, behind: d.splatBehind,
      canvas: !!sc && sc.style.display !== 'none', under: !!sc && sc.classList.contains('backdrop'),
      z: sc ? getComputedStyle(sc).zIndex : null, surfaces: d.surfaces.length,
      opacity: d.surfaces.length ? d.surfaces[0].material.opacity : null }; })()`;
  await page.eval(`document.querySelector('#cl-mode [data-m="drop"]').click()`);
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.surfaces.length > 0`), { what: 'drop model again' });
  await sleep(400);
  let k = await page.eval(LOOK);
  check('a map with no splat offers no Splat look', !k.seg && !k.behind && !k.canvas, JSON.stringify(k));
  worker.splats = [{ map: 'other_map', job: 'other_map-20261011T000000Z', gaussians: 400, url: '/splats/other_map/other_map-20261011T000000Z.splat' },
    { map: MAP, job: `${MAP}-20261009T130000Z`, gaussians: 400, url: `/splats/${MAP}/${MAP}-20261009T130000Z.splat`,
      clean_url: `/splats/${MAP}/${MAP}-20261009T130000Z.clean.splat`, clean_gaussians: 400 }];
  await page.eval(`document.querySelector('#cl-mode [data-m="cloud"]').click()`);
  await page.eval(`document.querySelector('#cl-mode [data-m="drop"]').click()`);
  await waitFor(() => page.eval(`!document.querySelector('#drop3d-look').hidden`), { what: 'the Splat / Voxels choice' });
  k = await page.eval(LOOK);
  check('with a splat of the map the look can be chosen; on software GL it starts on Voxels', k.seg && k.on === 'Voxels' && !k.behind && worker.splatRequests.length === 0, JSON.stringify(k));
  await page.eval(`document.querySelector('#drop3d-look [data-l="splat"]').click()`);
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.splatBehind`), { what: 'the splat behind the model' });
  await sleep(500);
  k = await page.eval(LOOK);
  check('Splat draws the map\'s cleaned splat under the model', k.behind && k.canvas && k.under && k.z === '-1'
        && worker.splatRequests.length === 1 && worker.splatRequests[0] === `/splats/${MAP}/${MAP}-20261009T130000Z.clean.splat`, `${JSON.stringify(k)} ${worker.splatRequests}`);
  const splatLit = await page.eval(`(() => { const c = document.querySelector('#cloud canvas.splat-canvas'); const gl = c.getContext('webgl2');
    const px = new Uint8Array(c.width * c.height * 4); gl.readPixels(0, 0, c.width, c.height, gl.RGBA, gl.UNSIGNED_BYTE, px);
    let n = 0; for (let i = 0; i < px.length; i += 4) if (px[i] > 100) n++; return n; })()`);
  check('the splat renders behind', splatLit > 50, `${splatLit} px`);
  const over = await page.eval(LIT_PIXELS);
  check('the voxels stop drawing colour, the surfaces still draw', over > 20 && over < lit / 2, `${over} lit px, ${lit} as voxels`);
  await page.eval(`window.sortbotsCloud.drop.pickSurface(0, 1.5, 0.9)`);
  check('a surface is still what a click hits', (await page.eval(STATE)).pop);
  await page.eval(`document.querySelector('#drop3d-cancel').click()`);
  await page.eval(`document.querySelector('#drop3d-look [data-l="voxels"]').click()`);
  await sleep(300);
  k = await page.eval(LOOK);
  check('Voxels puts the model back', !k.behind && !k.canvas && Math.abs(k.opacity - 0.55) < 1e-6 && (await page.eval(LIT_PIXELS)) > 2000, JSON.stringify(k));
  await page.eval(`document.querySelector('#drop3d-look [data-l="splat"]').click()`);
  await waitFor(() => page.eval(`window.sortbotsCloud.drop.splatBehind`), { what: 'the splat behind again' });
  await page.eval(`document.querySelector('#cl-mode [data-m="splat"]').click()`);
  await sleep(300);
  k = await page.eval(LOOK);
  check('Splat mode gets its canvas back on top', k.canvas && !k.under && !k.behind, JSON.stringify(k));
  await page.eval(`document.querySelector('#cl-mode [data-m="cloud"]').click()`);

  check('no uncaught page errors', pageErrors.length === 0, pageErrors.join(' | '));
  fake.close();
}

async function main() {
  pureChecks();
  await browserChecks();
  const failed = results.filter((r) => !r.pass);
  console.log(`\n${results.length - failed.length}/${results.length} passed`);
  cleanup();
  process.exit(failed.length ? 1 : 0);
}

main().catch((e) => { console.error(e); cleanup(); process.exit(1); });
