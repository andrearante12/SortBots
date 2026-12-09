#!/usr/bin/env node
/**
 * Headless test for the operator view (webui/operator.html + operator.js).
 *
 *     node webui/tests/operator_test.mjs [--screenshot DIR] [--port N]
 *
 * No fixture, no ROS, no Isaac Sim, no GPU, no display. ROSLIB is replaced by a
 * stub that records everything the page publishes and lets this file inject
 * topic messages (/map, /tf, task_status ...), so the whole fleet UI is driven
 * offline. serve.py runs for real (--control, isolated sessions dir) because the
 * session panel is scenarios.js talking to its API; /api/nav_waypoints and
 * /api/session are shimmed in-page so the test never writes data/ or needs a sim.
 *
 * It NEVER starts a sim. Zero npm dependencies, same as the other tests: node's
 * WebSocket and fetch drive the Chrome DevTools Protocol directly.
 */
import { spawn } from 'node:child_process';
import { setTimeout as sleep } from 'node:timers/promises';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { fileURLToPath } from 'node:url';
const MOVER_WAIT_MS = 3300; // > operator.js MOVER_KEEP_MS

const HERE = path.dirname(fileURLToPath(import.meta.url));
const WEBUI_DIR = path.dirname(HERE);
const REPO_ROOT = path.dirname(WEBUI_DIR);

const args = process.argv.slice(2);
const argVal = (name, dflt) => { const i = args.indexOf(name); return i >= 0 && args[i + 1] ? args[i + 1] : dflt; };
const PORT = Number(argVal('--port', '8201'));
const CDP_PORT = Number(argVal('--cdp-port', '9231'));
const SCREENSHOT_DIR = args.includes('--screenshot')
  ? path.resolve(argVal('--screenshot', path.join(os.tmpdir(), 'sortbots-operator-shots'))) : null;

// Records publishes / ops / service calls; __emit(topic, msg) feeds a subscriber.
const ROSLIB_STUB = `
window.__topics = {}; window.__published = []; window.__ops = []; window.__services = [];
window.__emit = (name, msg) => (window.__topics[name] || []).forEach((cb) => cb(msg));
// The fleet hub: which rosbridge each connection, subscription and publish went to.
window.__rosUrls = []; window.__subsVia = []; window.__topicsVia = {};
window.__emitVia = (url, name, msg) => (window.__topicsVia[url + '|' + name] || []).forEach((cb) => cb(msg));
try { const h = sessionStorage.getItem('__hubTest'); if (h) window.__sortbotsHub = JSON.parse(h); } catch (e) { /* no storage */ }
window.__noAutoOpen = true; // the card checks below open and close them by hand
window.ROSLIB = {
  Ros: function (o) { this.url = o && o.url; window.__rosUrls.push(this.url);
                      (window.__rosByUrl = window.__rosByUrl || {})[this.url] = this; this.__h = {};
                      this.on = (ev, cb) => { this.__h[ev] = cb; }; this.connect = () => {}; this.close = () => {};
                      this.callOnConnection = (op) => window.__ops.push({ ...op, via: this.url }); },
  Topic: function (o) { this.name = o.name;
    let mine = null;
    const via = o.ros && o.ros.url;
    this.subscribe = (cb) => { mine = cb; (window.__topics[o.name] = window.__topics[o.name] || []).push(cb);
      window.__subsVia.push(via + '|' + o.name); (window.__topicsVia[via + '|' + o.name] = window.__topicsVia[via + '|' + o.name] || []).push(cb); };
    this.unsubscribe = () => { if (mine && window.__topics[o.name]) window.__topics[o.name] = window.__topics[o.name].filter((x) => x !== mine); }; this.advertise = () => {};
    this.publish = (m) => window.__published.push({ topic: o.name, msg: m, via }); },
  Message: function (d) { Object.assign(this, d); },
  Service: function (o) { this.callService = (req) => window.__services.push({ name: o.name, req }); },
  ServiceRequest: function (d) { Object.assign(this, d); },
};
// Shims: nav waypoints live in memory (the real endpoint writes data/), the session
// can be faked per scenario, everything else goes to the real serve.py.
window.__navWps = [];
window.__testPosts = []; window.__testResults = []; window.__sessionPosts = [];
window.__testRun = { running: false, name: null, exit: null, elapsed_s: null, log: '', offset: 0 };
window.__fakeSession = null; window.__fakeRobots = null;
const realFetch = window.fetch.bind(window);
window.fetch = (url, opts) => {
  const u = String(url);
  const json = (b) => Promise.resolve(new Response(JSON.stringify(b), { status: 200, headers: { 'Content-Type': 'application/json' } }));
  if (u.startsWith('/api/nav_waypoints')) {
    if (opts && opts.method === 'POST') window.__navWps = JSON.parse(opts.body).waypoints;
    return json({ platform: window.__platform || 'sim', waypoints: window.__navWps });
  }
  if (u.startsWith('/api/session') && !u.startsWith('/api/session/') && window.__fakeSession) return json(window.__fakeSession);
  if (u.startsWith('/api/version') && window.__fakeVersion) return json(window.__fakeVersion);
  if (u.startsWith('/api/consoles') && window.__fakeConsoles) return json(window.__fakeConsoles);
  // The Drop tool's surface classes: serve.py's real answer unless a check sets one.
  if (u.startsWith('/api/surface_classes') && window.__fakeSurfaces) return json(window.__fakeSurfaces);
  if (u.startsWith('/api/robots') && window.__fakeRobots) return json({ default: window.__fakeRobots[0], robots: window.__fakeRobots });
  // The Boxes popover: an in-memory registry, never the real serve.py (it would rewrite the
  // committed configs/packages.yaml). Refuses a marker used twice the way box_registry does.
  if (u.startsWith('/api/packages')) {
    if (!window.__pkgs) window.__pkgs = [{ id: 10, label: 'white', right_mm: 35.68, above_mm: 47.93, locators: [0] },
      { id: 4, label: 'brown', right_mm: 30.95, above_mm: 44.04, locators: [7, 5] }, { id: 6, label: '', right_mm: 35.68, above_mm: 47.93, locators: [] }];
    if (opts && opts.method === 'POST') {
      const b = JSON.parse(opts.body); (window.__pkgPosts = window.__pkgPosts || []).push(b);
      if (b.op === 'delete') window.__pkgs = window.__pkgs.filter((x) => x.id !== b.id);
      else {
        const old = b.was === undefined ? b.box.id : b.was;
        const used = window.__pkgs.filter((x) => x.id !== old).flatMap((x) => [x.id, ...x.locators]);
        const clash = [b.box.id, ...b.box.locators].find((i) => used.includes(i));
        if (clash !== undefined) return Promise.resolve(new Response(JSON.stringify({ error: 'marker ' + clash + ' is used twice' }), { status: 400, headers: { 'Content-Type': 'application/json' } }));
        const k = window.__pkgs.findIndex((x) => x.id === old);
        if (k >= 0) window.__pkgs[k] = b.box; else window.__pkgs.push(b.box);
      }
    }
    return json({ boxes: window.__pkgs, problem: null });
  }
  // Power off: record, never touch the real serve.py (it would write data/poweroff.request).
  if (u.startsWith('/api/robot/poweroff')) { (window.__powerPosts = window.__powerPosts || []).push(u); return json({ ok: true }); }
  // Stop all's dialog: record, never stop anything real.
  if ((u.startsWith('/api/session/stop') || u.startsWith('/api/session/finish')) && opts && opts.method === 'POST') {
    window.__sessionPosts.push({ url: u, body: JSON.parse(opts.body || '{}') });
    return json(window.__fakeSession || {});
  }
  // Test runs: never launch scripts/simtest.py from a page test. The list itself
  // (/api/tests) is real, read from configs/tests/.
  if (u.startsWith('/api/tests/run')) {
    if (opts && opts.method === 'POST') {
      const body = JSON.parse(opts.body); window.__testPosts.push(body);
      window.__testRun = { running: true, name: body.name, exit: null, elapsed_s: 75, log: '[simtest] launching\\n', offset: 20 };
    }
    return json({ ...window.__testRun, log: '' });
  }
  if (u.startsWith('/api/tests/cancel')) { window.__testRun = { ...window.__testRun, running: false, exit: 130 }; return json(window.__testRun); }
  if (u.startsWith('/api/tests/results')) return json({ results: window.__testResults });
  if (u.startsWith('/api/tests/report')) return json({ markdown: '# crossing_yield\\nrecall 0.12' });
  // The Drive view (operator_drive.js): a fake bridge, seeded from sessionStorage before
  // a load because the page asks /api/drive as it loads. Never the real serve.py --drive.
  if (u.startsWith('/api/drive')) {
    if (window.__fakeDrive === undefined) window.__fakeDrive = JSON.parse(sessionStorage.getItem('__fakeDrive') || 'null');
    const d = window.__fakeDrive;
    if (!d) return json({ enabled: false, reason: 'drive is off' });
    window.__drivePosts = window.__drivePosts || [];
    if (u.startsWith('/api/drive/cmd')) { window.__drivePosts.push({ t: performance.now(), ...JSON.parse(opts.body) }); return json({ ok: true }); }
    if (u.startsWith('/api/drive/robot/start')) {
      if (d.arm_board) { window.__pickStarted = true; Object.assign(d, { pick_starting: true, pick_log: ['loading the camera'] }); return json({ ok: true, starting: true, mode: 'arm' }); }
      Object.assign(d, d.onStart || {}, { running: true, note: "The arm isn't plugged in: camera and wheels only." }); return json({ ok: true, mode: 'drive' });
    }
    if (u.startsWith('/api/drive/robot/stop')) {
      if (d.backend === 'handeye' || d.pick_starting) window.__pickStopped = true; else window.__driveStopped = true;
      Object.assign(d, { running: false, backend: undefined, pick: undefined, pick_starting: false, note: null }); return json({ ok: true });
    }
    if (u.startsWith('/api/drive/pick') || u.startsWith('/api/drive/abort')) { (window.__drivePicks = window.__drivePicks || []).push(u.split('/').pop()); return json({ ok: true }); }
    return json(d);
  }
  return realFetch(url, opts);
};
window.confirm = () => true;
`;

// ---------------------------------------------------------------- processes

const children = [];
function spawnTracked(cmd, argv, opts = {}) {
  const p = spawn(cmd, argv, { stdio: 'ignore', ...opts });
  children.push(p);
  return p;
}
// Every temp dir a run makes (Chrome profile, sessions, seeded maps) is removed on
// exit: they were never cleaned, and a day of runs filled the disk (2026-10-22).
const tempDirs = [];
const tmpDir = (prefix) => { const d = fs.mkdtempSync(path.join(os.tmpdir(), prefix)); tempDirs.push(d); return d; };
function cleanup() {
  for (const p of children) { try { p.kill('SIGKILL'); } catch {} }
  // SIGKILL is asynchronous: Chrome writes into its profile while it dies, so wait
  // (up to 2 s, synchronously: this runs in an 'exit' handler) before deleting.
  const nap = new Int32Array(new SharedArrayBuffer(4));
  for (const p of children) {
    for (let i = 0; i < 40 && p.pid; i++) { try { process.kill(p.pid, 0); } catch { break; } Atomics.wait(nap, 0, 0, 50); }
  }
  for (const d of tempDirs) { try { fs.rmSync(d, { recursive: true, force: true }); } catch {} }
}
process.on('exit', cleanup);
process.on('SIGINT', () => { cleanup(); process.exit(130); });

async function waitFor(fn, { tries = 60, delay = 250, what = 'service' } = {}) {
  for (let i = 0; i < tries; i++) {
    try { if (await fn()) return true; } catch {}
    await sleep(delay);
  }
  throw new Error(`timed out waiting for ${what}`);
}

// ---------------------------------------------------------------- CDP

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
    send(method, params = {}) {
      const msgId = ++id;
      return new Promise((res) => {
        pending.set(msgId, res);
        ws.send(JSON.stringify({ id: msgId, method, params }));
      });
    },
    async eval(expression) {
      const r = await api.send('Runtime.evaluate', {
        expression, returnByValue: true, awaitPromise: true,
      });
      const det = r.result?.exceptionDetails;
      if (det) throw new Error(det.exception?.description || det.text);
      return r.result?.result?.value;
    },
    close: () => ws.close(),
  };
  return api;
}

// ---------------------------------------------------------------- assertions

const results = [];
const check = (name, pass, detail = '') => {
  results.push({ name, pass, detail });
  console.log(`${pass ? 'PASS' : 'FAIL'}  ${name}${detail ? `  (${detail})` : ''}`);
};


const grid = (w, h, res, ox, oy) => {
  const data = new Array(w * h).fill(0);
  for (let i = 0; i < w; i++) { data[i] = 100; data[(h - 1) * w + i] = 100; }
  for (let j = 0; j < h; j++) { data[j * w] = 100; data[j * w + w - 1] = 100; }
  for (let i = 0; i < 12; i++) data[i] = -1; // some unknown
  return { info: { width: w, height: h, resolution: res, origin: { position: { x: ox, y: oy, z: 0 } } }, data };
};
const tf = (parent, child, x, y, yaw = 0) => ({ transforms: [{
  header: { frame_id: parent, stamp: { sec: 1, nanosec: 0 } }, child_frame_id: child,
  transform: { translation: { x, y, z: 0 }, rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } } }] });

async function main() {
  const sessionsDir = tmpDir('sortbots-sessions-');
  spawnTracked('python3', [path.join(WEBUI_DIR, 'serve.py'), '--control', '--platform', 'sim',
                           '--port', String(PORT), '--host', '127.0.0.1'],
               { cwd: REPO_ROOT, env: { ...process.env, SORTBOTS_SESSIONS_DIR: sessionsDir,
                 // The gateway pin is saved by the real serve.py: never into data/.
                 SORTBOTS_COMMS_GATEWAY: path.join(sessionsDir, 'comms_gateway.json') } });
  // Read the body, not just .ok: an unread response left undici's parser paused, and once the page
  // outgrew its buffer the socket's end tripped an assert inside undici (node 24, 2026-11-16).
  await waitFor(async () => { const r = await fetch(`http://127.0.0.1:${PORT}/operator.html`); await r.arrayBuffer(); return r.ok; }, { what: 'serve.py' });
  const roster = (await (await fetch(`http://127.0.0.1:${PORT}/api/robots`)).json()).robots || [];
  check('roster has at least two robots', roster.length >= 2, roster.join(','));
  const [r0, r1] = roster;
  // Pick-up / drop-off are plain waypoints now (merged from the old stations).
  // The map test below places A and B; a task dispatches between those two.
  const pick = 'A', drop = 'B';

  const profile = tmpDir('sortbots-chrome-');
  const chromeBin = ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser']
    .find((b) => { try { return spawn(b, ['--version']).pid; } catch { return false; } }) || 'google-chrome';
  spawnTracked(chromeBin, ['--headless=new', `--remote-debugging-port=${CDP_PORT}`, '--enable-unsafe-swiftshader',
    '--no-first-run', '--no-default-browser-check', '--disable-gpu-sandbox', `--user-data-dir=${profile}`, 'about:blank']);
  let target;
  await waitFor(async () => {
    const list = await (await fetch(`http://127.0.0.1:${CDP_PORT}/json/list`)).json();
    target = list.find((t) => t.type === 'page'); return !!target;
  }, { what: 'headless chrome' });

  const pageErrors = [];
  const snapshotUrls = []; // every camera frame the page asked for
  // Frames go through serve.py's /api/snapshot (same origin), never web_video_server's
  // :8080 straight from the browser: 3.1.0 deadlocks with ~4 in flight (2026-11-28).
  const snapshotsViaServe = (topic) => {
    const mine = snapshotUrls.filter((u) => new URL(u).searchParams.get('topic') === topic);
    return mine.length > 0 && mine.every((u) => { const x = new URL(u); return x.port === String(PORT) && x.pathname === '/api/snapshot'; });
  };
  const page = cdp(target.webSocketDebuggerUrl, (m, cdpApi) => {
    if (m.method === 'Runtime.exceptionThrown') {
      const d = m.params.exceptionDetails; pageErrors.push(d.exception?.description || d.text); return;
    }
    if (m.method !== 'Fetch.requestPaused') return;
    const { requestId, request } = m.params;
    if (request.url.includes('roslib.min.js')) {
      return cdpApi.send('Fetch.fulfillRequest', { requestId, responseCode: 200,
        responseHeaders: [{ name: 'Content-Type', value: 'application/javascript' }],
        body: Buffer.from(ROSLIB_STUB).toString('base64') });
    }
    if (request.url.includes('/api/drive/frame')) { // a 1x1 picture: the Drive view's camera
      return cdpApi.send('Fetch.fulfillRequest', { requestId, responseCode: 200,
        responseHeaders: [{ name: 'Content-Type', value: 'image/png' }],
        body: 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNkYPhfDwAChwGA60e6kgAAAABJRU5ErkJggg==' });
    }
    if (request.url.includes('/snapshot')) snapshotUrls.push(request.url);
    if (request.url.includes('/snapshot') || request.url.includes('fonts.googleapis')) {
      return cdpApi.send('Fetch.failRequest', { requestId, errorReason: 'Failed' });
    }
    return cdpApi.send('Fetch.continueRequest', { requestId });
  });
  await page.ready;
  await page.send('Page.enable'); await page.send('Runtime.enable');
  await page.send('Fetch.enable', { patterns: [{ urlPattern: '*' }] });
  if (SCREENSHOT_DIR) fs.mkdirSync(SCREENSHOT_DIR, { recursive: true });
  const shot = async (name) => {
    if (!SCREENSHOT_DIR) return;
    const r = await page.send('Page.captureScreenshot', { format: 'png' });
    fs.writeFileSync(path.join(SCREENSHOT_DIR, `${name}.png`), Buffer.from(r.result.data, 'base64'));
  };
  const $text = (sel) => page.eval(`(document.querySelector(${JSON.stringify(sel)}) || {}).textContent || ''`);
  const visible = (sel) => page.eval(`(() => { const e = document.querySelector(${JSON.stringify(sel)}); return !!e && !e.hidden && getComputedStyle(e).display !== 'none'; })()`);
  const emit = (name, msg) => page.eval(`window.__emit(${JSON.stringify(name)}, ${JSON.stringify(msg)})`);
  const click = (sel) => page.eval(`document.querySelector(${JSON.stringify(sel)}).click()`);
  // A real pointer press/release on the map at world (x, y), optionally dragged to (x2, y2).
  const mapPointer = async (x, y, x2 = null, y2 = null) => {
    const [px, py] = await page.eval(`(() => { const r = document.getElementById('map').getBoundingClientRect(); const [a, b] = window.__operator.toPx(${x}, ${y}); return [r.left + a, r.top + b]; })()`);
    await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: px, y: py, button: 'left', clickCount: 1 });
    if (x2 !== null) {
      const [qx, qy] = await page.eval(`(() => { const r = document.getElementById('map').getBoundingClientRect(); const [a, b] = window.__operator.toPx(${x2}, ${y2}); return [r.left + a, r.top + b]; })()`);
      await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: qx, y: qy, button: 'left' });
      await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: qx, y: qy, button: 'left', clickCount: 1 });
    } else {
      await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: px, y: py, button: 'left', clickCount: 1 });
    }
    await sleep(150);
  };

  for (const vp of [{ label: '1366x768', w: 1366, h: 768 }, { label: '1920x1080', w: 1920, h: 1080 }]) {
    console.log(`\n--- ${vp.label} ---`);
    await page.send('Emulation.setDeviceMetricsOverride', { width: vp.w, height: vp.h, deviceScaleFactor: 1, mobile: false });
    await page.send('Page.navigate', { url: `http://127.0.0.1:${PORT}/operator.html` });
    await sleep(1500);

    // -- nothing running --------------------------------------------------------
    check(`${vp.label}: no session shows the empty state`, await visible('#empty') && (await $text('#empty-title')) === 'Simulation not running');
    check(`${vp.label}: header says the sim is off`, (await $text('#s-label')) === 'Sim not running', await $text('#s-label'));
    check(`${vp.label}: no mode on the session chip without a session`, (await page.eval(`document.getElementById('session-chip').dataset.mode || ''`)) === '');
    check(`${vp.label}: page does not scroll`, await page.eval(`document.documentElement.scrollWidth <= innerWidth && document.documentElement.scrollHeight <= innerHeight`));
    // Comms moved to the task bar (2026-11-20): the top bar's map controls still all fit
    check(`${vp.label}: every map control fits the top bar`,
      await page.eval(`document.getElementById('tools').getBoundingClientRect().right <= document.getElementById('mode-strip').getBoundingClientRect().right + 1`));
    if (await visible('#view-more')) {
      await click('#view-more');
      check(`${vp.label}: the view options open from the top bar`, await page.eval(`getComputedStyle(document.getElementById('view-opts')).display === 'flex'`));
      await click('#view-more');
      check(`${vp.label}: ... and close again`, await page.eval(`getComputedStyle(document.getElementById('view-opts')).display === 'none'`));
    }
    await shot(`${vp.label}-empty`);

    // -- session panel (scenarios.js, reused) ------------------------------------
    await click('#empty-test');
    await sleep(500);
    check(`${vp.label}: Run a test opens the Tests tab`, await visible('#session') && await visible('#tests-pane') && !(await visible('#launch-form')));
    await click('#sp-x');
    await sleep(200);
    await click('#empty-go');
    await sleep(800);
    check(`${vp.label}: Start simulation opens the session panel, on Launch whatever tab was last open`, await visible('#session') && await visible('#launch-form'));
    check(`${vp.label}: launch form is filled from the API`, await page.eval(`document.querySelectorAll('#lf-preset option').length > 1`));
    check(`${vp.label}: Start is wired (not disabled by a missing console)`, await page.eval(`!document.getElementById('lf-start').disabled`));
    check(`${vp.label}: with no session the panel is just the form`, await visible('#launch-form') && !(await visible('#session-pane')) && !(await visible('#lf-command')) && !(await visible('#lf-summary')));
    check(`${vp.label}: no Quick start row: the form is custom`, !(await visible('#lf-preset')) && (await page.eval(`document.getElementById('lf-preset').value`)) === '');
    await shot(`${vp.label}-session-panel`);
    await page.eval(`document.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true })); window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }))`);
    await sleep(200);
    check(`${vp.label}: Escape closes the session panel`, !(await visible('#session')));

    // -- a running fleet ------------------------------------------------------------
    await emit('/map', grid(60, 40, 0.5, -10, -10));
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
    await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await page.eval(`window.__emit('/tf', { transforms: [] })`);
    await sleep(700);
    const rows = await page.eval(`[...document.querySelectorAll('#fleet .robot')].map((r) => r.querySelector('.name').textContent)`);
    check(`${vp.label}: every roster robot is listed`, rows.length === roster.length, rows.join(','));
    check(`${vp.label}: empty state clears once robots report`, !(await visible('#empty')));
    check(`${vp.label}: mapped area is shown`, /m²/.test(await $text('#cov-n')), await $text('#cov-n'));
    const online = await $text('#n-robots');
    check(`${vp.label}: online count reflects poses`, online.startsWith('2 of'), online);
    const pose = await page.eval(`JSON.stringify(window.__operator.robots.get(${JSON.stringify(r0)}).pose)`);
    check(`${vp.label}: pose composed from /tf`, JSON.parse(pose).x === -3 && Math.abs(JSON.parse(pose).yaw - 0.5) < 1e-6, pose);

    await emit(`/${r0}/explore_status`, { data: JSON.stringify({ state: 'exploring' }) });
    await sleep(500);
    check(`${vp.label}: exploring robot is labelled`, (await page.eval(`document.querySelector('#fleet .robot .tag').textContent`)) === 'exploring');

    // -- selecting a robot --------------------------------------------------------------
    await mapPointer(4, -2); // click robot 1 on the map
    await sleep(300);
    check(`${vp.label}: clicking a robot on the map selects it`, (await page.eval(`window.__operator.robots && document.querySelector('#fleet .robot.sel .name').textContent`)) === 'Robot 1');
    check(`${vp.label}: no link out to the old dashboard`, await page.eval(`!document.querySelector('#fleet a[href^="/?robot"]')`));
    check(`${vp.label}: camera slot is in the selected card`, await page.eval(`!!document.querySelector('#fleet .robot.sel .cam')`));
    await shot(`${vp.label}-selected`);

    // -- several cards open at once --------------------------------------------------------
    await click(`#fleet .robot[data-id="${r0}"] .l1`);
    await sleep(200);
    check(`${vp.label}: a second card opens without closing the first`, (await page.eval(`document.querySelectorAll('#fleet .robot.sel').length`)) === 2);
    check(`${vp.label}: the newest card takes control`, (await page.eval(`window.__operator.selected`)) === r0 && await page.eval(`!!document.querySelector('#fleet .robot.active[data-id="${r0}"] .ctl')`));
    check(`${vp.label}: each open card has its own camera`, (await page.eval(`document.querySelectorAll('#fleet .robot.sel .cam').length`)) === 2);
    const r1Mode = await page.eval(`window.__operator.cams.get(${JSON.stringify(r1)}).mode`);
    await page.eval(`window.__operator.cams.get(${JSON.stringify(r0)}).mode = 'rgb'`); // the last pick is remembered across loads
    await click(`#fleet .robot[data-id="${r0}"] [data-cam-mode="depth"]`);
    check(`${vp.label}: the camera tile switches to depth`, await page.eval(`window.__operator.cams.get(${JSON.stringify(r0)}).mode === 'depth' && document.querySelector('#fleet .robot[data-id="${r0}"] [data-cam-mode="depth"]').classList.contains('on')`));
    await click(`#fleet .robot[data-id="${r0}"] [data-cam-mode="split"]`);
    await sleep(100);
    const panes = JSON.parse(await page.eval(`JSON.stringify([...document.querySelectorAll('#fleet .robot[data-id="${r0}"] .cam .pic')].map((p) => ({ w: p.offsetWidth, msg: p.textContent })))`));
    check(`${vp.label}: split shows the camera and the depth`, panes.length === 2 && panes.every((p) => p.w > 0), JSON.stringify(panes));
    check(`${vp.label}: split streams both feeds`, /camera/.test(panes[0].msg) && /depth/.test(panes[1].msg), JSON.stringify(panes));
    check(`${vp.label}: split polls both feeds through serve.py`, snapshotsViaServe(`/${r0}/camera/rgb`) && snapshotsViaServe(`/${r0}/camera/depth_color`), JSON.stringify(snapshotUrls.slice(-4)));
    check(`${vp.label}: split stacks them vertically`, await page.eval(`(() => { const p = [...document.querySelectorAll('#fleet .robot[data-id="${r0}"] .cam .pic')]; return p[0].offsetLeft === p[1].offsetLeft && p[0].offsetTop < p[1].offsetTop; })()`));
    await emit('/sim/world', { data: JSON.stringify({ world: 't', title: 't', props: [], actors: [], marks: [], packages: [{ id: 'pkg_0', label: 'b', size: [0.1, 0.1, 0.1], color: [0.7, 0.6, 0.4], magnet_face: '+x', z: 0, marker: 0 }] }) });
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'dock', target: [-6.5, 11.49, 1.0] }) });
    await emit(`/${r0}/packages`, { data: JSON.stringify({ w: 848, h: 480, plates: [
      { x: -6.501, y: 11.487, z: 1.0, nx: -1, ny: 0, nz: 0, conf: 0.97, px: [380, 300, 90, 60], uv: [425, 330], range_m: 0.742, age_s: 0, marker: 0 },
      { x: -6.0, y: 12.3, z: 0.8, nx: -1, ny: 0, nz: 0, conf: 0.3, px: [100, 40, 30, 20], uv: [115, 50], range_m: 2.1, age_s: 0 }] }) });
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'dock', mode: 'manipulation', target: [-6.5, 11.49, 1.0] }) });
    await emit(`/${r0}/boxes`, { data: JSON.stringify({ w: 848, h: 480, boxes: [{ x: -6.43, y: 11.487, z: 1.0, yaw: 0, size: [0.14, 0.14, 0.1], support_z: 0.95, conf: 1, px: [340, 250, 180, 150] }] }) });
    await sleep(150);
    const percSel = `#fleet .robot[data-id="${r0}"] .perc`;
    check(`${vp.label}: the panel names the manipulation state and the box geometry found`, /Manipulation/.test(await $text(`${percSel} [data-p="mode"]`)) && /-6\.430/.test(await $text(`${percSel} [data-p="box"]`)), await $text(`${percSel} dl`));
    check(`${vp.label}: the detection panel shows in a package world`, await visible(percSel));
    check(`${vp.label}: it locks the marker the pick is aiming at, and drops the colour guess`, /On target/.test(await $text(`${percSel} .ph`)) && /1 seen/.test(await $text(`${percSel} .ph`)), await $text(`${percSel} .ph`));
    check(`${vp.label}: it names the ArUco marker`, /ArUco 0/.test(await $text(`${percSel} [data-p="marker"]`)), await $text(`${percSel} [data-p="marker"]`));
    check(`${vp.label}: it spells out pixel, depth and map`, /425, 330/.test(await $text(`${percSel} [data-p="img"]`)) && /0\.742 m/.test(await $text(`${percSel} [data-p="depth"]`)) && /-6\.501/.test(await $text(`${percSel} [data-p="map"]`)), await $text(`${percSel} dl`));
    check(`${vp.label}: the plate is drawn on the camera tile in green`, await page.eval(`(() => { const c = window.__operator.cams.get(${JSON.stringify(r0)}).overlay, d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; for (let i = 0; i < d.length; i += 4) if (d[i + 1] > 150 && d[i] < 90 && d[i + 3] > 200) return true; return false; })()`));
    await emit('/sim/world', { data: JSON.stringify({ world: null, props: [], actors: [], packages: [], marks: [] }) });
    await emit('/sim/ground_truth', { data: JSON.stringify({ t: 1, wt: 1, robots: {}, actors: {}, head: { [r0]: { pan: 0.1, tilt: 0.5 } } }) });
    await sleep(100);
    const headSel = `#fleet .robot[data-id="${r0}"] .headctl`;
    check(`${vp.label}: the head sliders appear once the sim reports the head`, await visible(headSel));
    check(`${vp.label}: the head readout shows degrees and radians`, /^28\.6° · 0\.50 rad$/.test(await $text(`${headSel} [data-head-out="tilt"]`)), await $text(`${headSel} [data-head-out="tilt"]`));
    await page.eval(`(() => { const s = document.querySelector('${headSel} [data-head="tilt"]'); s.value = '0.8'; s.dispatchEvent(new Event('input', { bubbles: true })); s.dispatchEvent(new Event('change', { bubbles: true })); })()`);
    const headCmd = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r0}/head_cmd').at(-1) || null)`));
    check(`${vp.label}: moving a slider commands the head`, !!headCmd && headCmd.msg.name[1] === 'head_tilt_joint' && headCmd.msg.position[1] === 0.8 && headCmd.msg.position[0] === 0.1, JSON.stringify(headCmd));
    // Unload / Save table (2026-11-20): the arm pad's reverse of Pick. Unload opens a menu
    // (2026-11-29); with no cargo listed it offers "any box", the old one-shot Unload.
    await page.eval(`window.__published.length = 0; (() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; el.querySelector('[data-arm-act="unload"]').click(); [...el.querySelectorAll('.umenu button')].find((b) => /Any box/.test(b.textContent)).click(); el.querySelector('[data-arm-act="save_table"]').click(); })()`);
    const pickReqs = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r0}/pick_request').map((x) => JSON.parse(x.msg.data)))`));
    check(`${vp.label}: Unload (any box) and Save table send their pick requests`, JSON.stringify(pickReqs) === '[{"cmd":"unload"},{"cmd":"save_table"}]', JSON.stringify(pickReqs));
    // The cargo (2026-11-29): what the magnet holds and what's in the basket, on the robot's row
    // and over the picture; Unload lists every box, all of them, or forgets the basket.
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'HOLDING', note: 'holding', held: 6,
      cargo: [{ id: 4, spot: 0, where: 'right' }, { id: 10, spot: 1, where: 'left' }] }) });
    await sleep(150);
    check(`${vp.label}: the robot's row says what it carries`,
          /holding box 6 · basket: box 4 \(right\), box 10 \(left\)/.test(await $text(`#fleet .robot[data-id="${r0}"] .l3`)), await $text(`#fleet .robot[data-id="${r0}"] .l3`));
    const umenu = async () => JSON.parse(await page.eval(`JSON.stringify((() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; el.querySelector('[data-arm-act="unload"]').click(); const m = el.querySelector('.umenu'); return { open: !m.hidden, items: [...m.querySelectorAll('button')].map((b) => b.textContent) }; })())`));
    const um = await umenu();
    check(`${vp.label}: Unload lists all, each box (last in first), any box and forget`,
          um.open && JSON.stringify(um.items) === '["All 2","Box 10 · left","Box 4 · right","Any box","Forget basket"]', JSON.stringify(um));
    await page.eval(`window.__published.length = 0; (() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; [...el.querySelectorAll('.umenu button')].find((b) => b.textContent === 'Box 4 · right').click(); })()`);
    await umenu();
    await page.eval(`(() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; [...el.querySelectorAll('.umenu button')].find((b) => b.textContent === 'All 2').click(); })()`);
    await umenu();
    await page.eval(`(() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; [...el.querySelectorAll('.umenu button')].find((b) => b.textContent === 'Forget basket').click(); })()`);
    const unl = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r0}/pick_request').map((x) => JSON.parse(x.msg.data)))`));
    check(`${vp.label}: one box, all, and forget send their requests`,
          JSON.stringify(unl) === '[{"cmd":"unload","id":4},{"cmd":"unload","all":true},{"cmd":"cargo_clear"}]', JSON.stringify(unl));
    check(`${vp.label}: the menu closes after a choice`, await page.eval(`window.__operator.cams.get(${JSON.stringify(r0)}).el.querySelector('.umenu').hidden`));
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'IDLE', note: 'ready', held: null, cargo: [] }) });
    await sleep(150);
    check(`${vp.label}: an empty robot shows no cargo line`, !(await page.eval(`!!document.querySelector('#fleet .robot[data-id="${r0}"] .l3')`)));
    // Hand-eye samples (2026-11-29): Look, then Touch only once a look worked; the node's words
    // (the touch's error in mm) show in the menu.
    const he = (q) => page.eval(`(() => { const el = window.__operator.cams.get(${JSON.stringify(r0)}).el; ${q} })()`);
    const heReqs = async () => JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r0}/pick_request').map((x) => JSON.parse(x.msg.data).cmd))`));
    check(`${vp.label}: the ⋯ menu has Look and Touch, Touch off until a look`, await he(`return !!el.querySelector('.armmore [data-arm-act="sample_look"]') && el.querySelector('.armmore [data-arm-act="sample_touch"]').disabled;`));
    await page.eval(`window.__published.length = 0`);
    await he(`el.querySelector('[data-arm-act="sample_look"]').click();`);
    check(`${vp.label}: Look sends sample_look`, JSON.stringify(await heReqs()) === '["sample_look"]', JSON.stringify(await heReqs()));
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'STARTING', busy: true, note: 'pick and place' }) });
    check(`${vp.label}: Touch stays off while the look runs`, await he(`return el.querySelector('[data-arm-act="sample_touch"]').disabled;`));
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'FAILED', busy: false, result: 'failed', note: 'marker 3 seen in 4/10 frames: move the arm out of the way' }) });
    check(`${vp.label}: a failed look keeps Touch off and says why`, await he(`const o = el.querySelector('.heout'); return el.querySelector('[data-arm-act="sample_touch"]').disabled && !o.hidden && o.textContent.includes('4/10 frames') && o.dataset.tone === 'bad';`));
    await he(`el.querySelector('[data-arm-act="sample_look"]').click();`);
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'SAVED', busy: false, result: 'saved', note: 'LOOKED at marker 3. Put the magnet flat on the circle, then touch' }) });
    check(`${vp.label}: a good look enables Touch`, await he(`return !el.querySelector('[data-arm-act="sample_touch"]').disabled && /LOOKED at marker 3/.test(el.querySelector('.heout').textContent);`));
    await page.eval(`window.__published.length = 0`);
    await he(`el.querySelector('[data-arm-act="sample_touch"]').click();`);
    check(`${vp.label}: Touch sends sample_touch`, JSON.stringify(await heReqs()) === '["sample_touch"]', JSON.stringify(await heReqs()));
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'FAILED', busy: false, result: 'failed', note: 'the head moved 2.3 deg since the look: look again' }) });
    check(`${vp.label}: a refused touch keeps the look (Touch stays on)`, await he(`return !el.querySelector('[data-arm-act="sample_touch"]').disabled && /head moved/.test(el.querySelector('.heout').textContent);`));
    await he(`el.querySelector('[data-arm-act="sample_touch"]').click();`);
    await emit(`/${r0}/pick_status`, { data: JSON.stringify({ phase: 'SAVED', busy: false, result: 'saved', note: 'sample 4 taken (marker 3): the current model puts the magnet 6.2 mm from where the camera puts the circle' }) });
    check(`${vp.label}: a taken sample shows its error and turns Touch off`, await he(`const o = el.querySelector('.heout'); return el.querySelector('[data-arm-act="sample_touch"]').disabled && o.textContent.includes('6.2 mm') && o.dataset.tone === 'ok';`));
    // Boxes (2026-11-29): the ⋯ menu's registry editor, on the faked /api/packages. A box is
    // entered as the operator measures it, mm right / above of the magnet centre.
    await page.eval(`window.__pkgs = undefined; window.__pkgPosts = []`);
    await he(`el.querySelector('[data-arm-act="boxes"]').click();`);
    await sleep(150);
    const boxRows = () => page.eval(`[...document.querySelectorAll('#boxes-list li[data-box]')].map((l) => l.textContent.replace(/EditDelete(\\?)?$/, '')).join(' | ')`);
    const boxesText = () => page.eval(`document.querySelector('#boxes-msg').textContent`);
    const pkgPosts = async () => JSON.parse(await page.eval(`JSON.stringify(window.__pkgPosts)`));
    check(`${vp.label}: Boxes in the ⋯ menu opens the list from /api/packages`, await visible('#boxes-pop') && /box 10white35\.68 R · 47\.93 up · loc 0 \| box 4brown30\.95 R · 44\.04 up · loc 7, 5 \| box 6/.test(await boxRows()), await boxRows());
    const fill = (v) => page.eval(`(() => { const f = document.querySelector('#boxes-form').elements; for (const [k, x] of Object.entries(${JSON.stringify(v)})) f[k].value = x; document.querySelector('#boxes-form').requestSubmit(); })()`);
    await fill({ id: '60', label: '', right_mm: '1', above_mm: '1', locators: '' });
    await sleep(50);
    check(`${vp.label}: a bad marker id is refused inline, nothing posted`, /0-49/.test(await boxesText()) && (await pkgPosts()).length === 0 && await page.eval(`document.querySelector('#boxes-form [name="id"]').getAttribute('aria-invalid') === 'true'`), await boxesText());
    await fill({ id: '12', label: 'red', right_mm: '30.5', above_mm: '-2', locators: '13, 14' });
    await sleep(150);
    const added = (await pkgPosts()).at(-1);
    check(`${vp.label}: Add box posts the box in mm`, JSON.stringify(added) === JSON.stringify({ op: 'upsert', box: { id: 12, label: 'red', right_mm: 30.5, above_mm: -2, locators: [13, 14] } }), JSON.stringify(added));
    check(`${vp.label}: the new box is listed and the form cleared`, /box 12red30\.5 R · -2 up · loc 13, 14/.test(await boxRows()) && /added/.test(await boxesText()) && await page.eval(`document.querySelector('#boxes-form [name="id"]').value === ''`), await boxRows());
    await fill({ id: '15', label: '', right_mm: '1', above_mm: '1', locators: '0' });
    await sleep(150);
    check(`${vp.label}: serve.py's refusal (a marker used twice) shows inline`, /marker 0 is used twice/.test(await boxesText()) && await page.eval(`document.querySelector('#boxes-msg').classList.contains('bad')`), await boxesText());
    await page.eval(`document.querySelector('#boxes-list li[data-box="12"] [data-box-edit]').click()`);
    await sleep(50);
    check(`${vp.label}: Edit fills the form and keeps the popover open`, await visible('#boxes-pop') && await page.eval(`(() => { const f = document.querySelector('#boxes-form').elements; return f.id.value === '12' && f.right_mm.value === '30.5' && f.locators.value === '13, 14' && document.querySelector('#boxes-save').textContent === 'Save box 12'; })()`));
    await fill({ id: '20', right_mm: '31' });
    await sleep(150);
    const edited = (await pkgPosts()).at(-1);
    check(`${vp.label}: saving an edit names the box it was`, edited.was === 12 && edited.box.id === 20 && edited.box.right_mm === 31 && /box 20red31 R/.test(await boxRows()), JSON.stringify(edited));
    const nPosts = (await pkgPosts()).length;
    await page.eval(`document.querySelector('#boxes-list li[data-box="20"] [data-box-del]').click()`);
    await sleep(50);
    check(`${vp.label}: Delete asks for a second click first`, (await pkgPosts()).length === nPosts && await page.eval(`document.querySelector('#boxes-list li[data-box="20"] [data-box-del]').textContent === 'Delete?'`));
    await page.eval(`document.querySelector('#boxes-list li[data-box="20"] [data-box-del]').click()`);
    await sleep(150);
    check(`${vp.label}: the second click deletes it`, JSON.stringify((await pkgPosts()).at(-1)) === '{"op":"delete","id":20}' && !/box 20/.test(await boxRows()), await boxRows());
    await shot(`${vp.label}-boxes`);
    await page.eval(`document.body.click()`);
    check(`${vp.label}: a click outside closes Boxes`, !(await visible('#boxes-pop')));
    await click(`#fleet .robot[data-id="${r0}"] [data-cam-mode="depth"]`);
    await sleep(100);
    check(`${vp.label}: leaving split shows one picture again`, (await page.eval(`[...document.querySelectorAll('#fleet .robot[data-id="${r0}"] .cam .pic')].filter((p) => p.offsetWidth).length`)) === 1);
    check(`${vp.label}: the other card keeps its own camera mode`, await page.eval(`window.__operator.cams.get(${JSON.stringify(r1)}).mode === ${JSON.stringify(r1Mode)}`));
    // SLAM features: subscribed only while the tile's toggle is on, drawn on canvas.feat.
    const featSubs = () => page.eval(`(window.__topics['/${r0}/odom_features'] || []).length`);
    const featPx = () => page.eval(`(() => { const c = document.querySelector('#fleet .robot[data-id="${r0}"] canvas.feat'); const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 3; i < d.length; i += 4) if (d[i]) n++; return n; })()`);
    check(`${vp.label}: no feature subscription until the toggle is on`, (await featSubs()) === 0);
    await click(`#fleet .robot[data-id="${r0}"] [data-cam-features]`);
    check(`${vp.label}: the Features toggle subscribes to odom_features`, (await featSubs()) === 1 && await page.eval(`document.querySelector('#fleet .robot[data-id="${r0}"] [data-cam-features]').classList.contains('on')`));
    await emit(`/${r0}/odom_features`, { data: JSON.stringify({ w: 848, h: 480, lost: false, features: 3, matches: 2, inliers: 1, pts: [[100, 100, 12, 0], [200, 150, 12, 1], [400, 240, 12, 2]] }) });
    check(`${vp.label}: tracked features are drawn on the camera tile`, (await featPx()) > 20);
    await click(`#fleet .robot[data-id="${r0}"] [data-cam-features]`);
    check(`${vp.label}: toggling off drops the subscription and clears the overlay`, (await featSubs()) === 0 && (await featPx()) === 0);
    check(`${vp.label}: a click inside a card leaves both open`, (await page.eval(`document.querySelectorAll('#fleet .robot.sel').length`)) === 2);
    await emit(`/${r0}/odom`, { twist: { twist: { linear: { x: 0.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: Math.PI / 4 } } } });
    await emit(`/${r0}/task_status`, { data: JSON.stringify({ task_id: 'tt1', state: 'NAV_TO_GOAL', queue_depth: 1, task: { task_id: 'tt1', kind: 'goto', goto: 'Dock' }, queue: [] }) });
    await emit(`/${r0}/explore_status`, { data: JSON.stringify({ state: 'idle' }) });
    await sleep(400);
    const f0 = (k) => page.eval(`document.querySelector('#fleet .facts[data-id="${r0}"] dd[data-f="${k}"]').textContent`);
    check(`${vp.label}: the card shows position`, (await f0('pos')) === '-3.00, 2.00 m', await f0('pos'));
    check(`${vp.label}: the card shows heading`, (await f0('heading')) === '29°', await f0('heading'));
    check(`${vp.label}: the card shows speed and turn rate from odom`, (await f0('speed')) === '0.50 m/s' && (await f0('turn')) === '45°/s', `${await f0('speed')} ${await f0('turn')}`);
    const pill = await page.eval(`(() => { const r = document.querySelector('#fleet .robot[data-id="${r0}"]'); return r.querySelector('.tag').className + '|' + r.querySelector('.l2').textContent; })()`);
    check(`${vp.label}: the status pill is coloured as moving and the line names the task`, /\bpill\b.*\bmoving\b/.test(pill) && /Going to Dock/.test(pill) && /1 waiting/.test(pill), pill);
    check(`${vp.label}: no separate task tile`, await page.eval(`!document.querySelector('#fleet .tile')`));
    check(`${vp.label}: a busy robot offers Clear tasks`, await page.eval(`!!document.querySelector('#fleet .robot[data-id="${r0}"] [data-act="clear"]')`));
    await page.eval(`window.__published.length = 0`);
    await click(`#fleet .robot[data-id="${r0}"] [data-act="clear"]`);
    check(`${vp.label}: Clear tasks cancels everything on that robot`, await page.eval(`window.__published.some((x) => x.topic === '/${r0}/cancel_task' && x.msg.data === 'all')`));
    await emit(`/${r0}/task_status`, { data: JSON.stringify({ task_id: null, state: 'IDLE', queue_depth: 0, queue: [] }) });
    await sleep(300);
    check(`${vp.label}: an idle robot's pill is the idle colour`, await page.eval(`document.querySelector('#fleet .robot[data-id="${r0}"] .tag').classList.contains('idle')`));

    // -- obstacles (nodes/obstacle_detector.py) ---------------------------------------------
    // r0 sits at (-3, 2) facing 0.5 rad. One person 2 m dead ahead crossing to its right,
    // one static box; no world_frame, so velocity is in base_link like a detector without
    // odom TF would send it.
    const ahead = [-3 + 2 * Math.cos(0.5), 2 + 2 * Math.sin(0.5)];
    const obstacles = (moving) => ({ data: JSON.stringify({ stamp: 1, frame: `${r0}/base_link`, world_frame: null, floor_z: 0,
      w: 848, h: 480, count: 2, moving: moving ? 1 : 0, obstacles: [
        { track_id: 4, moving, speed_mps: 1.2, vel: [0, -1.2], centroid: [2.0, 0, 0.9], min: [1.9, -0.2, 0.1], max: [2.1, 0.2, 1.7],
          extent_m: 0.4, height_m: 1.7, range_m: 1.9, bearing_deg: 0, n: 900, uv: [380, 60, 470, 470], clipped: false, hits: 8,
          // Kalman look-ahead in the (base_link) world frame: 1.5 s of walking to the robot's right.
          pos_w: [2.0, 0], cov: [0.01, 0, 0.02], pred: [[0.5, 2.0, -0.6], [1.0, 2.0, -1.2], [1.5, 2.0, -1.8]] },
        { track_id: 2, moving: false, speed_mps: 0, vel: [0, 0], centroid: [3.0, 1.0, 0.3], min: [2.9, 0.8, 0.1], max: [3.1, 1.2, 0.5],
          extent_m: 0.4, height_m: 0.5, range_m: 3.0, bearing_deg: 18, n: 200, uv: [100, 300, 200, 400], clipped: false, hits: 30 },
      ] }) });
    // Obstacle red (#e5484d) on a canvas, optionally only within `rad` px of (cx, cy).
    const redPx = (sel, cx = null, cy = null, rad = 0) => page.eval(`(() => {
      const c = document.querySelector(${JSON.stringify(sel)});
      if (!c || !c.width) return -1;
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data, s = c.width / c.clientWidth;
      let n = 0;
      for (let y = 0; y < c.height; y++) for (let x = 0; x < c.width; x++) {
        if (${cx} !== null && Math.hypot(x / s - ${cx}, y / s - ${cy}) > ${rad}) continue;
        const i = (y * c.width + x) * 4;
        if (d[i] > 200 && d[i + 1] < 100 && d[i + 2] < 100 && d[i + 3] > 128) n++;
      }
      return n;
    })()`);
    check(`${vp.label}: no obstacle red on the map before any detection`, (await redPx('#map')) === 0);
    await emit(`/${r0}/obstacle_tracks`, obstacles(true));
    await sleep(400);
    const [ax, ay] = await page.eval(`window.__operator.toPx(${ahead[0]}, ${ahead[1]})`);
    // The marker, its 1 s velocity arrow and its label, all around the obstacle.
    const near = await redPx('#map', ax, ay, 90), all = await redPx('#map');
    // The 1.5 s look-ahead point: 1.8 m to the robot's right of the obstacle, in map.
    const pend = [ahead[0] + 1.8 * Math.sin(0.5), ahead[1] - 1.8 * Math.cos(0.5)];
    const [px, py] = await page.eval(`window.__operator.toPx(${pend[0]}, ${pend[1]})`);
    const atPred = await redPx('#map', px, py, 10);
    check(`${vp.label}: a moving obstacle is marked on the map 2 m ahead of its robot`, near > 30, `near=${near} all=${all}`);
    check(`${vp.label}: ... with its predicted path drawn out to the 1.5 s point`, atPred > 3, `atPred=${atPred}`);
    check(`${vp.label}: the card counts obstacles, moving ones and the nearest`, (await f0('obst')) === '2, 1 moving · nearest 1.9 m', await f0('obst'));
    check(`${vp.label}: the camera tile boxes the obstacles`, (await redPx(`#fleet .robot[data-id="${r0}"] canvas.obst`)) > 50);
    await emit(`/${r0}/obstacle_tracks`, obstacles(false));
    await sleep(300);
    check(`${vp.label}: static obstacles are left off the map`, (await redPx('#map')) === 0);
    check(`${vp.label}: a static-only frame still counts them on the card`, (await f0('obst')) === '2 · nearest 1.9 m', await f0('obst'));
    await emit(`/${r0}/obstacle_tracks`, obstacles(true));
    await sleep(2000); // > OBSTACLE_TTL_MS with nothing new
    check(`${vp.label}: a silent detector's markers expire from the map`, (await redPx('#map')) === 0);
    check(`${vp.label}: ... from the camera tile`, (await redPx(`#fleet .robot[data-id="${r0}"] canvas.obst`)) === 0);
    check(`${vp.label}: ... and from the card`, (await f0('obst')) === '—', await f0('obst'));
    const tfm = await page.eval(`JSON.stringify([
      window.__operator.obstaclesInMap({ obstacles: [{ track_id: 1, centroid: [1, 0, 0], min: [1, 0, 0], max: [1, 0, 0], vel: [1, 0], pred: [[1, 5, 0]], cov: [0.04, 0, 0.01] }] }, { x: 1, y: 2, yaw: Math.PI / 2 }, { x: 0, y: 0, yaw: 0 })[0],
      window.__operator.obstaclesInMap({ obstacles: [{ track_id: 1, centroid: [1, 0, 0], min: [1, 0, 0], max: [1, 0, 0], vel: [1, 0], pred: [[1, 1, 0]], cov: [0.04, 0, 0.01] }] }, { x: 1, y: 2, yaw: Math.PI / 2 }, null)[0]])`);
    const [wOdom, wBase] = JSON.parse(tfm), close = (a, b) => a.every((v, i) => Math.abs(v - b[i]) < 1e-9);
    check(`${vp.label}: obstacle positions go base_link -> map, velocity stays in its world frame`, close(wOdom.at, [1, 3]) && close(wOdom.vel, [1, 0]), tfm);
    check(`${vp.label}: velocity without a world frame is rotated like a position`, close(wBase.vel, [0, 1]), tfm);
    check(`${vp.label}: predicted points go through the world frame's pose, covariance rotates with it`,
      close(wOdom.pred[0], [1, 5, 0]) && close(wBase.pred[0], [1, 1, 3]) && close(wBase.cov, [0.01, 0, 0.04]), tfm);
    // People layer: the segmented movers (/<id>/movers), fresh then fading out by themselves.
    const mover = { data: JSON.stringify({ stamp: 1, frame: `${r0}/base_link`, cell_m: 0.1,
      movers: [{ at: [2, 0], n: 50, cells: [[1.95, -0.05], [1.95, 0.05], [2.05, -0.05], [2.05, 0.05]] }] }) };
    const mAt = [-3 + 2 * Math.cos(0.5), 2 + 2 * Math.sin(0.5)];
    await emit(`/${r0}/movers`, mover);
    await sleep(300);
    const [mx, my] = await page.eval(`window.__operator.toPx(${mAt[0]}, ${mAt[1]})`);
    check(`${vp.label}: a segmented person is marked on the map where they stand`, (await redPx('#map', mx, my, 30)) > 20);
    await click('#map-layers [data-layer="people"]');
    await sleep(200);
    check(`${vp.label}: ... and hidden with the People layer off`, (await redPx('#map')) === 0);
    await click('#map-layers [data-layer="people"]');
    await sleep(MOVER_WAIT_MS);
    check(`${vp.label}: ... and gone a few seconds after the last sighting`, (await redPx('#map')) === 0);
    const cmTopic = `/${r0}/local_costmap/costmap`, subs = () => page.eval(`(window.__topics[${JSON.stringify(cmTopic)}] || []).length`);
    check(`${vp.label}: the costmap isn't fetched while its layer is off`, (await subs()) === 0);
    await click('#map-layers [data-layer="costmap"]');
    check(`${vp.label}: the Costmap layer subscribes to the local costmap`, (await subs()) > 0);
    await click('#map-layers [data-layer="costmap"]');
    check(`${vp.label}: ... and lets go of it when switched off`, (await subs()) === 0);
    const gTopic = `/${r0}/global_costmap/costmap`, gsubs = () => page.eval(`(window.__topics[${JSON.stringify(gTopic)}] || []).length`);
    check(`${vp.label}: the whole-map costmap isn't fetched while its layer is off`, (await gsubs()) === 0);
    await click('#map-layers [data-layer="gcostmap"]');
    check(`${vp.label}: the Whole map layer subscribes to the global costmap`, (await gsubs()) > 0);
    await click('#map-layers [data-layer="gcostmap"]');
    check(`${vp.label}: ... and lets go of it when switched off`, (await gsubs()) === 0);

    // That wait also outlasted ONLINE_TTL_MS for both robots; a live one keeps sending /tf.
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
    await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await emit(`/${r0}/obstacle_tracks`, obstacles(true));
    await sleep(300);
    await shot(`${vp.label}-obstacles`);
    await shot(`${vp.label}-two-cards`);
    await click(`#fleet .robot[data-id="${r0}"] .l1`);
    await sleep(200);
    check(`${vp.label}: closing a card hands control back to the other open one`, (await page.eval(`window.__operator.selected`)) === r1 && (await page.eval(`document.querySelectorAll('#fleet .robot.sel').length`)) === 1);

    // -- scored tests: the Session panel's Tests tab, the map chip, the walkers ----------------
    // Starting and ending a run wipes the page, and the checks after this one still want this
    // fleet on screen: that wipe has its own section, 'new run'.
    await page.eval(`window.sortbotsRunStarting = window.sortbotsRunEnded = () => {}`);
    await click('#session-chip');
    await sleep(300);
    await click('#sp-tabs [data-tab="tests"]');
    await sleep(900);
    check(`${vp.label}: the session panel has a Tests tab`, await visible('#tests-pane') && !(await visible('#launch-form')));
    const cards = await page.eval(`[...document.querySelectorAll('#tp-list .tp-test')].map((c) => c.dataset.name || 'invalid')`);
    const onDisk = fs.readdirSync(path.join(REPO_ROOT, 'configs', 'tests')).filter((f) => f.endsWith('.yaml') && !/^parked: true/m.test(fs.readFileSync(path.join(REPO_ROOT, 'configs', 'tests', f), 'utf8'))).length;
    check(`${vp.label}: it lists every test case in configs/tests/ that isn't parked`, cards.length === onDisk, cards.join(','));
    check(`${vp.label}: a parked test stays off the list`, !cards.includes('pick_orientations'), cards.join(','));
    const secOf = (name) => page.eval(`document.querySelector('#tp-list .tp-test[data-name="${name}"]').closest('.tp-sec').dataset.section`);
    check(`${vp.label}: tests sit under their sections`, (await secOf('pick_block')) === 'Pick and place' && (await secOf('crossing_yield')) === 'Obstacle avoidance', await secOf('pick_block'));
    // Every section that has an unparked test on disk, and no other: was a fixed pair until the
    // Mapping tests landed (2026-11-20) and the hardcoded list went stale.
    const sectionsOnDisk = [...new Set(fs.readdirSync(path.join(REPO_ROOT, 'configs', 'tests')).filter((f) => f.endsWith('.yaml'))
      .map((f) => fs.readFileSync(path.join(REPO_ROOT, 'configs', 'tests', f), 'utf8'))
      .filter((y) => !/^parked: true/m.test(y)).map((y) => (y.match(/^section:\s*(.+?)\s*$/m) || [])[1]).filter(Boolean))].sort();
    const sectionsShown = (await page.eval(`[...document.querySelectorAll('#tp-list .tp-sec')].map((x) => x.dataset.section).join('|')`)).split('|');
    check(`${vp.label}: each section with an unparked test is listed, and only those`,
      JSON.stringify([...sectionsShown].sort()) === JSON.stringify(sectionsOnDisk), `${sectionsShown} vs ${sectionsOnDisk}`);
    check(`${vp.label}: no triangle glyphs in the list`, !/[▶▼]/.test(await $text('#tp-list')));
    check(`${vp.label}: a test is runnable here`,
      await page.eval(`(() => { const c = document.querySelector('#tp-list .tp-test[data-name="pick_block"] [data-run]'); return !!c && !c.disabled; })()`));
    const pickTitle = await $text('#tp-list .tp-test[data-name="pick_block"] .t');
    check(`${vp.label}: rows are numbered short names`, /^\d+Pick block$/.test(pickTitle), pickTitle);
    check(`${vp.label}: no time/variant line under the names`, !(await page.eval(`!!document.querySelector('#tp-list .tp-row .m')`)));
    const pickName = 'Pick block';
    check(`${vp.label}: rows start collapsed`, !(await visible('#tp-list .tp-test[data-name="pick_block"] .tp-more')));
    await click('#tp-list .tp-test[data-name="crossing_yield"] .tp-row .t');
    await sleep(100);
    const more = await $text('#tp-list .tp-test[data-name="crossing_yield"] .tp-more');
    // crossing_yield localizes on the fleet_warehouse_test library map, which is local
    // to the machines that recorded it (not in git, docs/testing.md). Without it the
    // row must say why it can't run, not what it checks; both are the page working.
    if (fs.existsSync(path.join(process.env.SORTBOTS_MAPS_DIR || path.join(REPO_ROOT, 'maps'), 'fleet_warehouse_test', 'map.json'))) {
      check(`${vp.label}: clicking a row shows what it checks`, await visible('#tp-list .tp-test[data-name="crossing_yield"] .tp-more') && /Passes when/.test(more) && /Never touches a walker/.test(more) && /at least 30% of the frames/.test(more), more.slice(0, 160));
    } else {
      check(`${vp.label}: clicking a row whose map is missing says why it can't run`, await visible('#tp-list .tp-test[data-name="crossing_yield"] .tp-more') && /Can't run here/.test(more) && /fleet_warehouse_test/.test(more), more.slice(0, 160));
    }
    await click('#tp-list .tp-test[data-name="pick_block"] .tp-disc');
    await sleep(100);
    const pickMore = await $text('#tp-list .tp-test[data-name="pick_block"] .tp-more');
    check(`${vp.label}: the chevron opens a row and says so`, await visible('#tp-list .tp-test[data-name="pick_block"] .tp-more') &&
      (await page.eval(`document.querySelector('#tp-list .tp-test[data-name="pick_block"] .tp-disc').getAttribute('aria-expanded')`)) === 'true');
    check(`${vp.label}: a row opens on one sentence, then plain pass criteria`, /^\s*The robot finds the block/.test(pickMore) && /The magnet picks the block up/.test(pickMore), pickMore.slice(0, 160));
    await shot(`${vp.label}-tests-open`);
    check(`${vp.label}: no raw checks or file paths in it`, !/configs\/tests|≥|==|success rate/.test(pickMore), pickMore);
    if (fs.existsSync(path.join(REPO_ROOT, 'webui', 'test_media', 'pick_block.gif'))) {
      check(`${vp.label}: a recorded clip loads beside it`,
        await page.eval(`(async () => { const i = document.querySelector('#tp-list .tp-test[data-name="pick_block"] .tp-clip img'); if (!i) return false; await i.decode().catch(() => {}); return i.naturalWidth > 0; })()`));
    }
    await page.eval(`(() => { const c = document.querySelector('#tp-list .tp-test[data-name="pick_block"]'); c.querySelector('[data-repeats]').value = '2'; c.querySelector('[data-run]').click(); })()`);
    await sleep(400);
    const posted = JSON.parse(await page.eval(`JSON.stringify(window.__testPosts)`));
    check(`${vp.label}: Run starts that test with the chosen repeats`, posted.length === 1 && posted[0].name === 'pick_block' && posted[0].repeats === 2, JSON.stringify(posted));
    check(`${vp.label}: ... and closes the panel to watch it on the map`, !(await visible('#session')));
    check(`${vp.label}: a chip over the map names the running test and its clock`,
      await visible('#test-chip') && (await $text('#tc-name')) === pickName && (await $text('#tc-time')) === '1:15', `${await $text('#tc-name')} ${await $text('#tc-time')}`);
    await shot(`${vp.label}-test-running`);
    await click('#tc-name');
    await sleep(500);
    check(`${vp.label}: the chip's name reopens the Tests tab`, await visible('#tests-pane') && await visible('#tp-run') && /running · 1:15/.test(await $text('#tp-run-state')));
    check(`${vp.label}: ... where Run is disabled while a test runs`,
      await page.eval(`[...document.querySelectorAll('#tp-list [data-run]')].every((b) => b.disabled)`));
    check(`${vp.label}: while a test runs, the session's own Stop gives way to Stop test`,
      await page.eval(`document.querySelector('#session .card').classList.contains('testing')`) &&
      await page.eval(`getComputedStyle(document.getElementById('session-stop')).display === 'none' && getComputedStyle(document.getElementById('sp-test-note')).display !== 'none'`));
    await page.eval(`window.__testResults = [{ dir: '20261022T190000Z_pick_block', name: 'pick_block', state: 'done', complete: true, verdict: 'FAIL', done: 1, planned: 1,
      runs: [{ ok: false, error: null, sim_s: 41.2, criteria: [{ label: 'clearance.contacts == 0', ok: false, actual: 3 }, { label: 'goals.success_rate >= 1', ok: true, actual: 1 }] }] }]`);
    await click('#sp-x');
    await click('#tc-cancel');
    await sleep(300);
    check(`${vp.label}: Stop test cancels it and the chip goes`, !(await visible('#test-chip')) && (await page.eval(`window.__testRun.exit`)) === 130);
    await sleep(300);
    const card = await $text('#result-card');
    check(`${vp.label}: a finished test opens a result card with every check`, await visible('#result-card') && /STOPPED/.test(card) &&
      /Clearance contacts = 0/.test(card) && /got 3/.test(card) && /Goals success rate ≥ 1/.test(card), card.slice(0, 200));
    check(`${vp.label}: ... marking the failed ones`, (await page.eval(`document.querySelectorAll('#rc-checks li.bad').length`)) === 1 && (await page.eval(`document.querySelectorAll('#rc-checks .ok').length`)) === 1);
    await shot(`${vp.label}-result-card`);
    await sleep(4500);
    check(`${vp.label}: ... and stays until dismissed`, await visible('#result-card'));
    await click('#rc-x');
    check(`${vp.label}: the × dismisses it`, !(await visible('#result-card')));

    await click('#session-chip');
    await sleep(900);
    check(`${vp.label}: the panel remembers the Tests tab`, await visible('#tests-pane'));
    check(`${vp.label}: no results list, and no status line once the test is over`, !(await page.eval(`!!document.getElementById('tp-results')`)) && !(await visible('#tp-run')));
    await shot(`${vp.label}-tests-tab`);
    await click('#sp-tabs [data-tab="launch"]');
    check(`${vp.label}: the Launch tab brings the form back`, await visible('#launch-form') && !(await visible('#tests-pane')));
    await click('#sp-x');

    // Walkers come from sim ground truth; one green walker at (1, 1).
    const greenNear = (x, y, rad) => page.eval(`(() => {
      const c = document.getElementById('map'), s = c.width / c.clientWidth, [cx, cy] = window.__operator.toPx(${x}, ${y});
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0;
      for (let py = 0; py < c.height; py++) for (let px = 0; px < c.width; px++) {
        if (Math.hypot(px / s - cx, py / s - cy) > ${rad}) continue;
        const i = (py * c.width + px) * 4; if (d[i + 1] > 150 && d[i] < 60 && d[i + 2] < 90) n++;
      }
      return n; })()`);
    check(`${vp.label}: no walker drawn without a sim world`, (await greenNear(1, 1, 30)) === 0);
    await emit('/sim/world', { data: JSON.stringify({ world: 'person_crossing', title: 'Person crossing', props: [],
      actors: [{ id: 'walker_1', label: 'walker', shape: 'cylinder', radius: 0.3, color: [0.1, 0.75, 0.2], path: [[-1, 1], [3, 1]], mode: 'pingpong' }] }) });
    await emit('/sim/ground_truth', { data: JSON.stringify({ wt: 4.2, running: true, actors: { walker_1: { x: 1, y: 1, yaw: 0, moving: true } } }) });
    await sleep(300);
    check(`${vp.label}: a walker is drawn at its ground-truth position`, (await greenNear(1, 1, 12)) > 40, String(await greenNear(1, 1, 12)));
    await shot(`${vp.label}-walker`);
    await sleep(3600); // > WORLD_TRUTH_TTL_MS with no ground truth
    check(`${vp.label}: walkers vanish when the sim stops sending ground truth`, (await greenNear(1, 1, 30)) === 0);

    // Packages the magnet picks up: cardboard-coloured at their ground-truth pose, green
    // while the magnet holds one (simtest/magnet.py; configs/worlds/pick_*.yaml).
    const cardboardNear = (x, y, rad) => page.eval(`(() => {
      const c = document.getElementById('map'), s = c.width / c.clientWidth, [cx, cy] = window.__operator.toPx(${x}, ${y});
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0;
      for (let py = 0; py < c.height; py++) for (let px = 0; px < c.width; px++) {
        if (Math.hypot(px / s - cx, py / s - cy) > ${rad}) continue;
        const i = (py * c.width + px) * 4;
        if (d[i] > 175 && d[i] < 210 && d[i + 1] > 135 && d[i + 1] < 170 && d[i + 2] > 92 && d[i + 2] < 130) n++;
      }
      return n; })()`);
    const packageWorld = { world: 'pick_bench', title: 'Pick bench', props: [], actors: [],
      packages: [{ id: 'pkg_0', label: 'box A', size: [0.8, 0.6, 0.12], color: [0.76, 0.6, 0.42], magnet_face: '+x', z: 0.8 }] };
    const packageTruth = (heldBy) => ({ t: 9, wt: 4.2, running: true, robots: {}, actors: {},
      packages: { pkg_0: { x: 2, y: 0, z: 0.8, yaw: 0.3, held_by: heldBy } } });
    await emit('/sim/world', { data: JSON.stringify(packageWorld) });
    await emit('/sim/ground_truth', { data: JSON.stringify(packageTruth(null)) });
    await sleep(300);
    check(`${vp.label}: a package is drawn at its ground-truth pose`, (await cardboardNear(2, 0, 16)) > 40, String(await cardboardNear(2, 0, 16)));
    check(`${vp.label}: ... and is not green while nothing holds it`, (await greenNear(2, 0, 22)) === 0, String(await greenNear(2, 0, 22)));
    await shot(`${vp.label}-package`);
    await emit('/sim/ground_truth', { data: JSON.stringify(packageTruth('robot_0')) });
    await sleep(300);
    check(`${vp.label}: ... and turns green while the magnet holds it`, (await greenNear(2, 0, 22)) > 15, String(await greenNear(2, 0, 22)));
    await emit('/sim/ground_truth', { data: JSON.stringify({ t: 10, wt: 4.3, running: true, robots: {}, actors: {} }) });
    await sleep(200);
    check(`${vp.label}: a package missing from ground truth is not drawn`, (await cardboardNear(2, 0, 30)) === 0 && (await greenNear(2, 0, 30)) === 0);
    await sleep(3400); // let the stale package world lapse (WORLD_TRUTH_TTL_MS) before the checks below
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); // that wait outlasted ONLINE_TTL_MS
    await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));

    // -- waypoints ------------------------------------------------------------------------
    await page.eval(`document.querySelector('#wp-add').click()`);   // the task bar's Add (2026-11-20)
    await mapPointer(1, 1);
    await mapPointer(-5, -5, -5, -2); // dragged: heading along +y
    const wps = await page.eval(`JSON.stringify(window.__navWps)`);
    const parsed = JSON.parse(wps);
    check(`${vp.label}: waypoint tool adds named waypoints`, parsed.length === 2 && parsed[0].name === 'A' && parsed[1].name === 'B', wps);
    check(`${vp.label}: a dragged waypoint takes its heading`, Math.abs(parsed[1].yaw - Math.PI / 2) < 0.1 && parsed[0].yaw === 0, `yaw ${parsed[1]?.yaw}`);
    check(`${vp.label}: waypoints are listed`, (await page.eval(`document.querySelectorAll('#wps .wp').length`)) === 2);

    // -- sending a robot ----------------------------------------------------------------------
    await page.eval(`window.__ops.length = 0`);
    await click('#wps [data-go="A"]');
    let ops = await page.eval(`JSON.stringify(window.__ops)`);
    const sent = JSON.parse(ops);
    check(`${vp.label}: a waypoint chip sends the selected robot`, sent.length === 1 && sent[0].op === 'send_action_goal' &&
          sent[0].action === `/${r1}/navigate_to_pose` && sent[0].args.pose.header.frame_id === 'map', ops.slice(0, 160));
    await sleep(300);
    const rowGoing = await page.eval(`document.querySelector('#fleet .robot.sel .l2').textContent`);
    check(`${vp.label}: the robot row says where it is going`, /Going to A/.test(rowGoing), rowGoing);
    // -- drag a robot to send it (no send tool) ---------------------------------------------------
    check(`${vp.label}: there is no send tool any more`, await page.eval(`!document.querySelector('#tools [data-t="goto"]')`));
    await page.eval(`document.querySelector('#tools [data-t="select"]').click()`);
    const goals = async () => JSON.parse(await page.eval(`JSON.stringify(window.__ops.filter((o) => o.op === 'send_action_goal'))`));
    const at = (x, y) => page.eval(`(() => { const r = document.getElementById('map').getBoundingClientRect(); const [a, b] = window.__operator.toPx(${x}, ${y}); return [r.left + a, r.top + b]; })()`);
    const mouse = (type, [x, y]) => page.send('Input.dispatchMouseEvent', { type, x, y, button: 'left', clickCount: 1 });
    await page.eval(`window.__ops.length = 0`);
    await mouse('mousePressed', await at(4, -2)); // r1
    await mouse('mouseMoved', await at(3, 1));
    await mouse('mouseMoved', await at(2, 4));
    const mid = JSON.parse(await page.eval(`JSON.stringify(window.__operator.drag)`));
    check(`${vp.label}: dragging a robot previews the send`, !!mid && mid.id === r1 && Math.abs(mid.wx - 2) < 0.1 && Math.abs(mid.wy - 4) < 0.1, JSON.stringify(mid));
    check(`${vp.label}: ... and sends nothing until it is dropped`, (await goals()).length === 0);
    await shot(`${vp.label}-drag-send`);
    await mouse('mouseReleased', await at(2, 4));
    await sleep(150);
    let g = await goals();
    const sp = g[0]?.args?.pose?.pose, gyaw = sp ? 2 * Math.atan2(sp.orientation.z, sp.orientation.w) : NaN;
    check(`${vp.label}: dropping it sends that robot there`, g.length === 1 && g[0].action === `/${r1}/navigate_to_pose` &&
          Math.abs(sp.position.x - 2) < 0.1 && Math.abs(sp.position.y - 4) < 0.1, JSON.stringify(sp?.position));
    check(`${vp.label}: ... arriving facing the way it travelled`, Math.abs(gyaw - Math.atan2(6, -2)) < 0.05, `yaw ${gyaw}`);
    check(`${vp.label}: a drag-send leaves the view where it was (no pan)`, await page.eval(`!window.__operator.drag`));

    await page.eval(`window.__ops.length = 0`);
    await mapPointer(4, -2, -5, -5); // onto pin B
    g = await goals();
    const bp = g[0]?.args?.pose?.pose, byaw = bp ? 2 * Math.atan2(bp.orientation.z, bp.orientation.w) : NaN;
    check(`${vp.label}: dropping on a pin sends it to that waypoint, with the pin's heading`, g.length === 1 &&
          Math.abs(bp.position.x + 5) < 1e-6 && Math.abs(bp.position.y + 5) < 1e-6 && Math.abs(byaw - Math.PI / 2) < 0.1, JSON.stringify(bp));
    check(`${vp.label}: ... and names it`, /Going to B/.test(await page.eval(`document.querySelector('#fleet .robot[data-id="${r1}"] .l2').textContent`)));

    await page.eval(`window.__ops.length = 0`);
    const openBefore = await page.eval(`[...window.__operator.open].join()`);
    await mapPointer(-3, 2, -1, 0); // r0, whose card isn't the selected one
    g = await goals();
    check(`${vp.label}: any robot can be dragged, not just the selected one`, g.length === 1 && g[0].action === `/${r0}/navigate_to_pose`, g[0]?.action);
    check(`${vp.label}: ... without opening or closing cards`, (await page.eval(`[...window.__operator.open].join()`)) === openBefore);

    await page.eval(`window.__ops.length = 0`);
    const [r1x, r1y] = await at(4, -2); // a real drag (> 6 px) that ends back on the robot (< 16 px)
    await mouse('mousePressed', [r1x, r1y]);
    await mouse('mouseMoved', [r1x + 10, r1y]);
    await mouse('mouseReleased', [r1x + 10, r1y]);
    await sleep(150);
    check(`${vp.label}: dropping a robot back on itself sends nothing`, (await goals()).length === 0);

    await mouse('mousePressed', await at(4, -2));
    await mouse('mouseMoved', await at(0, 3));
    await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }))`);
    await mouse('mouseReleased', await at(0, 3));
    await sleep(150);
    check(`${vp.label}: Escape abandons a drag-send`, (await goals()).length === 0 && await page.eval(`!window.__operator.drag`));

    const vc = await page.eval(`JSON.stringify([window.__operator.view.cx, window.__operator.view.cy])`);
    await mapPointer(0, 3, 1, 4); // empty map
    check(`${vp.label}: dragging empty map still pans`, (await page.eval(`JSON.stringify([window.__operator.view.cx, window.__operator.view.cy])`)) !== vc && (await goals()).length === 0);
    check(`${vp.label}: no instruction text over the map; the select tool's tooltip teaches the drag`,
      !(await page.eval(`!!document.getElementById('hint')`)) && /Drag a robot/.test(await page.eval(`document.querySelector('#tools [data-t="select"]').title`)));
    check(`${vp.label}: map tools, mapped area and the test chip sit in the top bar`,
      await page.eval(`['tools', 'coverage', 'test-chip'].every((id) => document.getElementById(id).closest('header'))`));

    // -- tasks --------------------------------------------------------------------------------------
    // A dispatch carries each leg as the waypoint's pose, not its name (f1a46c7): the robot's
    // own waypoint file doesn't hold the hub's waypoints. Coordinates come from the map clicks
    // above, so they're compared loosely.
    const WP_POSE = { A: { x: 1, y: 1, yaw: 0 }, B: { x: -5, y: -5, yaw: Math.PI / 2 } };
    const isLeg = (leg, name) => !!leg && typeof leg === 'object' && leg.name === name &&
      ['x', 'y', 'yaw'].every((k) => Math.abs(leg[k] - WP_POSE[name][k]) < 1e-3);
    // A and B are both still placed here (deletion is exercised after the demo
    // fan-out below, which needs both waypoints to resolve its task pairs).
    await page.eval(`document.getElementById('newtask').open = true; document.querySelector('#nt-kind [data-k="pick"]').click()`);
    check(`${vp.label}: Pick & drop shows the pick-up form`, await visible('#task-form') && !(await visible('#move-form')));
    await page.eval(`document.getElementById('nt-who').value = ${JSON.stringify(r1)}; document.getElementById('nt-from').value = ${JSON.stringify(pick)}; document.getElementById('nt-to').value = ${JSON.stringify(drop)}`);
    await page.eval(`window.__published.length = 0; document.getElementById('task-form').requestSubmit()`);
    const pub = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
    const disp = pub.find((p) => p.topic === `/${r1}/dispatch_task`);
    const payload = disp && JSON.parse(disp.msg.data);
    check(`${vp.label}: adding a task dispatches it to the chosen robot`, !!payload && isLeg(payload.pickup, pick) && isLeg(payload.dropoff, drop) && !!payload.task_id, JSON.stringify(payload));
    check(`${vp.label}: the new task waits in the list`, /waiting/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 80));
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: payload.task_id, state: 'NAV_TO_PICKUP', queue_depth: 0 }) });
    await sleep(200);
    check(`${vp.label}: task status moves it to en route`, /en route/.test(await $text('#tasks')));
    const rowTask = await page.eval(`document.querySelector('#fleet .robot.sel .l2').textContent`);
    check(`${vp.label}: the robot row follows its task`, /Heading to pick-up/.test(rowTask), rowTask);
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: payload.task_id, state: 'DONE', queue_depth: 0 }) });
    await sleep(200);
    check(`${vp.label}: DONE finishes the task`, /done/.test(await $text('#tasks')));
    await shot(`${vp.label}-fleet`);

    // A package task (2026-11-29): a Box makes the dispatch carry its marker; the row shows the
    // box, the step under way, and a failure's couple of words with the reason as its tooltip.
    await page.eval(`document.getElementById('newtask').open = false; document.getElementById('newtask').open = true`);
    await sleep(200);
    const boxOpts = await page.eval(`[...document.querySelectorAll('#nt-box option')].map((o) => o.value).join(',')`);
    check(`${vp.label}: the Box menu lists the registry's boxes`, boxOpts === ',10,4,6', boxOpts);
    await page.eval(`document.getElementById('nt-who').value = ${JSON.stringify(r1)}; document.getElementById('nt-from').value = ${JSON.stringify(pick)}; document.getElementById('nt-to').value = ${JSON.stringify(drop)}; document.getElementById('nt-box').value = '10'`);
    await page.eval(`window.__published.length = 0; document.getElementById('task-form').requestSubmit()`);
    const pkgDisp = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r1}/dispatch_task').map((x) => JSON.parse(x.msg.data)))`));
    check(`${vp.label}: a task with a box dispatches its marker`, pkgDisp.length === 1 && pkgDisp[0].marker === 10 && isLeg(pkgDisp[0].pickup, pick) && isLeg(pkgDisp[0].dropoff, drop), JSON.stringify(pkgDisp));
    const pid = pkgDisp[0] && pkgDisp[0].task_id;
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: pid, state: 'PICKING', step: 'survey', queue_depth: 0, task: { task_id: pid, kind: 'pickup', pickup: pick, dropoff: drop, package: '10', marker: 10 } }) });
    await sleep(200);
    check(`${vp.label}: a package task's row shows its box and step`, /box 10/.test(await $text('#tasks')) && /surveying/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 160));
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: pid, state: 'FAILED', step: 'survey', brief: 'goal blocked', reason: 'nav to the pick-up aborted (error 206)', queue_depth: 0, task: { task_id: pid, kind: 'pickup', pickup: pick, dropoff: drop, marker: 10 } }) });
    await sleep(200);
    const failRow = await page.eval(`(() => { const r = [...document.querySelectorAll('#tasks .tk')].find((x) => /box 10/.test(x.textContent)); const t2 = r && r.querySelector('.t2'); return t2 ? t2.textContent + '|' + t2.title : ''; })()`);
    check(`${vp.label}: a failed task says why in a couple of words`, failRow === 'goal blocked|nav to the pick-up aborted (error 206)', failRow);
    await page.eval(`document.getElementById('nt-box').value = ''`);

    // -- demo ----------------------------------------------------------------------------------------------
    // configs/demo_tasks.yaml (served live by serve.py) is one list, queued all at once so
    // the robots run in parallel. Its waypoint names are the warehouse map's, so swap
    // those in for the duration.
    const demo = (await (await fetch(`http://127.0.0.1:${PORT}/api/demo_tasks`)).json()).tasks || [];
    check(`${vp.label}: the demo covers more than one robot`, new Set(demo.map((t) => t.robot)).size >= 2, `${demo.length} tasks`);
    const savedWps = await page.eval(`JSON.stringify(window.__navWps)`);
    const demoNames = [...new Set(demo.flatMap((t) => [t.goto, t.pickup, t.dropoff]).filter(Boolean))];
    await page.eval(`window.__navWps = ${JSON.stringify(demoNames.map((name, i) => ({ name, x: i, y: 1, yaw: 0 })))}; window.__operator.loadWaypoints()`);
    await sleep(200);
    await page.eval(`window.__published.length = 0`);
    await click('#tk-demo');
    await sleep(300);
    const dem = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).filter((x) => /\/dispatch_task$/.test(x.topic));
    check(`${vp.label}: Run demo queues every task at once`, dem.length === demo.length, `${dem.length}/${demo.length}`);
    check(`${vp.label}: each demo task goes to the robot it names, in order`, dem.every((x, i) => x.topic === `/${demo[i].robot}/dispatch_task`), dem.map((x) => x.topic).join(','));
    check(`${vp.label}: the banner counts the demo's tasks`, (await $text('#demo-status')) === `Demo running: ${demo.length} of ${demo.length} tasks left` && (await $text('#tk-demo')) === 'Stop demo', await $text('#demo-status'));
    const ids = dem.map((x) => [x.topic.split('/')[1], JSON.parse(x.msg.data).task_id]);
    await emit(`/${ids[0][0]}/task_status`, { data: JSON.stringify({ task_id: ids[0][1], state: 'DONE', queue_depth: 0 }) });
    await sleep(200);
    check(`${vp.label}: the banner counts down as tasks finish`, (await $text('#demo-status')).startsWith(`Demo running: ${demo.length - 1} of`), await $text('#demo-status'));
    await page.eval(`window.__published.length = 0`);
    await click('#tk-demo');
    const cancels = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).filter((x) => /\/cancel_task$/.test(x.topic) && x.msg.data === 'all');
    check(`${vp.label}: Stop demo cancels every robot it used`, new Set(cancels.map((x) => x.topic)).size === new Set(demo.map((t) => t.robot)).size, cancels.map((x) => x.topic).join(','));
    check(`${vp.label}: stopping clears the demo status`, !(await visible('#demo-status')) && (await $text('#tk-demo')) === 'Run demo');
    await page.eval(`window.__navWps = ${savedWps}; window.__operator.loadWaypoints()`);
    await sleep(200);
    // The demo checks outlast ONLINE_TTL_MS; refresh the poses so the robots are live again.
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
    await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));

    // -- move queue ----------------------------------------------------------------------------------------
    // Build a route A, B, A -> reorder -> drop one, then queue it: one goto task per stop,
    // all on the chosen robot, in route order.
    const pickStop = (name) => page.eval(`(() => { const s = document.getElementById('mv-add'); s.value = ${JSON.stringify(name)}; s.dispatchEvent(new Event('change')); })()`);
    const stops = () => page.eval(`[...document.querySelectorAll('#mv-stops li span')].map((x) => x.textContent).join(',')`);
    await page.eval(`document.querySelector('#nt-kind [data-k="moves"]').click(); document.getElementById('nt-who').value = ${JSON.stringify(r1)}`);
    check(`${vp.label}: Moves is the default kind`, await visible('#move-form') && !(await visible('#task-form')));
    await pickStop('A'); await pickStop('B'); await pickStop('A');
    check(`${vp.label}: picking waypoints builds a route`, (await stops()) === 'A,B,A', await stops());
    check(`${vp.label}: the picker resets after each stop`, (await page.eval(`document.getElementById('mv-add').value`)) === '');
    await click('#mv-stops [data-up="1"]');
    check(`${vp.label}: a stop can move earlier`, (await stops()) === 'B,A,A', await stops());
    await click('#mv-stops [data-rm="2"]');
    check(`${vp.label}: a stop can be removed`, (await stops()) === 'B,A', await stops());
    check(`${vp.label}: the button counts the moves`, (await $text('#mv-go')) === 'Queue 2 moves', await $text('#mv-go'));
    await page.eval(`window.__published.length = 0; document.getElementById('move-form').requestSubmit()`);
    const moves = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).filter((x) => /\/dispatch_task$/.test(x.topic));
    const mp = moves.map((x) => JSON.parse(x.msg.data));
    check(`${vp.label}: a route queues one goto per stop, in order, on one robot`,
          mp.length === 2 && isLeg(mp[0].goto, 'B') && isLeg(mp[1].goto, 'A') && moves.every((x) => x.topic === `/${r1}/dispatch_task`) && mp.every((x) => x.task_id), JSON.stringify(mp));
    check(`${vp.label}: queueing clears the route`, (await page.eval(`document.querySelectorAll('#mv-stops li:not(.empty)').length`)) === 0);
    check(`${vp.label}: queued moves are listed`, /Go to B/.test(await $text('#tasks')) && /Go to A/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 120));

    // task_manager's status: B running, A waiting, plus a task queued from elsewhere.
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: mp[0].task_id, state: 'NAV_TO_GOAL', queue_depth: 2,
      task: { task_id: mp[0].task_id, kind: 'goto', goto: 'B' },
      queue: [{ task_id: mp[1].task_id, kind: 'goto', goto: 'A' }, { task_id: 'ext1', kind: 'pickup', pickup: 'A', dropoff: 'B' }] }) });
    await sleep(200);
    const l2now = await page.eval(`[...document.querySelectorAll('#fleet .robot.sel')].map((e) => e.dataset.id + ":" + e.querySelector(".l2").textContent).join("|")`);
    check(`${vp.label}: the robot row names the move's destination`, /Going to B/.test(l2now), l2now);
    check(`${vp.label}: a task queued elsewhere shows up from the status queue`, await page.eval(`window.__operator.tasks.some((t) => t.id === 'ext1' && t.state === 'QUEUED' && t.pickup === 'A')`));
    await page.eval(`window.__published.length = 0`);
    await click(`#tasks [data-cancel="${mp[1].task_id}"]`);
    const cancel = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).find((x) => x.topic === `/${r1}/cancel_task`);
    check(`${vp.label}: cancelling a waiting task publishes its id`, !!cancel && cancel.msg.data === mp[1].task_id, JSON.stringify(cancel));
    check(`${vp.label}: the cancelled task reads as cancelled`, await page.eval(`window.__operator.tasks.find((t) => t.id === ${JSON.stringify(mp[1].task_id)}).state === 'CANCELLED'`));
    check(`${vp.label}: finished tasks have no cancel button`, !(await page.eval(`!!document.querySelector('#tasks [data-cancel="${mp[1].task_id}"]')`)));
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: null, state: 'IDLE', queue_depth: 0, queue: [], rejected: { task_id: 'ext1', reason: "unknown waypoint 'Z'" } }) });
    await sleep(200);
    check(`${vp.label}: a rejected task is marked failed`, await page.eval(`window.__operator.tasks.find((t) => t.id === 'ext1').state === 'FAILED'`));

    // -- Drop tool (2026-11-28): set the carried package down on a table clicked on the map ------
    const realSurf = await (await fetch(`http://127.0.0.1:${PORT}/api/surface_classes`)).json();
    check(`${vp.label}: serve.py lists the segmenter's surface classes`, Array.isArray(realSurf.classes) && realSurf.classes.includes('table'), JSON.stringify(realSurf));
    await page.eval(`window.__operator.select(${JSON.stringify(r1)}); window.__fakeSurfaces = { classes: ['table', 'shelf'] }`);
    await click('#tools [data-t="drop"]'); await sleep(200);
    check(`${vp.label}: Drop is a map tool`, await page.eval(`window.__operator.tool === 'drop' && document.querySelector('#tools [data-t="drop"]').classList.contains('active')`));
    await mapPointer(1.5, -3);
    const dropOpts = await page.eval(`[...document.querySelectorAll('#drop-cls option')].map((o) => o.value).join(',')`);
    check(`${vp.label}: clicking the map opens the drop confirm`, await visible('#drop-pop'), JSON.stringify(await page.eval(`window.__operator.dropAt`)));
    check(`${vp.label}: ... its classes come from /api/surface_classes`, dropOpts === 'table,shelf', dropOpts);
    check(`${vp.label}: ... two classes are a choice, so the row shows`, !(await page.eval(`document.getElementById('drop-cls').closest('label').hidden`)));
    check(`${vp.label}: ... and it sends nothing before the confirm`, !(await page.eval(`JSON.stringify(window.__published)`)).includes('"drop"'));
    await shot(`${vp.label}-drop-confirm`);
    await page.eval(`window.__published.length = 0; document.getElementById('drop-cls').value = 'shelf'`);
    await click('#drop-go'); await sleep(150);
    const dropPub = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).filter((x) => /\/dispatch_task$/.test(x.topic));
    const dp = dropPub[0] && JSON.parse(dropPub[0].msg.data);
    check(`${vp.label}: Drop publishes {task_id, drop: {x, y, cls}} on the robot's dispatch_task`,
          dropPub.length === 1 && dropPub[0].topic === `/${r1}/dispatch_task` && typeof dp.task_id === 'string' && dp.task_id.length > 0 &&
          Math.abs(dp.drop.x - 1.5) < 0.1 && Math.abs(dp.drop.y + 3) < 0.1 && dp.drop.cls === 'shelf' &&
          JSON.stringify(Object.keys(dp).sort()) === '["drop","task_id"]' && JSON.stringify(Object.keys(dp.drop).sort()) === '["cls","x","y"]', JSON.stringify(dp));
    check(`${vp.label}: ... the confirm closes, back to Drive (one package, one drop)`, !(await visible('#drop-pop')) && (await page.eval(`window.__operator.dropAt`)) === null
          && (await page.eval(`window.__operator.tool`)) === 'select');
    check(`${vp.label}: ... and the drop is listed with its surface`, /Drop on shelf \(1\.5, -3\.0\)/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 160));
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: dp.task_id, state: 'NAV_TO_DROPOFF', queue_depth: 0,
      task: { task_id: dp.task_id, kind: 'drop', drop: dp.drop }, queue: [] }) });
    await sleep(200);
    const dropRow = await page.eval(`document.querySelector('#fleet .robot[data-id="${r1}"] .l2').textContent`);
    check(`${vp.label}: task_manager's drop summary reads sensibly on the robot row`, /Drop on shelf/.test(dropRow), dropRow);
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: dp.task_id, state: 'DONE', queue_depth: 0, queue: [] }) });
    await sleep(200);
    check(`${vp.label}: ... and finishes like any task`, await page.eval(`window.__operator.tasks.find((t) => t.id === ${JSON.stringify(dp.task_id)}).state === 'DONE'`));
    // Esc closes the confirm, then the mode; the button toggles it off; an empty answer falls back to table.
    await page.eval(`window.__fakeSurfaces = { classes: [] }`);
    await click('#tools [data-t="drop"]'); await sleep(250);
    check(`${vp.label}: an empty class list falls back to table`, (await page.eval(`[...document.querySelectorAll('#drop-cls option')].map((o) => o.value).join(',')`)) === 'table');
    check(`${vp.label}: one class is no choice, so its row is hidden`, await page.eval(`document.getElementById('drop-cls').closest('label').hidden`));
    await mapPointer(1.5, -3);
    const esc = () => page.eval(`document.body.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true }))`);
    await esc(); await sleep(100);
    check(`${vp.label}: Esc closes the drop confirm, keeping the tool`, !(await visible('#drop-pop')) && (await page.eval(`window.__operator.tool`)) === 'drop');
    await esc(); await sleep(100);
    check(`${vp.label}: ... and a second Esc leaves Drop`, (await page.eval(`window.__operator.tool`)) === 'select');
    await click('#tools [data-t="drop"]'); await sleep(100);
    check(`${vp.label}: the button turns Drop on`, (await page.eval(`window.__operator.tool`)) === 'drop');
    await click('#tools [data-t="drop"]'); await sleep(100);
    check(`${vp.label}: clicking Drop again cancels the mode`, (await page.eval(`window.__operator.tool`)) === 'select');
    check(`${vp.label}: Drop never sent a nav goal of its own`, !(await page.eval(`window.__ops.some((o) => o.op === 'send_action_goal' && JSON.stringify(o.args).includes('1.5'))`)));
    await page.eval(`window.__fakeSurfaces = null`);

    // -- fleet auction board ------------------------------------------------------------------------
    // nodes/fleet_tasks.py --gateway's /fleet/task_board: liveness by the fleet's own
    // rule, battery, who holds which task, latched alarms. Without one the page is
    // exactly the pre-auction page; with one, "Any robot" goes to the auction.
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
    await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await sleep(300);
    const autoLabel = () => page.eval(`document.querySelector('#nt-who option[value="auto"]').textContent`);
    check(`${vp.label}: with no fleet board, auto means any free robot`, (await autoLabel()) === 'Any free robot', await autoLabel());
    check(`${vp.label}: with no fleet board there is no alarm chip`, !(await visible('#alarms')));
    const fboard = (tasks, alarms = [], r0alive = true) => ({ data: JSON.stringify({ t: 100.0,
      robots: [{ id: r0, alive: r0alive, last_heard_s: r0alive ? 0.2 : 9.0, battery_pct: 14.0, mode: 'idle', owned: [], carrying: [] },
               { id: r1, alive: true, last_heard_s: 0.1, battery_pct: 81.5, mode: 'nav', owned: [], carrying: [] }],
      tasks, alarms }) });
    await emit('/fleet/task_board', fboard([], [
      { id: 1, kind: 'robot_silent', robot: r0, task_id: null, t: 95.0, active: true, acked: false, text: `${r0} silent for 6 s` },
      { id: 2, kind: 'lease_expired', robot: r0, task_id: 9, t: 60.0, active: false, acked: false, text: 'task 9: lease expired, re-auctioned' }], false));
    await sleep(400);
    const rowOf = (id) => page.eval(`(() => { const e = document.querySelector('#fleet .robot[data-id="${id}"]'); return e ? e.querySelector('.l1').textContent + ' | ' + e.querySelector('.l2').textContent : ''; })()`);
    check(`${vp.label}: a robot the fleet calls silent reads silent`, /silent/.test(await rowOf(r0)) && /fleet radio/.test(await rowOf(r0)), await rowOf(r0));
    check(`${vp.label}: robot rows show battery from the board`, /14%/.test(await rowOf(r0)) && /82%/.test(await rowOf(r1)), `${await rowOf(r0)} / ${await rowOf(r1)}`);
    check(`${vp.label}: a battery under the reserve is flagged`, await page.eval(`!!document.querySelector('#fleet .robot[data-id="${r0}"] .batt.low') && !document.querySelector('#fleet .robot[data-id="${r1}"] .batt.low')`));
    check(`${vp.label}: the alarm chip counts active alarms`, (await visible('#alarms')) && (await $text('#alarms-label')) === '1 alarm' && await page.eval(`document.getElementById('alarms').classList.contains('on')`), await $text('#alarms-label'));
    await click('#alarms'); await sleep(150);
    check(`${vp.label}: the alarm list puts the active one first`, (await page.eval(`[...document.querySelectorAll('#alarm-list .al')].map((e) => e.dataset.alarm).join(',')`)) === '1,2');
    await page.eval(`window.__published.length = 0`);
    await click('#alarm-list [data-ack="2"]');
    const ack = JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).find((x) => x.topic === '/fleet/alarm_ack');
    check(`${vp.label}: acknowledging publishes the alarm id`, !!ack && JSON.parse(ack.msg.data).id === 2, JSON.stringify(ack));
    await page.eval(`document.getElementById('tasks').dispatchEvent(new PointerEvent('pointerdown', { bubbles: true }))`); await sleep(100);
    check(`${vp.label}: clicking elsewhere closes the alarm list`, !(await visible('#alarm-pop')));
    await shot(`${vp.label}-fleet-alarms`);

    check(`${vp.label}: with the fleet up, auto means the auction`, (await autoLabel()) === 'Any robot (fleet auction)', await autoLabel());
    await page.eval(`document.getElementById('newtask').open = true; document.querySelector('#nt-kind [data-k="pick"]').click()`);
    await page.eval(`document.getElementById('nt-who').value = 'auto'; document.getElementById('nt-from').value = 'A'; document.getElementById('nt-to').value = 'B'`);
    await page.eval(`window.__published.length = 0; document.getElementById('task-form').requestSubmit()`);
    const fpub = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
    const req = fpub.find((x) => x.topic === '/fleet/task_request');
    check(`${vp.label}: an auto pick & drop is requested from the fleet, not dispatched`,
          !!req && JSON.parse(req.msg.data).pickup === 'A' && JSON.parse(req.msg.data).dropoff === 'B' && !fpub.some((x) => /dispatch_task$/.test(x.topic)), JSON.stringify(fpub));
    check(`${vp.label}: the request waits as sent to the fleet`, /sent to the fleet/.test(await $text('#tasks')) && /bidding/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 160));
    await emit('/fleet/task_board', fboard([{ task_id: 4242, pickup: 'A', dropoff: 'B', state: 'bidding', owner: null, committed: false, age_s: 0.5 }]));
    await sleep(200);
    check(`${vp.label}: the board names the pending row`, await page.eval(`window.__operator.tasks.some((t) => t.id === 'fleet-4242' && t.state === 'BIDDING' && !t.pending) && !window.__operator.tasks.some((t) => t.pending)`));
    check(`${vp.label}: an unclaimed fleet task belongs to the fleet`, await page.eval(`[...document.querySelectorAll('#tasks .tk')].some((e) => /fleet-4242/.test(e.textContent) && e.querySelector('.who').textContent === 'Fleet')`));
    await emit('/fleet/task_board', fboard([{ task_id: 4242, pickup: 'A', dropoff: 'B', state: 'claimed', owner: r1, committed: false, age_s: 2.0 }]));
    await sleep(200);
    check(`${vp.label}: a claim assigns it to the winner`, await page.eval(`(() => { const t = window.__operator.tasks.find((t) => t.id === 'fleet-4242'); return t.state === 'CLAIMED' && t.robot === ${JSON.stringify(r1)}; })()`));
    await emit(`/${r1}/task_status`, { data: JSON.stringify({ task_id: 'fleet-4242', state: 'NAV_TO_DROPOFF', queue_depth: 0, queue: [],
      task: { task_id: 'fleet-4242', kind: 'pickup', pickup: 'A', dropoff: 'B' } }) });
    await emit('/fleet/task_board', fboard([{ task_id: 4242, pickup: 'A', dropoff: 'B', state: 'claimed', owner: r1, committed: true, age_s: 9.0 }]));
    await sleep(200);
    check(`${vp.label}: the winner's own status takes over, loaded once committed`, await page.eval(`window.__operator.tasks.find((t) => t.id === 'fleet-4242').state === 'NAV_TO_DROPOFF'`) && /fleet-4242 · loaded/.test(await $text('#tasks')), (await $text('#tasks')).slice(0, 200));
    await page.eval(`window.__published.length = 0`);
    await click('#tasks [data-cancel="fleet-4242"]');
    const fpub2 = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
    const fc = fpub2.find((x) => x.topic === '/fleet/task_cancel');
    check(`${vp.label}: cancelling a fleet task withdraws it at the gateway`, !!fc && JSON.parse(fc.msg.data).task_id === 4242 && !fpub2.some((x) => /\/cancel_task$/.test(x.topic)), JSON.stringify(fpub2));
    await emit('/fleet/task_board', fboard([{ task_id: 4242, pickup: 'A', dropoff: 'B', state: 'cancelled', owner: r1, committed: true, age_s: 10.0 }]));
    await sleep(200);
    check(`${vp.label}: the board's cancel finishes the row`, await page.eval(`window.__operator.tasks.find((t) => t.id === 'fleet-4242').state === 'CANCELLED'`));
    await emit('/fleet/task_board', fboard([]));   // leave a quiet, healthy fleet for what follows
    await sleep(200);
    check(`${vp.label}: no alarms, no chip`, !(await visible('#alarms')));

    // -- renaming a waypoint ------------------------------------------------------------------------------
    await pickStop('B'); // a draft stop follows the rename
    await click('#wps [data-ren="B"]');
    check(`${vp.label}: the pencil turns the chip into a text field`, await page.eval(`document.activeElement.tagName === 'INPUT' && document.activeElement.value === 'B'`));
    await page.eval(`(() => { const i = document.activeElement; i.value = 'A'; i.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true })); })()`);
    await sleep(100);
    check(`${vp.label}: a duplicate name is refused`, (await page.eval(`window.__navWps.map((w) => w.name).join(',')`)) === 'A,B');
    await click('#wps [data-ren="B"]');
    await page.eval(`(() => { const i = document.activeElement; i.value = 'Dock'; i.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true })); })()`);
    await sleep(100);
    check(`${vp.label}: Escape cancels a rename`, (await page.eval(`window.__navWps.map((w) => w.name).join(',')`)) === 'A,B' && !(await page.eval(`!!document.querySelector('#wps input')`)));
    await click('#wps [data-ren="B"]');
    await page.eval(`(() => { const i = document.activeElement; i.value = '  Dock 1 '; i.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true })); })()`);
    await sleep(150);
    const renamed = JSON.parse(await page.eval(`JSON.stringify(window.__navWps)`));
    check(`${vp.label}: Enter saves the new name, trimmed, keeping the pose`, renamed[1].name === 'Dock 1' && renamed[1].x === parsed[1].x && renamed.length === 2, JSON.stringify(renamed[1]));
    check(`${vp.label}: the chip and the menus show the new name`, await page.eval(`!!document.querySelector('#wps [data-go="Dock 1"]') && [...document.getElementById('nt-to').options].some((o) => o.value === 'Dock 1')`));
    check(`${vp.label}: the draft route follows the rename`, (await stops()) === 'Dock 1', await stops());
    await pickStop('A'); await pickStop('Dock 1'); await pickStop('A'); await pickStop('Dock 1');
    const fit = await page.eval(`(() => { const a = document.getElementById('right'); a.scrollTop = a.scrollHeight;
      const b = document.getElementById('mv-go').getBoundingClientRect(), r = a.getBoundingClientRect();
      return { btnBottom: Math.round(b.bottom), panelBottom: Math.round(r.bottom), scroll: a.scrollHeight > a.clientHeight }; })()`);
    check(`${vp.label}: the whole queue menu can be scrolled into view`, fit.btnBottom <= fit.panelBottom - 8, JSON.stringify(fit));
    await shot(`${vp.label}-queue`);
    await page.eval(`document.getElementById('right').scrollTop = 0`);
    for (let i = 0; i < 5; i++) await click('#mv-stops [data-rm="0"]');

    // -- deleting a waypoint ----------------------------------------------------------------------------
    await click('#wps [data-del="Dock 1"]');
    await sleep(100);
    check(`${vp.label}: a waypoint can be deleted`, (await page.eval(`window.__navWps.length`)) === 1);

    // -- stop all ---------------------------------------------------------------------------------------
    await page.eval(`window.__published.length = 0; window.__services.length = 0`);
    await click('#estop');
    const stopped = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
    check(`${vp.label}: Stop all stops exploring on every robot`, roster.every((id) => stopped.some((p) => p.topic === `/${id}/explore_cmd` && p.msg.data === 'stop')));
    check(`${vp.label}: Stop all zeroes every robot's velocity`, roster.every((id) => stopped.some((p) => p.topic === `/${id}/cmd_vel` && p.msg.linear.x === 0)));
    const svc = JSON.parse(await page.eval(`JSON.stringify(window.__services)`));
    check(`${vp.label}: Stop all cancels navigation goals`, roster.every((id) => svc.some((s) => s.name === `/${id}/navigate_to_pose/_action/cancel_goal`)));
    check(`${vp.label}: with no session, Stop all only halts the robots (no dialog)`, !(await visible('#stop-dlg')));

    // -- starting up: progress bar ---------------------------------------------------------------------------
    await page.eval(`window.__fakeSession = { state: 'starting', phase: 'sim_loading', phase_label: 'loading the warehouse', session_id: 's0', scenario: 'custom', config: { map: 'warehouse', mode: 'readonly', robots: 2 } }`);
    await sleep(3400);
    const bar = () => page.eval(`document.querySelector('#sp-boot .bar i').style.getPropertyValue('--p')`);
    const p1 = parseInt(await bar(), 10);
    check(`${vp.label}: starting shows a progress bar at the current phase`, await page.eval(`!document.getElementById('sp-boot').hidden`) && p1 > 20 && p1 < 50 && (await $text('#sp-boot .boot-label')) === 'Loading the warehouse', `${p1}% ${await $text('#sp-boot .boot-label')}`);
    check(`${vp.label}: while a session runs the panel hides the form`, await page.eval(`getComputedStyle(document.getElementById('launch-form')).display === 'none'`));
    await page.eval(`window.__fakeSession.phase = 'ros_starting'`);
    await sleep(1400);
    check(`${vp.label}: the bar moves forward with the phase`, parseInt(await bar(), 10) > p1, `${await bar()}`);
    check(`${vp.label}: while starting, the panel shows only the progress text`, !(await visible('#session-state')) && !(await visible('#sp-status')));

    // -- a premapped session in the header -------------------------------------------------------------------
    await page.eval(`window.__fakeSession = { state: 'running', phase: 'running', phase_label: 'running', session_id: 's1', scenario: 'library_localize', config: { map: 'warehouse', mode: 'readonly', robots: 2 } }`);
    await sleep(3400);
    check(`${vp.label}: running session shows in the header`, (await $text('#s-label')) === 'Sim running', await $text('#s-label'));
    check(`${vp.label}: a read-only saved map reads as Premapped on the session chip`, (await page.eval(`document.getElementById('session-chip').title`)).startsWith('Premapped · warehouse'), await page.eval(`document.getElementById('session-chip').title`));
    check(`${vp.label}: no mode tile in the header any more`, !(await page.eval(`!!document.getElementById('mode-tile')`)));
    check(`${vp.label}: the view toggle sits in the header`, await page.eval(`!!document.querySelector('header #view')`));
    check(`${vp.label}: running but robots silent still shows the last stretch`, (await $text('#sp-boot .boot-label')).startsWith('Waiting for the robots'), await $text('#sp-boot .boot-label'));
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await sleep(400);
    check(`${vp.label}: the bar is gone once the robots are up`, await page.eval(`document.getElementById('sp-boot').hidden`));
    check(`${vp.label}: once running, a short status replaces the bar`, /^Running · /.test(await page.eval(`document.getElementById('sp-status').textContent`)) && await page.eval(`!document.getElementById('sp-status').hidden`));

    // -- a smaller run after a bigger one drops the robots it left out -----------------------------------------
    const fleetRows = () => page.eval(`[...document.querySelectorAll('#fleet .robot')].map((e) => e.dataset.id).join(',')`);
    await page.eval(`window.__fakeRobots = ${JSON.stringify([r0, r1, 'robot_2', 'robot_3'])}; window.__fakeSession = { ...window.__fakeSession, session_id: 's-four' }`);
    await sleep(3400);
    check(`${vp.label}: a four-robot run lists four robots`, (await fleetRows()).split(',').length === 4, await fleetRows());
    await page.eval(`window.__fakeRobots = ${JSON.stringify([r0, r1])}; window.__fakeSession = { ...window.__fakeSession, session_id: 's-two' }`);
    await sleep(3400);
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await sleep(400);
    check(`${vp.label}: the next two-robot run drops the other two`, (await fleetRows()) === `${r0},${r1}` && (await $text('#n-robots')) === '2 of 2 online', `${await fleetRows()} / ${await $text('#n-robots')}`);
    check(`${vp.label}: ...so the boot bar isn't left waiting on them`, await page.eval(`document.getElementById('sp-boot').hidden`), await $text('#sp-boot .boot-label'));
    await page.eval(`window.__fakeRobots = null`);

    // -- Stop all ends the sim: save or discard the map ----------------------------------------------------
    await page.eval(`window.__fakeSession = { ...window.__fakeSession, read_only: false, map_name: 'warehouse' }`);
    await sleep(3400);
    await page.eval(`window.__published.length = 0; window.__sessionPosts.length = 0`);
    await click('#estop');
    await sleep(100);
    check(`${vp.label}: Stop all still halts every robot first`, await page.eval(`${JSON.stringify(roster)}.every((id) => window.__published.some((p) => p.topic === '/' + id + '/cmd_vel'))`));
    check(`${vp.label}: ... then asks whether to keep what a mapping run mapped`, await visible('#stop-dlg') && (await $text('#sd-title')) === 'Keep what this run mapped?' &&
      (await page.eval(`document.getElementById('sd-name').value`)) === 'warehouse' && await visible('#sd-save') && await visible('#sd-discard'));
    await shot(`${vp.label}-stop-dialog`);
    await page.eval(`document.getElementById('sd-name').value = 'Bad Name'`);
    await click('#sd-save');
    await sleep(100);
    check(`${vp.label}: a bad map name is refused in the dialog`, await visible('#sd-err') && (await page.eval(`window.__sessionPosts.length`)) === 0);
    await page.eval(`document.getElementById('sd-name').value = 'warehouse-v2'`);
    await click('#sd-save');
    await sleep(200);
    let sposts = JSON.parse(await page.eval(`JSON.stringify(window.__sessionPosts)`));
    check(`${vp.label}: Save & stop saves under that name and ends the session`, sposts.length === 1 && sposts[0].url === '/api/session/finish' && sposts[0].body.name === 'warehouse-v2' && !(await visible('#stop-dlg')), JSON.stringify(sposts));
    await click('#estop'); await sleep(100);
    await click('#sd-discard'); await sleep(200);
    sposts = JSON.parse(await page.eval(`JSON.stringify(window.__sessionPosts)`));
    check(`${vp.label}: Discard & stop ends the session without saving`, sposts.length === 2 && sposts[1].url === '/api/session/stop');
    await page.eval(`window.__fakeSession = { ...window.__fakeSession, read_only: true }`);
    await sleep(3400);
    await click('#estop'); await sleep(100);
    check(`${vp.label}: a read-only run just asks to stop the sim`, (await $text('#sd-title')) === 'Stop the sim?' && !(await visible('#sd-name-row')) && !(await visible('#sd-save')) && /unchanged/.test(await $text('#sd-body')));
    await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }))`);
    await sleep(100);
    check(`${vp.label}: Escape keeps it running`, !(await visible('#stop-dlg')) && (await page.eval(`window.__sessionPosts.length`)) === 2);
    await page.eval(`window.__fakeSession = { ...window.__fakeSession, read_only: undefined, map_name: undefined }`);
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1)); // those waits outlasted ONLINE_TTL_MS
    // A demo: true session (the Fleet demo preset) starts the task demo by itself, once.
    await page.eval(`window.__published.length = 0; window.__fakeSession = { ...window.__fakeSession, session_id: 's-demo', config: { ...window.__fakeSession.config, demo: true } }`);
    await sleep(3600);
    // A new session wipes the last one's robots; this one's report in, as they would.
    await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
    await sleep(600);
    check(`${vp.label}: a demo session runs the task demo by itself`, await page.eval(`localStorage.getItem('sortbots.autoDemo.s-demo') === '1'`));
    check(`${vp.label}: ...and only once per session`, await page.eval(`(() => { const n = document.getElementById('tk-demo').textContent; return n === 'Run demo' || n === 'Stop demo'; })()`));
    if ((await $text('#tk-demo')) === 'Stop demo') await click('#tk-demo');
    await page.eval(`window.__fakeSession = { ...window.__fakeSession, state: 'stopped', phase: 'running' }`);
    await sleep(3400);
    await click('#session-chip'); await sleep(300);
    check(`${vp.label}: a stopped session leaves just the form`, await visible('#launch-form') && !(await visible('#session-pane')));
    await page.eval(`window.__fakeSession = { ...window.__fakeSession, state: 'failed', error: 'Isaac Sim failed to start' }`);
    await sleep(3400);
    check(`${vp.label}: a failed session shows its status and log`, await visible('#session-pane') && await visible('#session-state') && await page.eval(`document.getElementById('sp-log').open`));
    await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }))`);
    await page.eval(`window.__fakeSession = null`);
  }


  // -- comms overlay ---------------------------------------------------------------------------
  // operator_comms.js against the REAL commsim model in this serve.py (no stub): the
  // robots' poses, the map's obstacles and the gateway pin go in; links, routes and
  // what-ifs come out, drawn on the map only.
  console.log('\n--- comms overlay ---');
  const load = async () => { await page.send('Page.navigate', { url: `http://127.0.0.1:${PORT}/operator.html` }); await sleep(1200); };
  await page.send('Emulation.setDeviceMetricsOverride', { width: 1366, height: 768, deviceScaleFactor: 1, mobile: false });
  await page.eval(`localStorage.clear()`); await load();
  const vz = async () => JSON.parse(await page.eval(`JSON.stringify(window.__viz.state())`));
  // 30 x 20 m floor (border wall) plus a free-standing wall between the two robots.
  const walled = grid(60, 40, 0.5, -10, -10);
  for (let row = 8; row < 32; row++) { walled.data[row * 60 + 21] = 100; walled.data[row * 60 + 22] = 100; }
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
  await sleep(500);
  check('comms: off by default, no overlay, no model stream', !(await visible('#comms')) && !(await visible('#comms-bar')) && !(await vz()).on);
  await page.eval(`document.querySelector('#gw-add').click()`);   // the task bar's Comms section (2026-11-20)
  await mapPointer(0.5, 8);
  await waitFor(async () => (await page.eval(`JSON.stringify(window.__operator.gateway)`)) !== 'null', { what: 'gateway pin save', tries: 20 });
  const gwPin = JSON.parse(await page.eval(`JSON.stringify(window.__operator.gateway)`));
  check('comms: the gateway tool drops a pin and saves it', Math.abs(gwPin.x - 0.5) < 0.2 && Math.abs(gwPin.y - 8) < 0.2, JSON.stringify(gwPin));
  const saved = await (await fetch(`http://127.0.0.1:${PORT}/api/comms_gateway`)).json();
  check('comms: serve.py keeps the pin per platform', saved.platform === 'sim' && Math.abs(saved.gateway.x - 0.5) < 0.2, JSON.stringify(saved));
  await page.eval(`document.querySelector('#tools [data-t="select"]').click()`);
  await click('#comms-toggle');
  await waitFor(async () => { const s = await vz(); return s.connected && s.n === 3 && s.racks >= 2 && s.origin; }, { what: 'the comms model to take the fleet', tries: 60 });
  let cs = await vz();
  check('comms: toggling on shows the overlay and its bar', (await visible('#comms')) && (await visible('#comms-bar')) && cs.on);
  check('comms: the model gets one node per robot plus the gateway', cs.n === 3, `n=${cs.n}`);
  check('comms: the map\'s obstacles become the model\'s racks', cs.racks === 2, `${cs.racks}`);
  check('comms: the bar only speaks up when there is something to do', (await $text('#cm-state')) === '', await $text('#cm-state'));
  await waitFor(async () => { const s = await vz(); return Math.abs(s.nodes[1][0] - 7) < 0.3 && Math.abs(s.nodes[0][0] - 10.5) < 0.3; }, { what: 'model positions', tries: 30 });
  cs = await vz();
  check('comms: the model\'s robots stand where the real ones are (map origin removed)',
        Math.abs(cs.nodes[1][0] - 7) < 0.3 && Math.abs(cs.nodes[1][1] - 12) < 0.3 && Math.abs(cs.nodes[2][0] - 14) < 0.3 && Math.abs(cs.nodes[2][1] - 8) < 0.3, JSON.stringify(cs.nodes));
  check('comms: the gateway pin is the model\'s gateway', Math.abs(cs.nodes[0][0] - 10.5) < 0.3 && Math.abs(cs.nodes[0][1] - 18) < 0.3, JSON.stringify(cs.nodes[0]));
  // The default range is 8 m; robot_1 here is 10.6 m from the gateway. Set what the
  // routing checks below assume rather than lean on the default.
  check('comms: the model starts at 8 m open-air range', Math.round((await vz()).range.robot) === 8, JSON.stringify((await vz()).range));
  await page.eval(`window.__viz.cmd({ op: 'range', metres: 22 })`);
  await waitFor(async () => { const s = await vz(); return s.routes[1] && s.routes[1][0] && s.routes[2] && s.routes[2][0] && s.airCount > 0; }, { what: 'model routes', tries: 40 });
  check('comms: every robot has a predicted route to the gateway, and messages fly', true);
  const atWorld = (x, y) => page.eval(`(() => { const r = document.getElementById('comms').getBoundingClientRect(); const [a, b] = window.__operator.toPx(${x}, ${y}); return [r.left + a, r.top + b]; })()`);
  const tap = async ([x, y]) => {
    await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x, y, button: 'left', clickCount: 1 });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x, y, button: 'left', clickCount: 1 });
  };
  await click('#cm-send');
  await tap(await atWorld(-3, 2)); await tap(await atWorld(4, -2));
  await waitFor(async () => (await vz()).feed.some((t) => /Robot 1 got the message from Robot 0/.test(t)), { what: 'a message A -> B', tries: 40 });
  check('comms: send A->B delivers a message through the model and says how', /hop/.test((await vz()).feed.find((t) => /got the message/.test(t))), (await vz()).feed.join(' | '));
  await click('#cm-link');
  await tap(await atWorld(-3, 2)); await tap(await atWorld(0.5, 8));
  await waitFor(async () => (await vz()).blocked.includes('0-1'), { what: 'a pulled link', tries: 30 });
  check('comms: pulling a link blocks it in the model', (await vz()).blocked.includes('0-1'));
  // Why a link is down: robot 0 and 1 are 8 m apart (inside 22 m) with the free-standing
  // wall between them, so the model drops that link and the overlay says it's the wall.
  await waitFor(async () => (await vz()).hurt.some((h) => h.a === 1 && h.b === 2), { what: 'the wall-blocked link', tries: 30 });
  const wallLink = (await vz()).hurt.find((h) => h.a === 1 && h.b === 2);
  check('comms: a link the wall kills is reported as down because of one rack', wallLink.down && wallLink.racks === 1 && wallLink.db === 15, JSON.stringify(wallLink));
  await click('#cm-show-obst'); await sleep(150);
  check('comms: show obstacles shades what the model counts', (await vz()).showObstacles && (await vz()).obstacles.racks >= 2, JSON.stringify((await vz()).obstacles));
  await shot('comms-obstacles');
  await click('#cm-show-obst');
  await click('#cm-show-range'); await sleep(150);
  check('comms: show range turns on the range circles, sized by the model', (await vz()).showRange && (await vz()).range.robot > 5, JSON.stringify((await vz()).range));
  await shot('comms-range');
  await click('#cm-show-range');
  await page.eval(`window.__viz.cmd({ op: 'link', a: 0, b: 1, action: 'unblock' })`);
  await waitFor(async () => !(await vz()).blocked.includes('0-1'), { what: 'a restored link', tries: 30 });
  await emit('/tf', tf('map', `${r1}/base_link`, 6, -2, 3.1));
  await waitFor(async () => Math.abs((await vz()).nodes[2][0] - 16) < 0.3, { what: 'a pose update to move the model', tries: 30 });
  check('comms: a robot that drives moves in the model too', true);
  await click('#cm-kill');
  check('comms: a what-if asks you to pick a robot', (await vz()).pick === 'node' && /switch it off/.test(await $text('#cm-hint')), await $text('#cm-hint'));
  const node2 = await page.eval(`(() => { const r = document.getElementById('comms').getBoundingClientRect(); const [a, b] = window.__operator.toPx(6, -2); return [r.left + a, r.top + b]; })()`);
  await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: node2[0], y: node2[1], button: 'left', clickCount: 1 });
  await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: node2[0], y: node2[1], button: 'left', clickCount: 1 });
  await waitFor(async () => (await vz()).dead.includes(2), { what: 'model kill', tries: 30 });
  check('comms: switching a robot off kills it in the model', (await vz()).dead.includes(2) && !(await vz()).pick);
  const row1 = await page.eval(`document.querySelector('#fleet .robot[data-id="${r1}"] .l1').textContent`);
  check('comms: a model what-if never touches the real robot\'s card', !/silent|offline/.test(row1), row1);
  await page.eval(`window.__viz.cmd({ op: 'node', id: 2, action: 'revive' })`);
  await waitFor(async () => !(await vz()).dead.includes(2), { what: 'model revive', tries: 30 });
  await shot('comms-overlay');
  await page.eval(`localStorage.setItem('sortbots.comms', 'on')`); await load();
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  check('comms: the toggle survives a reload', (await page.eval(`document.getElementById('comms-toggle').getAttribute('aria-checked')`)) === 'true' && (await vz()).on);
  await click('#view [data-v="3d"]'); await sleep(200);
  // #comms-sec, not #comms-toggle: off the map the section is hidden, and visible() looks at the
  // element alone, so the switch inside still counted as shown (since the move to the task bar).
  check('comms: the 3D view turns the overlay off', !(await vz()).on && !(await visible('#comms-sec')));
  await click('#view [data-v="2d"]'); await sleep(200);
  check('comms: back to 2D brings it back', (await vz()).on);
  await click('#comms-toggle'); await sleep(300);
  check('comms: toggling off closes the model stream', !(await vz()).on && !(await vz()).connected && !(await visible('#comms')));
  await page.eval(`localStorage.clear()`);

  // -- teleport (sim only) ------------------------------------------------------------------------
  console.log('\n--- teleport ---');
  await page.eval(`localStorage.clear()`); await load();
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
  await sleep(600);
  check('teleport: the default tool is called Drive', /Drive/.test(await $text('#tools [data-t="select"]')), await $text('#tools [data-t="select"]'));
  check('teleport: the tool shows on the sim', await visible('#tools [data-t="tp"]'));
  const dragWorld = async (x0, y0, x1, y1) => {
    const at = (x, y) => page.eval(`(() => { const r = document.getElementById('map').getBoundingClientRect(); const [a, b] = window.__operator.toPx(${x}, ${y}); return [r.left + a, r.top + b]; })()`);
    const [ax, ay] = await at(x0, y0), [bx, by] = await at(x1, y1);
    await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: ax, y: ay, button: 'left', clickCount: 1 });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: (ax + bx) / 2, y: (ay + by) / 2, button: 'left' });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: bx, y: by, button: 'left' });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: bx, y: by, button: 'left', clickCount: 1 });
  };
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 't' }))`);
  check('teleport: T picks the tool', await page.eval(`document.querySelector('#tools [data-t="tp"]').classList.contains('active')`));
  await page.eval(`window.__published.length = 0; window.__services.length = 0; window.__ops.length = 0`);
  await dragWorld(4, -2, 7, 4);
  const tpPub = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
  const tpMsg = tpPub.find((x) => x.topic === '/sim/teleport');
  const tpBody = tpMsg && JSON.parse(tpMsg.msg.data);
  check('teleport: dropping a robot asks the sim to move it there, in map coordinates, keeping its heading',
        !!tpBody && tpBody.robot === r1 && Math.abs(tpBody.x - 7) < 0.2 && Math.abs(tpBody.y - 4) < 0.2 && Math.abs(tpBody.yaw - 3.1) < 0.05, JSON.stringify(tpBody));
  check('teleport: it never sends a nav goal or a task', !tpPub.some((x) => /dispatch_task/.test(x.topic)) && !(await page.eval(`window.__ops.some((o) => o.op === 'send_action_goal')`)));
  check('teleport: the robot is stopped first (goals cancelled, explorer told to stop)',
        tpPub.some((x) => x.topic === `/${r1}/explore_cmd` && x.msg.data === 'stop') && (await page.eval(`window.__services.some((s) => s.name === '/${r1}/navigate_to_pose/_action/cancel_goal')`)));
  await page.eval(`window.__published.length = 0`);
  await dragWorld(-3, 2, 1.0, 0);   // onto the free-standing wall
  check('teleport: an occupied spot is refused', !JSON.parse(await page.eval(`JSON.stringify(window.__published)`)).some((x) => x.topic === '/sim/teleport') && /occupied/i.test(await $text('#toast')), await $text('#toast'));
  await page.eval(`window.__platform = 'real'; window.__operator.loadWaypoints()`); await sleep(300);
  check('teleport: not offered on the real robot, and the tool falls back to Drive',
        !(await visible('#tools [data-t="tp"]')) && await page.eval(`document.querySelector('#tools [data-t="select"]').classList.contains('active')`));
  await page.eval(`window.__platform = null; window.__operator.loadWaypoints()`); await sleep(200);

  // -- the Sim view (Isaac's own render, only while watched) -------------------------------------
  console.log('\n--- sim view ---');
  check('sim view: offered on the sim', await visible('#view [data-v="sim"]'));
  const beats = () => page.eval(`window.__published.filter((x) => x.topic === '/sim/view_cmd').map((x) => JSON.parse(x.msg.data).on)`);
  await page.eval(`window.__published.length = 0`);
  await click('#view [data-v="sim"]'); await sleep(300);
  check('sim view: opening it shows the sim picture instead of the map',
        (await visible('#simview')) && !(await visible('#map')) && !(await visible('#comms-sec')) && !(await visible('#tools')));
  check('sim view: opening it asks Isaac to render', JSON.stringify(await beats()) === '[true]', JSON.stringify(await beats()));
  check('sim view: polls the render through serve.py', snapshotsViaServe('/sim/view/rgb'), JSON.stringify(snapshotUrls.slice(-2)));
  check('sim view: says it is waiting for the first frame', /Starting the sim camera/.test(await $text('#simview .msg')), await $text('#simview .msg'));
  await sleep(2300);
  check('sim view: keeps asking while open (a heartbeat, so a closed tab stops costing)', (await beats()).filter((b) => b).length >= 2, JSON.stringify(await beats()));
  // Steering: Isaac reports the camera on /sim/ground_truth; the page orbits/pans/zooms from it.
  await emit('/sim/ground_truth', { data: JSON.stringify({ t: 1, robots: {}, actors: {}, view: { on: true, follow: null, eye: [2, 5, 6.5], target: [-3, 13.5, 0] } }) });
  await sleep(200);
  const moves = () => page.eval(`window.__published.filter((x) => x.topic === '/sim/view_cmd').map((x) => JSON.parse(x.msg.data)).filter((m) => m.eye)`);
  const svAt = await page.eval(`(() => { const r = document.getElementById('simview').getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })()`);
  const dist = (m) => Math.hypot(m.eye[0] - m.target[0], m.eye[1] - m.target[1], m.eye[2] - m.target[2]);
  const dragSv = async (dx, dy, mods = 0) => {
    await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: svAt[0], y: svAt[1], button: 'left', clickCount: 1, modifiers: mods });
    for (let i = 1; i <= 6; i++) { await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: svAt[0] + dx * i / 6, y: svAt[1] + dy * i / 6, button: 'left', modifiers: mods }); await sleep(30); }
    await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: svAt[0] + dx, y: svAt[1] + dy, button: 'left', clickCount: 1, modifiers: mods });
    await sleep(250);
  };
  await page.eval(`window.__published.length = 0`);
  await dragSv(120, 0);
  let mv = await moves(), last = mv[mv.length - 1];
  check('sim view: dragging orbits the camera about its target (same distance, same target)',
        !!last && Math.abs(dist(last) - Math.hypot(5, 8.5, 6.5)) < 0.05 && Math.abs(last.target[0] + 3) < 0.01 && Math.abs(last.eye[0] - 2) > 1, JSON.stringify(last));
  check('sim view: camera moves are throttled, not one per mouse event', mv.length >= 1 && mv.length <= 5, String(mv.length));
  await page.eval(`window.__published.length = 0`);
  await page.send('Input.dispatchMouseEvent', { type: 'mouseWheel', x: svAt[0], y: svAt[1], deltaX: 0, deltaY: -400 }); await sleep(250);
  mv = await moves(); last = mv[mv.length - 1];
  check('sim view: scrolling zooms in (shorter distance, same target)', !!last && dist(last) < 11.0 && Math.abs(last.target[1] - 13.5) < 0.01, JSON.stringify(last));
  await page.eval(`window.__published.length = 0`);
  await dragSv(0, 80, 8 /* shift */);
  mv = await moves(); last = mv[mv.length - 1];
  check('sim view: Shift-drag pans (the target moves, the distance does not)', !!last && Math.hypot(last.target[0] + 3, last.target[1] - 13.5) > 0.3 && Math.abs(last.target[2]) < 1e-6, JSON.stringify(last));
  await page.eval(`window.__published.length = 0`);
  await page.eval(`(() => { const s = document.getElementById('sv-follow'); s.value = ${JSON.stringify(r1)}; s.dispatchEvent(new Event('change')); })()`);
  check('sim view: Follow asks Isaac to ride along with a robot', await page.eval(`window.__published.some((x) => x.topic === '/sim/view_cmd' && JSON.parse(x.msg.data).follow === ${JSON.stringify(r1)})`));
  await click('#sv-reset');
  check('sim view: Reset view asks for the default camera', await page.eval(`window.__published.some((x) => x.topic === '/sim/view_cmd' && JSON.parse(x.msg.data).reset === true)`) && (await page.eval(`document.getElementById('sv-follow').value`)) === '');
  await shot('sim-view');
  await click('#view [data-v="2d"]'); await sleep(200);
  check('sim view: leaving tells Isaac to stop', (await beats()).slice(-1)[0] === false && (await visible('#map')) && !(await visible('#simview')));
  const n0 = (await beats()).length; await sleep(2300);
  check('sim view: and the heartbeat stops', (await beats()).length === n0);
  await click('#view [data-v="sim"]'); await sleep(200);
  await load();
  await sleep(600);
  check('sim view: the choice survives a reload once the platform is known', (await page.eval(`window.__operator.stageView`)) === 'sim' && await visible('#simview'));
  await page.eval(`window.__platform = 'real'; window.__operator.loadWaypoints()`); await sleep(300);
  check('sim view: not offered on the real robot (and falls back to the map)', !(await visible('#view [data-v="sim"]')) && (await page.eval(`window.__operator.stageView`)) === '2d');
  await page.eval(`window.__platform = null; window.__operator.loadWaypoints(); localStorage.removeItem('sortbots.mapView')`); await sleep(200);
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
  await sleep(300);

  // -- manual drive (pad on the camera tile) ----------------------------------------------------------
  console.log('\n--- manual drive ---');
  await page.eval(`window.__operator.select(${JSON.stringify(r1)})`); await sleep(400);
  check('drive: an open robot card has a drive pad on its camera', await page.eval(`!!document.querySelector('#fleet .robot[data-id="${r1}"] .cam .drive [data-drive="fwd"]')`));
  const twists = () => page.eval(`window.__published.filter((x) => x.topic === '/${r1}/cmd_vel').map((x) => [x.msg.linear.x, x.msg.linear.y, x.msg.angular.z])`);
  const padBtn = (cmd) => page.eval(`(() => { const r = document.querySelector('#fleet .robot[data-id="${r1}"] .cam .drive [data-drive="${cmd}"]').getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })()`);
  await page.eval(`window.__published.length = 0`);
  const [fx, fy] = await padBtn('fwd');
  await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: fx, y: fy, button: 'left', clickCount: 1 });
  await sleep(350);
  const held = await twists();
  check('drive: holding forward publishes 0.5 m/s, repeatedly', held.length >= 3 && held.every((t) => t[0] === 0.5 && t[1] === 0 && t[2] === 0), JSON.stringify(held));
  check('drive: the held button lights up', await page.eval(`document.querySelector('#fleet .robot[data-id="${r1}"] .drive [data-drive="fwd"]').classList.contains('held')`));
  await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: fx, y: fy, button: 'left', clickCount: 1 });
  await sleep(250);
  const afterUp = await twists(), n = afterUp.length;
  check('drive: letting go stops it at once', JSON.stringify(afterUp[n - 1]) === '[0,0,0]', JSON.stringify(afterUp.slice(-2)));
  await sleep(300);
  check('drive: and nothing more is sent once stopped', (await twists()).length === n);
  check('drive: the pad never opens or closes the card', await page.eval(`window.__operator.open.has(${JSON.stringify(r1)})`));
  // A robot's own speed levels (base_status speed_levels, 2026-12-06): its pad's buttons name them.
  await page.eval(`window.__emit('/${r1}/base_status', { data: JSON.stringify({ state: 'idle', speed_levels: [[0.2, 45], [0.5, 90], [0.8, 120]] }) })`);
  await sleep(150);
  check('drive: the L3 button names the robot\'s own top speed from base_status', await page.eval(
    `document.querySelector('#fleet .robot[data-id="${r1}"] .drive [data-drive-level="2"]').title.includes('0.8 m/s')`),
    await page.eval(`document.querySelector('#fleet .robot[data-id="${r1}"] .drive [data-drive-level="2"]').title`));
  await page.eval(`window.__published.length = 0`);
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'w' })); window.dispatchEvent(new KeyboardEvent('keydown', { key: 'a' }))`);
  await sleep(150);
  check('drive: W+A drives the robot in control diagonally', (await twists()).some((t) => t[0] === 0.5 && t[1] === 0.5), JSON.stringify(await twists()));
  await page.eval(`window.dispatchEvent(new Event('blur'))`); await sleep(100);
  check('drive: losing focus mid-drive stops the robot', JSON.stringify((await twists()).slice(-1)[0]) === '[0,0,0]');
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keyup', { key: 'w' })); window.dispatchEvent(new KeyboardEvent('keyup', { key: 'a' }))`);
  // Taking the wheel from an exploring robot stops the explorer first.
  await emit(`/${r1}/explore_status`, { data: JSON.stringify({ state: 'exploring' }) }); await sleep(300);
  await page.eval(`window.__published.length = 0`);
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'e' }))`); await sleep(150);
  const pubs = JSON.parse(await page.eval(`JSON.stringify(window.__published)`));
  check('drive: taking the wheel stops the explorer, then turns', pubs.some((x) => x.topic === `/${r1}/explore_cmd` && x.msg.data === 'stop') && (await twists()).some((t) => t[2] < 0));
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keyup', { key: 'e' }))`);
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'w', bubbles: true }))`);
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keyup', { key: 'w' }))`);
  // Arm keyboard teleop (2026-11-20): with the Arm pad up, arrows and Page Up/Down move the hand.
  await emit(`/${r1}/arm_state`, { data: JSON.stringify({ engaged: true, state: 'holding', level: 1 }) }); await sleep(150);
  await page.eval(`window.__operator.cams.get(${JSON.stringify(r1)}).el.querySelector('[data-padmode="arm"]').click()`); await sleep(100);
  await page.eval(`window.__published.length = 0; window.dispatchEvent(new KeyboardEvent('keydown', { key: 'ArrowUp' })); window.dispatchEvent(new KeyboardEvent('keydown', { key: 'PageDown' }))`);
  await sleep(250);
  const armJogs = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r1}/arm_cmd').map((x) => JSON.parse(x.msg.data)))`));
  // The first jog goes out on the Up keydown itself, before Page Down lands: every message moves
  // the hand away, and the held pair (away and down) is what gets re-sent.
  const awayDown = armJogs.filter((m) => m.jog && m.jog.up === -1);
  check('arm keys: Up + Page Down jog the hand away and down, re-sent while held',
    armJogs.every((m) => m.jog && m.jog.out === 1) && awayDown.length >= 2 && awayDown.every((m) => m.jog.out === 1),
    JSON.stringify(armJogs.slice(0, 3)));
  check('arm keys: and never drive the base', (await twists()).length === 0, JSON.stringify(await twists()));
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keyup', { key: 'ArrowUp' })); window.dispatchEvent(new KeyboardEvent('keyup', { key: 'PageDown' }))`); await sleep(150);
  const armLast = JSON.parse(await page.eval(`JSON.stringify(window.__published.filter((x) => x.topic === '/${r1}/arm_cmd').map((x) => JSON.parse(x.msg.data)).at(-1) || null)`));
  check('arm keys: letting go stops the arm', !!armLast && armLast.stop === true, JSON.stringify(armLast));
  // The packages a pick sees, one chip each with what it's doing with it (2026-11-28).
  await emit(`/${r1}/pick_status`, { data: JSON.stringify({ phase: 'HELD', busy: true, note: 'marker 4 in view',
    boxes: [{ id: 4, state: 'picking' }, { id: 10, state: 'next' }] }) }); await sleep(150);
  const chips = JSON.parse(await page.eval(`JSON.stringify([...window.__operator.cams.get(${JSON.stringify(r1)}).el.querySelectorAll('.pickline .pboxes em')].map((e) => [e.textContent, e.dataset.st]))`));
  check('pick: the boxes it sees are listed with what it is doing with each',
    JSON.stringify(chips) === JSON.stringify([['box 4 · picking', 'picking'], ['box 10 · next', 'next']]), JSON.stringify(chips));
  await emit(`/${r1}/pick_status`, { data: JSON.stringify({ phase: 'IDLE', note: 'ready' }) }); await sleep(150);
  check('pick: no boxes, no chips', await page.eval(`window.__operator.cams.get(${JSON.stringify(r1)}).el.querySelector('.pickline .pboxes').hidden`));
  await page.eval(`window.__operator.cams.get(${JSON.stringify(r1)}).el.querySelector('[data-padmode="drive"]').click()`);
  await shot('drive-pad');
  await page.eval(`window.__operator.select(null)`);

  // -- which branch the site is serving -------------------------------------------------------------
  console.log('\n--- branch chip ---');
  const { execSync } = await import('node:child_process');
  const branch = execSync('git rev-parse --abbrev-ref HEAD', { cwd: REPO_ROOT }).toString().trim();
  await waitFor(async () => /\S/.test(await $text('#build')), { what: 'the branch chip', tries: 20 });
  check('branch: the header says which branch the site serves', (await visible('#build')) && (await $text('#build')).includes(branch.split('/').pop()) && (await page.eval(`document.getElementById('build').title`)).includes(branch), `${await $text('#build')} vs ${branch}`);
  await page.eval(`window.__fakeVersion = { branch: 'main', commit: 'bbbbbbb', dirty: false, started: { branch: 'old', commit: 'aaaaaaa', dirty: false }, restart_needed: true }; window.__operator.loadVersion()`);
  await sleep(200);
  check('branch: amber, with the restart command, when the server code is older than the checkout',
        await page.eval(`document.getElementById('build').classList.contains('stale') && /systemctl --user restart sortbots-console/.test(document.getElementById('build').title)`));
  await page.eval(`window.__fakeVersion = null; window.__operator.loadVersion()`); await sleep(200);

  // -- SIM / REAL chip and the console menu -----------------------------------------------------------
  console.log('\n--- platform chip ---');
  await waitFor(async () => /\S/.test(await $text('#platform-label')), { what: 'the platform chip', tries: 20 });
  check('platform: the header says SIM on a sim console', (await visible('#platform-chip')) && (await $text('#platform-label')) === 'SIM');
  check('power: no Power off on a sim console', await page.eval(`document.getElementById('power-box').hidden`));
  await page.eval(`window.__fakeConsoles = { platform: 'real', consoles: [
    { name: 'Jetson', url: location.origin + '/', platform: 'real' },
    { name: 'Workstation', url: 'http://workstation.example:8081/', platform: 'sim' }] }; window.__operator.loadConsoles()`);
  await sleep(200);
  check('platform: REAL, in the go colour, on the robot\'s console',
        (await $text('#platform-label')) === 'REAL' && await page.eval(`document.getElementById('platform-chip').dataset.platform === 'real'`));
  await page.eval(`document.getElementById('platform-chip').click()`); await sleep(100);
  check('platform: the menu opens and marks this page, linking only the other console',
        (await visible('#platform-pop')) && await page.eval(`(() => {
          const here = document.querySelector('#platform-list .console.here'), links = [...document.querySelectorAll('#platform-list a.console')];
          return here && /this page/.test(here.textContent) && links.length === 1 && links[0].href === 'http://workstation.example:8081/' && document.getElementById('platform-none').hidden;
        })()`));
  check('power: the robot\'s console offers Power off', await visible('#power-off'));
  await page.eval(`document.getElementById('power-off').click()`); await sleep(100);
  check('power: the first click only asks', await page.eval(`!window.__powerPosts && /Click again/.test(document.getElementById('power-off').textContent) && !document.getElementById('platform-pop').hidden`));
  await page.eval(`document.getElementById('power-off').click()`); await sleep(200);
  check('power: the second click asks the host to power off, and says when to cut the battery',
        await page.eval(`(window.__powerPosts || []).length === 1 && /fan stops/.test(document.getElementById('power-msg').textContent) && document.getElementById('power-off').disabled`));
  await page.eval(`document.body.click()`); await sleep(100);
  check('platform: a click elsewhere closes the menu', !(await visible('#platform-pop')));
  // Two real robots: Workers, then Support, then the sims, whatever order the file lists them in.
  await page.eval(`window.__fakeConsoles = { platform: 'real', consoles: [
    { name: 'Workstation', url: 'http://workstation.example:8081/', platform: 'sim' },
    { name: 'UGV', url: 'http://ugv.example:8081/', platform: 'real', role: 'support' },
    { name: 'Jetson', url: location.origin + '/', platform: 'real', role: 'worker' }] }; window.__operator.loadConsoles()`);
  await sleep(200);
  check('platform: real consoles grouped Workers / Support, then Simulation', await page.eval(`(() => {
    const items = [...document.querySelectorAll('#platform-list > li')].map((li) =>
      li.classList.contains('group') ? '#' + li.textContent : li.querySelector('.name').textContent.replace(' (this page)', ''));
    const ugv = document.querySelector('#platform-list a.console[href="http://ugv.example:8081/"]');
    return items.join('|') === '#Workers|Jetson|#Support|UGV|#Simulation|Workstation' && ugv && ugv.dataset.role === 'support';
  })()`));
  await page.eval(`window.__fakeConsoles = null; window.__operator.loadConsoles()`); await sleep(200);

  // -- the real base's status: say why the pad doesn't move it --------------------------------------
  await page.eval(`window.__emit('/robot_0/base_status', { data: JSON.stringify({ state: 'busy', message: 'The wheel board is in use by pid 42 (drive_bridge.py)' }) })`);
  await sleep(150);
  check('base: a busy wheel board is toasted with its holder', /base busy.*pid 42/.test(await page.eval(`document.body.innerText`)));

  // -- phones ---------------------------------------------------------------------------------------
  console.log('\n--- phone ---');
  await page.send('Emulation.setDeviceMetricsOverride', { width: 390, height: 844, deviceScaleFactor: 3, mobile: true });
  await page.send('Emulation.setTouchEmulationEnabled', { enabled: true, maxTouchPoints: 5 });
  await page.eval(`localStorage.clear()`); await load();
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
  await sleep(600);
  const inView = (sel) => page.eval(`(() => { const e = document.querySelector(${JSON.stringify(sel)}); if (!e) return false; const r = e.getBoundingClientRect(); return r.width > 0 && r.left >= -1 && r.right <= innerWidth + 1 && r.top >= -1 && r.bottom <= innerHeight + 1; })()`);
  check('phone: the bottom bar switches panes', await visible('#mnav'));
  check('phone: the map gets the screen by default, the lists are tucked away',
        (await page.eval(`document.getElementById('map').getBoundingClientRect().width`)) > 370 && !(await visible('#left')) && !(await visible('#right')));
  // Against the DEVICE width: a phone widens its layout viewport to fit overflowing content,
  // so innerWidth itself grows with the bug (it read 495 on a 390 px screen).
  check('phone: nothing scrolls sideways', await page.eval(`innerWidth <= 391 && document.documentElement.scrollWidth <= 391`), await page.eval(`'innerWidth ' + innerWidth + ', scrollWidth ' + document.documentElement.scrollWidth`));
  check('phone: Stop all and the session chip are always on screen', (await inView('#estop')) && (await inView('#session-chip')));
  await shot('phone-map');
  const zoom0 = await page.eval(`window.__operator.view.scale`);
  const mid = await page.eval(`(() => { const r = document.getElementById('map').getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })()`);
  const tp2 = (dx) => [{ x: mid[0] - dx, y: mid[1], id: 1 }, { x: mid[0] + dx, y: mid[1], id: 2 }];
  await page.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: tp2(30) });
  for (const dx of [45, 60, 80]) await page.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: tp2(dx) });
  await page.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
  await sleep(150);
  const zoom1 = await page.eval(`window.__operator.view.scale`);
  check('phone: pinching out zooms the map in', zoom1 > zoom0 * 2, `${zoom0.toFixed(1)} -> ${zoom1.toFixed(1)}`);
  check('phone: a pinch never turns into a send', !(await page.eval(`JSON.stringify(window.__published)`)).includes('dispatch_task') && !(await page.eval(`!!window.__operator.drag`)));
  await click('#mnav [data-pane="robots"]'); await sleep(200);
  check('phone: Robots shows the robot list full width', (await visible('#left')) && (await page.eval(`document.getElementById('left').getBoundingClientRect().width`)) > 370);
  check('phone: the bottom bar counts robots online', /2\/2/.test(await $text('#mn-robots')), await $text('#mn-robots'));
  await shot('phone-robots');
  await click('#mnav [data-pane="tasks"]'); await sleep(200);
  check('phone: Tasks shows the task list', (await visible('#right')) && !(await visible('#left')));
  await shot('phone-tasks');
  await load();
  check('phone: the pane survives a reload', await visible('#right'));
  await click('#mnav [data-pane="map"]'); await sleep(300);
  check('phone: back to the map, it is sized again', (await page.eval(`document.getElementById('map').width`)) > 370);
  await click('#session-chip'); await sleep(400);
  check('phone: the session panel fits the screen', await page.eval(`(() => { const r = document.querySelector('#session .card').getBoundingClientRect(); return r.left >= 0 && r.right <= innerWidth + 1; })()`));
  await shot('phone-session');
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }))`);
  // Sideways: how an operator holds a phone to drive.
  await page.send('Emulation.setDeviceMetricsOverride', { width: 844, height: 390, deviceScaleFactor: 3, mobile: true, screenOrientation: { type: 'landscapePrimary', angle: 90 } });
  await page.eval(`localStorage.clear()`); await load();
  await emit('/map', walled);
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5));
  await emit('/tf', tf('map', `${r1}/base_link`, 4, -2, 3.1));
  await sleep(500);
  const box = (sel) => page.eval(`(() => { const r = document.querySelector(${JSON.stringify(sel)}).getBoundingClientRect(); return { l: r.left, t: r.top, w: r.width, h: r.height }; })()`);
  check('landscape: one header row, so the map keeps the height', (await box('header')).h < 56, JSON.stringify(await box('header')));
  check('landscape: the pane switcher is a rail on the left', (await visible('#mnav')) && (await box('#mnav')).l < 2 && (await box('#mnav')).h > 250, JSON.stringify(await box('#mnav')));
  check('landscape: the map fills the rest', (await box('#map')).w > 700 && (await box('#map')).h > 300, JSON.stringify(await box('#map')));
  check('landscape: Stop all and the session chip are on screen, nothing scrolls sideways',
        (await inView('#estop')) && (await inView('#session-chip')) && await page.eval(`innerWidth <= 845 && document.documentElement.scrollWidth <= 845`));
  const aspect = () => page.eval(`(() => { const c = document.getElementById('map'), r = c.getBoundingClientRect(); return [c.width / c.height, r.width / r.height]; })()`);
  check('landscape: the map is not stretched (pixel and screen aspect agree)', Math.abs((await aspect())[0] - (await aspect())[1]) < 0.02, JSON.stringify(await aspect()));
  await shot('phone-landscape');
  await click('#mnav [data-pane="robots"]'); await sleep(200);
  check('landscape: Robots from the rail', (await visible('#left')) && (await box('#left')).w > 700);
  check('landscape: installable full screen (manifest, home-screen meta)',
        await page.eval(`!!document.querySelector('link[rel="manifest"]') && document.querySelector('meta[name="apple-mobile-web-app-capable"]').content === 'yes'`)
        && (await (await fetch(`http://127.0.0.1:${PORT}/manifest.webmanifest`)).json()).display === 'fullscreen');
  await page.send('Emulation.setTouchEmulationEnabled', { enabled: false });
  await page.send('Emulation.setDeviceMetricsOverride', { width: 1366, height: 768, deviceScaleFactor: 1, mobile: false });
  await page.eval(`localStorage.clear()`); await load();

  // -- resizable side bars ------------------------------------------------------------------------
  console.log('\n--- side bars ---');
  await page.eval(`localStorage.clear()`); await load();
  const widths = () => page.eval(`[document.getElementById('left').getBoundingClientRect().width, document.getElementById('right').getBoundingClientRect().width, document.getElementById('map').getBoundingClientRect().width]`);
  const [l0, r0w, m0] = await widths();
  const dragX = async (sel, dx) => {
    const [x, y] = await page.eval(`(() => { const r = document.querySelector('${sel}').getBoundingClientRect(); return [r.left + r.width / 2, r.top + 200]; })()`);
    await page.send('Input.dispatchMouseEvent', { type: 'mousePressed', x, y, button: 'left', clickCount: 1 });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: x + dx / 2, y, button: 'left' });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: x + dx, y, button: 'left' });
    await page.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: x + dx, y, button: 'left', clickCount: 1 });
  };
  await dragX('#rz-left', 120); await dragX('#rz-right', -100); await sleep(200);
  const [l1, r1w, m1] = await widths();
  check('side bars: dragging the left edge widens the robot list', Math.abs(l1 - (l0 + 120)) < 4, `${l0} -> ${l1}`);
  check('side bars: dragging the right edge widens the task list', Math.abs(r1w - (r0w + 100)) < 4, `${r0w} -> ${r1w}`);
  check('side bars: the map gives up the room', Math.abs(m1 - (m0 - 220)) < 6, `${m0} -> ${m1}`);
  await dragX('#rz-left', -600); await sleep(100);
  check('side bars: a bar never shrinks past its minimum', Math.abs((await widths())[0] - 200) < 2, String((await widths())[0]));
  await load();
  check('side bars: widths survive a reload', Math.abs((await widths())[0] - 200) < 2 && Math.abs((await widths())[1] - r1w) < 4, JSON.stringify(await widths()));
  await page.eval(`document.getElementById('rz-left').dispatchEvent(new MouseEvent('dblclick', { bubbles: true })); document.getElementById('rz-right').dispatchEvent(new MouseEvent('dblclick', { bubbles: true }))`);
  await sleep(100);
  // The stage changing size with NO window resize event (an iPhone rotation fires it
  // before the layout settles): the map must still follow, or CSS stretches it.
  await page.eval(`document.body.style.setProperty('--left-w', '420px')`); await sleep(300);
  check('side bars: the map re-fits when its pane changes size without a window resize',
        await page.eval(`(() => { const c = document.getElementById('map'), r = c.getBoundingClientRect(); return Math.abs(c.width / (window.devicePixelRatio || 1) - r.width) < 2 && Math.abs(c.height / (window.devicePixelRatio || 1) - r.height) < 2; })()`));
  await page.eval(`document.body.style.removeProperty('--left-w')`); await sleep(200);
  check('side bars: double-click resets both', Math.abs((await widths())[0] - l0) < 2 && Math.abs((await widths())[1] - r0w) < 2, JSON.stringify(await widths()));
  const vw = await page.eval(`innerWidth`);
  await dragX('#rz-left', 700); await sleep(200);
  check('side bars: the robot list can grow well past its old limit', Math.abs((await widths())[0] - (l0 + 700)) < 4, JSON.stringify(await widths()));
  await dragX('#rz-left', vw - (l0 + 700) - 8); await sleep(200);
  check('side bars: dragged to the edge, the robot list fills the window', (await widths())[0] === vw, `${(await widths())[0]} of ${vw}`);
  check('side bars: the map and task list give way', await page.eval(`document.body.classList.contains('map-gone') && getComputedStyle(document.getElementById('stage')).visibility === 'hidden' && getComputedStyle(document.getElementById('right')).display === 'none'`));
  check('side bars: nothing scrolls sideways at full width', await page.eval(`document.documentElement.scrollWidth <= innerWidth`));
  check('side bars: Stop all stays on screen at full width', await page.eval(`(() => { const r = document.getElementById('estop').getBoundingClientRect(); return r.width > 0 && r.right <= innerWidth; })()`));
  check('side bars: its handle stays on screen', await page.eval(`(() => { const r = document.getElementById('rz-left').getBoundingClientRect(); return r.left >= 0 && r.right <= innerWidth; })()`));
  await load();
  check('side bars: full width survives a reload', (await widths())[0] === vw && await page.eval(`document.body.classList.contains('map-gone')`), JSON.stringify(await widths()));
  await dragX('#rz-left', -(vw - l0)); await sleep(300);
  check('side bars: dragging back brings the map and its size back', await page.eval(`(() => { const c = document.getElementById('map'), r = c.getBoundingClientRect(); return !document.body.classList.contains('map-gone') && r.width > 300 && Math.abs(c.width / (window.devicePixelRatio || 1) - r.width) < 2; })()`));
  await page.eval(`localStorage.clear()`);

  // -- a new run on a page that is still showing the last one --------------------------------------
  console.log('\n--- new run ---');
  await page.eval(`localStorage.clear()`); await load();
  await emit('/map', { info: { width: 4, height: 4, resolution: 0.5, origin: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }, data: new Array(16).fill(0) });
  await emit('/sim/world', { data: JSON.stringify({ world: 'old', title: 'old', props: [], actors: [], marks: [], packages: [] }) });
  await sleep(500);
  check('new run: the last run\'s map hides the empty screen', !(await visible('#empty')));
  await page.eval(`window.sortbotsRunStarting()`);
  await sleep(500);
  check('new run: the starting screen shows at once', await visible('#empty') && /Starting up/.test(await $text('#empty-title')), await $text('#empty-title'));
  check('new run: with a progress bar', await visible('#empty-boot'));
  check('new run: the old map is gone', !(await visible('#coverage')));
  check('new run: no robot still reads as online', await page.eval(`[...window.__operator.robots.values()].every((r) => !r.pose)`));
  await page.eval(`localStorage.clear()`); await load();
  await emit('/map', { info: { width: 4, height: 4, resolution: 0.5, origin: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }, data: new Array(16).fill(0) });
  await sleep(500);
  await page.eval(`window.sortbotsRunEnded()`);
  await sleep(500);
  check('new run: a test ending goes back to the empty screen', await visible('#empty') && !/Starting/.test(await $text('#empty-title')) && !(await visible('#coverage')), await $text('#empty-title'));
  await page.eval(`localStorage.clear()`); await load();

  // -- cards open by themselves, and side bars can be put away -----------------------------------
  console.log('\n--- panels ---');
  const anyId = await page.eval(`[...window.__operator.robots.keys()][0]`);
  await page.eval(`(() => { window.__noAutoOpen = false; const r = window.__operator.robots.get(${JSON.stringify(anyId)}); r.pose = { x: 0, y: 0, yaw: 0 }; r.linkAt = performance.now() + 60000; })()`);
  await sleep(600);
  check('panels: a robot coming online opens its details by itself', await page.eval(`!!document.querySelector('#fleet .robot.sel[data-id="${anyId}"] .cam')`));
  await click(`#fleet .robot[data-id="${anyId}"] .l1`);
  await sleep(600);
  check('panels: closing them keeps them closed', !(await page.eval(`!!document.querySelector('#fleet .robot.sel[data-id="${anyId}"]')`)));
  const stageW = () => page.eval(`document.getElementById('stage').getBoundingClientRect().width`);
  const w0 = await stageW();
  // Collapse (2026-11-20): the header's button, leaving a slim rail that reopens it; [ / ] too.
  await click('#collapse-right'); await sleep(200);
  check('panels: the task list collapses to a rail and the map takes its room', !(await visible('#right')) && await visible('#rail-right') && (await stageW()) > w0 + 200, String(await stageW()));
  check('panels: Stop all stays on screen', await page.eval(`document.getElementById('estop').getBoundingClientRect().right <= innerWidth`));
  await page.eval(`window.dispatchEvent(new KeyboardEvent('keydown', { key: '[' }))`); await sleep(200);
  check('panels: [ collapses the robot list, leaving the map the window less the two rails', !(await visible('#left')) && await visible('#rail-left') && Math.abs((await stageW()) - ((await page.eval(`innerWidth`)) - 48)) < 3, String(await stageW()));
  await load();
  check('panels: collapsed side bars stay collapsed after a reload', !(await visible('#left')) && !(await visible('#right')) && await visible('#rail-left'));
  await click('#rail-left'); await click('#rail-right'); await sleep(200);
  check('panels: and the rails bring them back', await visible('#left') && await visible('#right') && !(await visible('#rail-left')) && Math.abs((await stageW()) - w0) < 4, String(await stageW()));
  await page.eval(`localStorage.clear()`); await load();

  // -- 2D map / 3D cloud -----------------------------------------------------------------------
  console.log('\n--- 3d view ---');
  await page.send('Emulation.setDeviceMetricsOverride', { width: 1366, height: 768, deviceScaleFactor: 1, mobile: false });
  await page.eval(`localStorage.clear()`);
  await page.send('Page.navigate', { url: `http://127.0.0.1:${PORT}/operator.html` }); await sleep(1200);
  check('3d: the map starts in 2D', await visible('#map') && !(await visible('#cloud')));
  await click('#view [data-v="3d"]'); await sleep(300);
  check('3d: the toggle swaps the map for the cloud', await visible('#cloud') && !(await visible('#map')) && !(await visible('#tools')));
  const webgl = await page.eval(`!!document.querySelector('#cloud canvas')`);
  check('3d: subscribes to the fleet cloud while showing (or says WebGL is missing)',
        webgl ? await page.eval(`!!window.__topics['/fleet/recon_cloud']`) : /WebGL/.test(await $text('#cloud .cloud-info')), webgl ? 'webgl' : await $text('#cloud .cloud-info'));
  if (webgl) {
    // Two points with packed rgb, base64 like rosbridge sends them.
    const buf = Buffer.alloc(32); [[1, 2, 0.5, 0xff0000], [3, 4, 1.0, 0x00ff00]].forEach(([x, y, z, c], i) => { buf.writeFloatLE(x, i * 16); buf.writeFloatLE(y, i * 16 + 4); buf.writeFloatLE(z, i * 16 + 8); buf.writeUInt32LE(c, i * 16 + 12); });
    await emit('/fleet/recon_cloud', { width: 2, height: 1, point_step: 16, fields: [{ name: 'x', offset: 0 }, { name: 'y', offset: 4 }, { name: 'z', offset: 8 }, { name: 'rgb', offset: 12 }], data: buf.toString('base64') });
    await sleep(200);
    check('3d: a cloud message is decoded and counted', /^2 points/.test(await $text('#cloud .cloud-info')), await $text('#cloud .cloud-info'));
    await shot('3d-cloud');
  }
  check('3d: the 3D button\'s tooltip explains orbiting (no instruction text on the stage)', /orbit/.test(await page.eval(`document.querySelector('#view [data-v="3d"]').title`)));
  await load();
  check('3d: the chosen view survives a reload', await visible('#cloud'));
  await click('#view [data-v="2d"]'); await sleep(200);
  check('3d: back to 2D restores the map and tools', await visible('#map') && await visible('#tools') && !(await visible('#cloud')));

  // -- Drive view: the real base + D435 over serve.py --drive (operator_drive.js) -------------
  console.log('\n--- drive view ---');
  await page.eval(`localStorage.clear(); sessionStorage.removeItem('__fakeDrive')`); await load();
  check('drive: no Drive view unless serve.py offers it (--drive, localhost)', !(await visible('#view [data-v="drive"]')));
  await page.eval(`sessionStorage.setItem('__fakeDrive', JSON.stringify({ enabled: true, running: false, arm_board: false,
    speed_levels: [{ xy_mps: 0.1, theta_dps: 30 }, { xy_mps: 0.2, theta_dps: 60 }, { xy_mps: 0.3, theta_dps: 90 }],
    onStart: { camera: { ok: true, fps: 29.7, error: null }, base: { ok: false, error: 'wheel servos {9, 10, 11}: missing id 11', ids: { l: 9, b: 10, r: 11 }, port: '/dev/ttyACM0' } } }))`);
  await load();
  check('drive: offered when serve.py says this browser may drive', await visible('#view [data-v="drive"]'));
  check('drive: the view is called Robot, not the map tool\'s "Drive"', (await $text('#view [data-v="drive"]')) === 'Robot');
  check('drive: the map\'s empty screen points to the Robot view', await page.eval(`!document.getElementById('empty-robot').hidden`));
  await click('#view [data-v="drive"]'); await sleep(200); await load();
  check('drive: the Robot view is reopened on reload when it was the last one', await visible('#driveview'));
  await click('#view [data-v="2d"]'); await sleep(200);
  await click('#empty-robot'); await sleep(200);
  check('drive: its button opens the Robot view', await visible('#driveview'));
  await click('#view [data-v="2d"]'); await sleep(200);
  await click('#view [data-v="drive"]'); await sleep(300);
  check('drive: the view swaps the map for the camera', await visible('#driveview') && !(await visible('#map')) && !(await visible('#tools')));
  check('drive: not started says so, offers one Start, and the arm light says it is unplugged', /Not started/.test(await $text('#dv-msg')) && /no arm plugged in/.test(await $text('#dv-msg'))
        && await visible('#dv-connect') && !(await visible('#dv-disconnect')) && /No arm/.test(await $text('#dv-arm')), await $text('#dv-msg'));
  check('drive: the map\'s "not running" overlay stays off the camera', !(await visible('#empty')) && !(await visible('#link-down')));
  await click('#dv-connect'); await sleep(1300);
  check('drive: no arm: Start drives the camera and wheels in the same view, without asking, and says why', await visible('#dv-disconnect') && !(await visible('#dv-connect'))
        && await visible('#driveview') && /arm isn't plugged in/.test(await $text('#dv-err')), await $text('#dv-err'));
  check('drive: camera frames are shown', /url\(/.test(await page.eval(`document.querySelector('#driveview .pic').style.backgroundImage`)) && /fps/.test(await $text('#dv-cam')));
  check('drive: a wheel bus problem is spelled out, camera still up', /missing id 11/.test(await $text('#dv-err')) && await visible('#dv-err')
        && (await page.eval(`document.getElementById('dv-base').className`)).includes('bad'), await $text('#dv-err'));
  await shot('drive-view');
  // A fake standard-mapping pad: axes [lx, ly, rx, ry], buttons by index (7 = RT, 12/13 = d-pad).
  await page.eval(`window.__pad = { id: 'Xbox Wireless Controller (STANDARD GAMEPAD)', connected: true, mapping: 'standard',
      axes: [0, -1, 0, 0], buttons: Array.from({ length: 17 }, () => ({ pressed: false, value: 0 })) };
    Object.defineProperty(navigator, 'getGamepads', { configurable: true, value: () => [window.__pad] });
    window.__drivePosts = [];`);
  await sleep(400);
  check('drive: a stick without the RT deadman sends nothing', (await page.eval(`window.__drivePosts.length`)) === 0 && /Hold RT/.test(await $text('#dv-cmd')));
  check('drive: the pad is named', /Xbox Wireless Controller/.test(await $text('#dv-pad')), await $text('#dv-pad'));
  await page.eval(`window.__pad.buttons[7] = { pressed: true, value: 1 }; window.__drivePosts = []`); await sleep(500);
  const dvDriving = await page.eval(`window.__drivePosts`);
  check('drive: RT + left stick up drives forward at speed 1, ~20 Hz', dvDriving.length >= 6 && dvDriving.every((c) => c.x === 0.1 && c.y === 0 && c.w === 0), `${dvDriving.length} posts, last ${JSON.stringify(dvDriving.at(-1))}`);
  check('drive: the readout shows the live command', /forward 0\.10/.test(await $text('#dv-cmd')) && (await page.eval(`document.getElementById('dv-live').classList.contains('on')`)));
  await page.eval(`window.__pad.buttons[12] = { pressed: true, value: 1 }`); await sleep(150);
  await page.eval(`window.__pad.buttons[12] = { pressed: false, value: 0 }`); await sleep(200);
  check('drive: d-pad up is one speed level per press', (await page.eval(`window.__drivePosts.at(-1).x`)) === 0.2 && /Speed 2\/3/.test(await $text('#dv-level')));
  await page.eval(`window.__pad.axes = [-1, 0, 0.5, 0]`); await sleep(150);
  const dvStrafe = await page.eval(`window.__drivePosts.at(-1)`);
  check('drive: left stick left strafes left, right stick right turns clockwise', dvStrafe.x === 0 && dvStrafe.y === 0.2 && dvStrafe.w < 0, JSON.stringify(dvStrafe));
  await page.eval(`window.__pad.axes = [0.7, -0.7, 0, 0]`); await sleep(150);
  const dvDiag = await page.eval(`window.__drivePosts.at(-1)`);
  check('drive: a diagonal is no faster than straight', Math.hypot(dvDiag.x, dvDiag.y) <= 0.2 + 1e-3, JSON.stringify(dvDiag));
  await page.eval(`window.__pad.buttons[7] = { pressed: false, value: 0 }`); await sleep(150);
  const dvN1 = await page.eval(`window.__drivePosts.length`); await sleep(400);
  const dvLast = await page.eval(`window.__drivePosts.at(-1)`);
  check('drive: letting go of RT sends one stop, then nothing', dvLast.x === 0 && dvLast.y === 0 && dvLast.w === 0 && (await page.eval(`window.__drivePosts.length`)) === dvN1, `${JSON.stringify(dvLast)}`);
  await page.eval(`Object.defineProperty(navigator, 'getGamepads', { configurable: true, value: () => [] }); window.__drivePosts = []; window.__published.length = 0`);
  await page.send('Input.dispatchKeyEvent', { type: 'keyDown', key: 'w', code: 'KeyW', text: 'w' }); await sleep(250);
  const dvKeyed = await page.eval(`window.__drivePosts.at(-1)`);
  await page.send('Input.dispatchKeyEvent', { type: 'keyUp', key: 'w', code: 'KeyW' }); await sleep(150);
  check('drive: no pad, W drives forward while held and stops on release',
        dvKeyed && dvKeyed.x > 0 && (await page.eval(`window.__drivePosts.at(-1).x`)) === 0, JSON.stringify(dvKeyed));
  check('drive: WASD in the Drive view never reaches a ROS robot\'s cmd_vel', !(await page.eval(`window.__published.some((p) => /cmd_vel/.test(p.topic))`)));
  await page.eval(`Object.defineProperty(navigator, 'getGamepads', { configurable: true, value: () => [window.__pad] }); window.__pad.buttons[7] = { pressed: true, value: 1 }`);
  await sleep(200);
  await click('#view [data-v="2d"]'); await sleep(150);
  const dvN2 = await page.eval(`window.__drivePosts.length`); await sleep(400);
  check('drive: leaving the view stops driving, even with RT still held', (await page.eval(`window.__drivePosts.length`)) === dvN2
        && (await page.eval(`window.__drivePosts.at(-1).x`)) === 0 && await visible('#map'));
  await click('#view [data-v="drive"]'); await sleep(200);
  await page.eval(`window.__pad.buttons[7] = { pressed: false, value: 0 }`); await sleep(150);
  await click('#dv-disconnect'); await sleep(400);
  check('drive: Stop stops it (no arm: no question asked)', (await page.eval(`!!window.__driveStopped`)) && await visible('#dv-connect'));
  await page.eval(`window.__pad.buttons[0] = { pressed: true, value: 1 }`); await sleep(150);
  await page.eval(`window.__pad.buttons[0] = { pressed: false, value: 0 }`); await sleep(150);
  check('drive: A without the arm running says what it needs, and sends nothing', /needs the arm/.test(await $text('#dv-err'))
        && !(await page.eval(`(window.__drivePicks || []).length`)) && !(await visible('#dv-pick')), await $text('#dv-err'));
  // handeye pick running: it owns the hardware, the view goes through it, A is pick-and-place.
  await page.eval(`sessionStorage.setItem('__fakeDrive', JSON.stringify({ enabled: true, running: true, backend: 'handeye',
    speed_levels: [{ xy_mps: 0.1, theta_dps: 30 }, { xy_mps: 0.2, theta_dps: 60 }, { xy_mps: 0.3, theta_dps: 90 }],
    camera: { ok: true }, base: { ok: true }, pick: { flag: 'HELD', state: 'lock', title: 'Pick: lock the target', msg: '', place_set: true } }))`);
  await load(); await click('#view [data-v="drive"]'); await sleep(400);
  check('drive (handeye): Pick & place, Abort and Stop offered, no Start', await visible('#dv-pick') && await visible('#dv-abort')
        && !(await visible('#dv-connect')) && await visible('#dv-disconnect'));
  check('drive (handeye): the pick\'s state is shown', /HELD/.test(await $text('#dv-pickst')) && /lock the target/.test(await $text('#dv-pickst')), await $text('#dv-pickst'));
  await shot('drive-view-handeye');
  await page.eval(`window.__pad = { id: 'Xbox Wireless Controller (STANDARD GAMEPAD)', connected: true, mapping: 'standard', axes: [0, 0, 0, 0],
      buttons: Array.from({ length: 17 }, () => ({ pressed: false, value: 0 })) };
    Object.defineProperty(navigator, 'getGamepads', { configurable: true, value: () => [window.__pad] }); window.__drivePicks = [];`);
  await sleep(150);
  await page.eval(`window.__pad.buttons[0] = { pressed: true, value: 1 }`); await sleep(400);
  check('drive (handeye): pad A is ONE pick-and-place, however long it is held', JSON.stringify(await page.eval(`window.__drivePicks`)) === '["pick"]', JSON.stringify(await page.eval(`window.__drivePicks`)));
  await page.eval(`window.__pad.buttons[0] = { pressed: false, value: 0 }; window.__pad.buttons[1] = { pressed: true, value: 1 }`); await sleep(200);
  check('drive (handeye): pad B aborts', (await page.eval(`window.__drivePicks.at(-1)`)) === 'abort');
  await page.eval(`window.__pad.buttons[1] = { pressed: false, value: 0 }; window.__fakeDrive.pick = { flag: 'DESCENDING', state: 'planned', title: 'Pick: plan ready', msg: 'descending' }`);
  await sleep(800);
  check('drive (handeye): the arm light is on', (await page.eval(`document.getElementById('dv-arm').className`)).includes('ok'));
  check('drive (handeye): Stop is offered', await visible('#dv-disconnect'));
  await page.eval(`window.confirm = () => false`);
  await click('#dv-disconnect'); await sleep(200);
  check('drive (handeye): Stop arm asks first (torque goes off), and a No stops nothing', !(await page.eval(`!!window.__pickStopped`)));
  await page.eval(`window.confirm = () => true`);
  check('drive (handeye): while the arm moves the status is marked and Pick is greyed out', (await page.eval(`document.getElementById('dv-pickst').classList.contains('moving')`))
        && (await page.eval(`document.getElementById('dv-pick').disabled`)));
  await click('#dv-disconnect'); await sleep(600);
  check('drive (handeye): Stop (confirmed) quits the pick; Start is back', (await page.eval(`!!window.__pickStopped`)) && await visible('#dv-connect'));
  await page.eval(`window.__fakeDrive.arm_board = true`); await sleep(700);
  check('drive: arm plugged in: the light and the message say Start runs the pick', /Arm/.test(await $text('#dv-arm')) && !/No arm/.test(await $text('#dv-arm'))
        && /pick program/.test(await $text('#dv-msg')), await $text('#dv-msg'));
  await page.eval(`window.confirm = () => false`);
  await click('#dv-connect'); await sleep(200);
  check('drive: Start arm asks first (the arm moves to rest), and a No starts nothing', !(await page.eval(`!!window.__pickStarted`)));
  await page.eval(`window.confirm = () => true`);
  await click('#dv-connect'); await sleep(900);
  check('drive: Start arm starts the pick and shows it booting', (await page.eval(`!!window.__pickStarted`)) && /Starting the arm/.test(await $text('#dv-msg'))
        && /loading the camera/.test(await $text('#dv-msg')) && !(await visible('#dv-connect')) && await visible('#dv-disconnect'), await $text('#dv-msg'));
  await page.eval(`sessionStorage.removeItem('__fakeDrive'); localStorage.clear()`); await load();

  // -- light / dark: follows the system until the toggle pins a choice ------------------------
  console.log('\n--- theme ---');
  const bodyBg = () => page.eval(`getComputedStyle(document.body).backgroundColor`);
  const emulate = (scheme) => page.send('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: scheme }] });
  await page.send('Emulation.setDeviceMetricsOverride', { width: 1366, height: 768, deviceScaleFactor: 1, mobile: false });
  await page.eval(`localStorage.clear()`);
  await emulate('dark'); await load();
  check('theme: dark system setting gives dark by default', (await bodyBg()) === 'rgb(15, 18, 21)', await bodyBg());
  check('theme: toggle offers the other mode', (await page.eval(`document.getElementById('theme').title`)) === 'Switch to light mode');
  await emit('/map', grid(60, 40, 0.5, -10, -10));
  await emit('/tf', tf('map', `${r0}/base_link`, -3, 2, 0.5)); await sleep(500);
  check('theme: map canvas uses the dark palette', (await page.eval(`(() => { const c = document.getElementById('map'); const d = window.devicePixelRatio || 1; return Array.from(c.getContext('2d').getImageData(4, 4, 1, 1).data).join(','); })()`)) === '15,18,21,255');
  await shot('dark-fleet');
  await click('#theme'); await sleep(200);
  check('theme: clicking pins light', (await page.eval(`document.documentElement.dataset.theme`)) === 'light' && (await bodyBg()) === 'rgb(242, 243, 244)', await bodyBg());
  await load();
  check('theme: the pinned choice survives a reload, even against the system setting', (await bodyBg()) === 'rgb(242, 243, 244)');
  await page.eval(`localStorage.clear()`); await emulate('light'); await load();
  check('theme: light system setting gives light by default', (await bodyBg()) === 'rgb(242, 243, 244)');
  await click('#theme'); await sleep(200);
  check('theme: clicking in light mode pins dark', (await page.eval(`document.documentElement.dataset.theme`)) === 'dark' && (await bodyBg()) === 'rgb(15, 18, 21)');
  await page.eval(`window.__emit('/map', ${JSON.stringify(grid(60, 40, 0.5, -10, -10))})`);
  await click('#empty-go'); await sleep(700); await shot('dark-session-panel');
  await emulate('no-override');

  // -- the fleet hub: one page, one rosbridge per robot (serve.py --hub, webui/hub.py) ------------
  console.log('\n--- fleet hub ---');
  const W0 = 'ws://worker.test:9090', U1 = 'ws://ugv.test:9090';
  await page.eval(`sessionStorage.setItem('__hubTest', JSON.stringify({ robots: [
    { id: 'robot_0', role: 'worker', name: 'Jetson', console: 'http://worker.test:8081', rosbridge: '${W0}' },
    { id: 'robot_1', role: 'support', name: 'UGV', console: 'http://ugv.test:8081', rosbridge: '${U1}' }] }))`);
  await page.send('Page.navigate', { url: `http://127.0.0.1:${PORT}/operator.html` }); await sleep(1500);
  check('hub: one rosbridge per robot, none to the page\'s own host',
        await page.eval(`JSON.stringify(window.__rosUrls) === JSON.stringify(['${W0}', '${U1}'])`), await page.eval(`JSON.stringify(window.__rosUrls)`));
  check('hub: each robot\'s topics go to its own rosbridge only', await page.eval(`(() => {
    const s = new Set(window.__subsVia);
    return s.has('${U1}|/robot_1/base_status') && !s.has('${W0}|/robot_1/base_status')
        && s.has('${W0}|/robot_0/base_status') && !s.has('${U1}|/robot_0/base_status');
  })()`));
  check('hub: global topics come in from every robot', await page.eval(`(() => {
    const s = new Set(window.__subsVia);
    return ['/tf', '/tf_static', '/map_anchors', '/map'].every((t) => s.has('${W0}|' + t) && s.has('${U1}|' + t));
  })()`));
  await page.eval(`window.__emitVia('${U1}', '/map', ${JSON.stringify(grid(20, 20, 0.5, 0, 0))})`); await sleep(100);
  check('hub: another robot\'s /map is not drawn over the first robot\'s', await page.eval(`!window.__operator.lastMap`));
  await page.eval(`window.__emitVia('${W0}', '/map', ${JSON.stringify(grid(30, 20, 0.5, 0, 0))})`); await sleep(100);
  check('hub: with nothing selected, the first robot\'s /map is drawn', await page.eval(`(window.__operator.lastMap || {}).info?.width === 30`));
  await page.eval(`window.__operator.select('robot_1')`); await sleep(100);
  await page.eval(`window.__emitVia('${U1}', '/map', ${JSON.stringify(grid(20, 20, 0.5, 0, 0))})`); await sleep(100);
  check('hub: selecting a robot draws its /map', await page.eval(`(window.__operator.lastMap || {}).info?.width === 20`));
  await page.eval(`window.__published.length = 0; window.__operator.select(null)`);
  // Connected, no robot stack (2026-12-08): worker2's rosbridge answered while its run had failed
  // for want of a D435. Its card is greyed with its console's reason, not "Offline".
  await page.eval(`window.__fakeSession = { state: 'failed', phase: 'failed', phase_label: 'failed', session_id: 's1', scenario: 'real_map_fresh',
    error: 'run_robot.sh exited 1 — see the log above', reason: 'no RealSense D435 (8086:0b07) on USB' }`);
  await page.eval(`window.__rosByUrl['${W0}'].__h.connection()`);
  await sleep(5600);   // the hub polls each robot's console every 5 s
  const card0 = `document.querySelector('#fleet .robot[data-id="robot_0"]')`;
  check('hub: a connected robot with no stack is greyed, not offline', await page.eval(`(() => { const c = ${card0};
    return !!c && c.classList.contains('standby') && !c.classList.contains('offline') && c.querySelector('.tag').textContent === 'connected'; })()`),
        await page.eval(`(${card0} || {}).className`));
  check('hub: its card says why, from its console', await page.eval(`((${card0} || document).querySelector('.standby-note') || {}).textContent === 'no RealSense D435 (8086:0b07) on USB'`),
        await page.eval(`((${card0} || document).querySelector('.standby-note') || {}).textContent`));
  await page.eval(`window.__rosByUrl['${W0}'].__h.close()`); await sleep(100);
  check('hub: its link dropping makes it offline again', await page.eval(`(${card0} || { classList: { contains: () => false } }).classList.contains('offline')`));
  await page.eval(`window.__fakeSession = null`);
  await page.eval(`sessionStorage.removeItem('__hubTest')`);

  check('no uncaught page errors', pageErrors.length === 0, pageErrors.join('; '));
  page.close();
  if (SCREENSHOT_DIR) console.log(`\nscreenshots: ${SCREENSHOT_DIR}`);
  const failed = results.filter((r) => !r.pass);
  console.log(`\n${results.length - failed.length}/${results.length} checks passed`);
  if (failed.length) { console.log('\nFAILED:'); for (const f of failed) console.log(`  - ${f.name}${f.detail ? `  (${f.detail})` : ''}`); }
  process.exit(failed.length ? 1 : 0);
}

main().catch((err) => { console.error('\nharness error:', err.message); cleanup(); process.exit(3); });
