// Reconstruction mode of the 3D view (operator_cloud.js; "Drop point" until 2026-12-12, and
// still `drop` in ids, job kinds and ?recon=drop): a clean model of a SAVED map that the
// operator orbits around and clicks to say where a robot sets its package down.
//
// The splat is no good for this (2026-12-03): wherever the head camera never looked it is fog,
// so zoomed out the operator sees mostly floaters, and a gaussian has no surface for a click
// to land on. The model here is built by the splat worker from the same keyframes
// (splat/dropmodel.py, a `kind: "drop"` job, about a minute, no GPU): only voxels several
// keyframes agree on, cropped between the floor and the roof, plus the flat tops a package
// can sit on. Those tops are what the view highlights under the pointer and what a click
// hits; a click anywhere else does nothing, so there is no "drop in mid-air".
//
// The camera is held to the model: the orbit point stays over its floor plan, it never goes
// under the floor, and it can't zoom out further than the whole map. Nothing outside the
// model exists in this view, so there is nothing noisy to zoom out to.
//
// What it LOOKS like is the cubes themselves, the model a drop is checked against. From
// 2026-12-07 the map's Gaussian splat was drawn behind them as the picture; that went with
// the Splat mode on 2026-12-12 (operator_cloud.js): one model to look at, not two.
//
// A confirmed click becomes the same task as the 2D map's Drop tool (task_manager's drop
// task, {drop: {x, y, cls}}), plus the surface's height and id for the operator's record.
//
// The waypoints are here too (2026-12-04): each one an arrow on the floor pointing along its
// heading, with its name. "+ Waypoint" adds one (click the floor, drag for the heading), and
// a waypoint can take a `place`: the spot on a NEARBY surface the arm sets a package down
// on from there (maps_lib.validate_waypoints), drawn as a dashed line to a ring on that top.
//
// window.sortbotsDrop = { createPanel(ctx, ui, hooks), parseModel(meta, buffer), surfaceGeometry,
//                        nearbySurfaces(surfaces, voxel, x, y, maxDist), BIN_STRIDE }

(() => {
  "use strict";

  const BIN_STRIDE = 10;           // splat/dropmodel.py BIN_DTYPE: int16 x3, uint8 rgb, pad
  const POLL_MS = 3000;
  // "No chairs": a build that offers only tops from this height up (splat/worker.py
  // MIN_HEIGHT_RANGE). Chair seats sit 0.43-0.55 m, lab benches 0.75-0.9 m (seh5040, 2026-12-08).
  const NO_CHAIRS_MIN_HEIGHT = 0.6;
  const NO_CHAIRS_KEY = "sortbots.dropNoChairs";
  // The Voxel slider: the next Build's cube size in cm (splat/worker.py VOXEL_RANGE holds the
  // limits; the slider's own min/max in operator.html repeat them). The model is cut into
  // cubes on the worker from the keyframes' depth, so a new size is a rebuild (about a
  // minute), not a redraw.
  const VOXEL_KEY = "sortbots.dropVoxelCm";
  const voxelCm = (ui) => (ui.voxel ? Math.min(8, Math.max(1, Number(ui.voxel.value) || 4)) : null);
  const TERMINAL = ["done", "failed", "cancelled"];
  const DOWN_MSG = "Splat worker not running. Start it on the workstation: scripts/splat.sh serve";
  const SURF = 0x2bb3a3, SURF_HOVER = 0x6ff2df; // teal on the dark scene, brighter under the pointer
  const CLICK_PX = 5;              // a press that moves more than this was an orbit, not a click
  const WP = 0xf5a524, WP_SEL = 0xffd27a; // waypoint amber, brighter when open
  const NEAR_M = 1.5;              // nearbySurfaces' default reach
  const PLACE_MAX_M = 2.0;         // a place further from its waypoint is refused (maps_lib.PLACE_MAX_DIST_M)
  const MIN_DRAG_M = 0.15;         // a shorter drag sets no heading (0 = map +x)
  const ROT_R = 0.46;              // the open waypoint's rotation ring, just outside the robot (m)
  const ROBOT_URL = "vendor/xlerobot.bin"; // scripts/bake_robot_model.py: the URDF's meshes, base_link frame
  const ROT_SNAP = Math.PI / 12;   // Shift while turning: 15° steps
  const plural = (n, w) => `${n.toLocaleString()} ${w}${n === 1 ? "" : "s"}`;

  // drop.json + drop.bin -> {meta, positions Float32Array (cube centres), colors Float32Array}.
  // Pure, for the tests.
  function parseModel(meta, buffer) {
    const n = Math.floor(buffer.byteLength / BIN_STRIDE);
    if (meta.count != null && meta.count !== n) throw new Error(`drop.bin holds ${n} voxels, drop.json says ${meta.count}`);
    const dv = new DataView(buffer);
    const v = meta.voxel;
    const pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) {
      const b = i * BIN_STRIDE;
      pos[i * 3] = (dv.getInt16(b, true) + 0.5) * v;
      pos[i * 3 + 1] = (dv.getInt16(b + 2, true) + 0.5) * v;
      pos[i * 3 + 2] = (dv.getInt16(b + 4, true) + 0.5) * v;
      // A little darker than life: the surfaces drawn over them are the thing to see.
      col[i * 3] = dv.getUint8(b + 6) / 255 * 0.8;
      col[i * 3 + 1] = dv.getUint8(b + 7) / 255 * 0.8;
      col[i * 3 + 2] = dv.getUint8(b + 8) / 255 * 0.8;
    }
    return { meta, positions: pos, colors: col, count: n };
  }

  // The model's cubes drawn at a bigger size: every cube centre falls into a cell of `size`
  // metres, a cell with any cube in it is drawn at its centre in the mean of their colours.
  // Only ever coarser than the build: what a smaller cube would show was never measured
  // apart, so a finer look is a rebuild (Build), not a redraw. Pure, for the tests.
  function regrid(positions, colors, size) {
    const cells = new Map();
    const n = positions.length / 3;
    for (let i = 0; i < n; i++) {
      const x = Math.floor(positions[i * 3] / size), y = Math.floor(positions[i * 3 + 1] / size), z = Math.floor(positions[i * 3 + 2] / size);
      // 17 bits an axis (2.6 km of 2 cm cells): one number as the key, no string per cube,
      // and under 2^53. 21 bits an axis ran past a double's integers and merged cells that
      // were metres apart: 15 k cubes at 8 cm where there are 70 k (2026-12-12).
      const k = (x + 65536) * 17179869184 + (y + 65536) * 131072 + (z + 65536);
      let c = cells.get(k);
      if (!c) { c = [x, y, z, 0, 0, 0, 0]; cells.set(k, c); }
      c[3] += colors[i * 3]; c[4] += colors[i * 3 + 1]; c[5] += colors[i * 3 + 2]; c[6]++;
    }
    const pos = new Float32Array(cells.size * 3), col = new Float32Array(cells.size * 3);
    let j = 0;
    for (const c of cells.values()) {
      pos[j] = (c[0] + 0.5) * size; pos[j + 1] = (c[1] + 0.5) * size; pos[j + 2] = (c[2] + 0.5) * size;
      col[j] = c[3] / c[6]; col[j + 1] = c[4] / c[6]; col[j + 2] = c[5] / c[6];
      j += 3;
    }
    return { positions: pos, colors: col, count: cells.size };
  }

  // vendor/xlerobot.bin -> {positions Float32Array (m), colors Float32Array, index Uint32Array}.
  // Pure, for the tests. Layout: scripts/bake_robot_model.py.
  function parseRobot(buffer) {
    const dv = new DataView(buffer);
    const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
    if (magic !== "SBRM" || dv.getUint32(4, true) !== 1) throw new Error("not a robot model (SBRM v1)");
    const nv = dv.getUint32(8, true), nt = dv.getUint32(12, true);
    const want = 16 + nv * 6 + nv * 4 + nt * 12;
    if (buffer.byteLength !== want) throw new Error(`robot model is ${buffer.byteLength} bytes, header says ${want}`);
    const positions = new Float32Array(nv * 3), colors = new Float32Array(nv * 3);
    let o = 16;
    for (let i = 0; i < nv * 3; i++, o += 2) positions[i] = dv.getInt16(o, true) / 1000;
    for (let i = 0; i < nv; i++, o += 4) {
      colors[i * 3] = dv.getUint8(o) / 255; colors[i * 3 + 1] = dv.getUint8(o + 1) / 255; colors[i * 3 + 2] = dv.getUint8(o + 2) / 255;
    }
    const index = new Uint32Array(buffer.slice(o, o + nt * 12));
    return { positions, colors, index, count: nv, triangles: nt };
  }

  // The cubes of each surface's own top, in the surface colour: a copy of `colors` with every
  // cube over one of a surface's cells and within a band of its height blended toward
  // `rgb` (0..1). The sheet drawn at a top's measured height lies INSIDE its cube layer
  // (the height most keyframes saw, not the layer's upper face), so the cubes over it
  // showed through as grey speckle and a table read as patches (2026-12-12). Pure.
  function tintSurfaces(positions, colors, surfaces, voxel, rgb, mix = 0.55) {
    const out = new Float32Array(colors);
    const at = new Map();
    for (const s of surfaces || []) {
      for (const [i, j] of s.cells) {
        const k = (i + 65536) * 131072 + (j + 65536);
        const zs = at.get(k);
        if (zs) zs.push(s.z); else at.set(k, [s.z]);
      }
    }
    if (!at.size) return out;
    const band = Math.max(0.06, 1.5 * voxel);
    for (let n = 0, o = 0; o < positions.length; n++, o += 3) {
      const zs = at.get((Math.floor(positions[o] / voxel) + 65536) * 131072 + (Math.floor(positions[o + 1] / voxel) + 65536));
      if (!zs || !zs.some((z) => Math.abs(positions[o + 2] - z) <= band)) continue;
      for (let c = 0; c < 3; c++) out[o + c] = out[o + c] * (1 - mix) + rgb[c] * mix;
    }
    return out;
  }

  // One surface's cells -> triangle positions (two per cell) just over its top. Pure.
  function surfaceGeometry(s, voxel, lift = 0.01) {
    const out = new Float32Array(s.cells.length * 18);
    const z = s.z + lift;
    let k = 0;
    for (const [i, j] of s.cells) {
      const x0 = i * voxel, y0 = j * voxel, x1 = x0 + voxel, y1 = y0 + voxel;
      for (const [x, y] of [[x0, y0], [x1, y0], [x1, y1], [x0, y0], [x1, y1], [x0, y1]]) {
        out[k++] = x; out[k++] = y; out[k++] = z;
      }
    }
    return out;
  }

  // Surfaces within maxDist of (x, y), nearest first, each with the point on it nearest to
  // (x, y): [{s, dist, x, y}]. The distance is to the nearest CELL, not the centre, so a long
  // shelf beside the waypoint is near even when its middle is metres away. Pure.
  function nearbySurfaces(surfaces, voxel, x, y, maxDist = NEAR_M) {
    const out = [];
    for (const s of surfaces) {
      const [x0, y0, x1, y1] = s.bbox || [-Infinity, -Infinity, Infinity, Infinity];
      if (x < x0 - maxDist || x > x1 + maxDist || y < y0 - maxDist || y > y1 + maxDist) continue;
      let best = Infinity, bx = 0, by = 0;
      for (const [i, j] of s.cells) {
        const cx = (i + 0.5) * voxel, cy = (j + 0.5) * voxel, d = Math.hypot(cx - x, cy - y);
        if (d < best) { best = d; bx = cx; by = cy; }
      }
      if (best <= maxDist) out.push({ s, dist: best, x: bx, y: by });
    }
    return out.sort((a, b) => a.dist - b.dist);
  }

  // Square points sized in metres, but never under minPx: a voxel model framed from far out
  // otherwise falls below a pixel and the map reads as empty (operator_cloud.js, same trap).
  const VERT = `
    attribute vec3 vcol;
    varying vec3 vColor;
    uniform float size, scale, minPx;
    void main() {
      vColor = vcol;
      vec4 mv = modelViewMatrix * vec4(position, 1.0);
      gl_Position = projectionMatrix * mv;
      gl_PointSize = max(minPx, size * scale / -mv.z);
    }`;
  const FRAG = `
    varying vec3 vColor;
    void main() { gl_FragColor = vec4(vColor, 1.0); }`;

  // ctx: {THREE, scene, camera, controls, canvas, renderer}; ui: {ctl, pick, mapSel, build,
  // status, msg, pop, popAt, popCls, popWho, popGo, popCancel, hint, wpAdd, wpop, wpTitle,
  // wpName, wpHead, wpPlace, wpClear, wpCls, wpSave, wpCancel, wpDrop}; hooks: {requestRender(), setInfo(t), ops} where ops is the operator view's
  // {selected(), nameOf(id), colorOf(id), surfaceClasses(), queueDrop(drop, park?), waypoints(),
  // nextWaypointName(), saveWaypoint(wp, prevName)}.
  // "local" when the worker runs on the host that serves this page (sim: the workstation
  // does both), else this page's origin, which the worker pulls the map's pose graph from
  // (real: the Jetson's serve.py, GET /api/maps/<name>/db). Pure, for the tests.
  function sourceFor(worker, loc) {
    const loopback = (h) => h === "localhost" || h === "127.0.0.1" || h === "::1" || h === "[::1]";
    const wh = new URL(worker).hostname;
    const ph = loc.hostname;
    return wh === ph || (loopback(wh) && loopback(ph)) ? "local" : loc.origin;
  }

  // The worker's base URL: ?splat_worker=, else configs/splat.yaml's worker_url via serve.py
  // (it is the splat worker, splat/worker.py, that builds drop models). Only a found URL is
  // kept: with none configured, the next call asks again.
  // offer: which maps this console's Reconstruction lists and which it opens on
  // (configs/splat.yaml `reconstruction`, for this console's platform); maps null = all.
  let workerFound = null, offer = { maps: null, def: null }, offerAsked = false;
  async function resolveWorker() {
    if (workerFound && offerAsked) return workerFound;
    let url = new URLSearchParams(location.search).get("splat_worker");
    try {
      const res = await fetch("/api/splat/config");
      if (res.ok) {
        const c = await res.json();
        if (!url) url = c.worker_url;
        offer = { maps: Array.isArray(c.maps) ? c.maps : null, def: c.default_map || null };
        offerAsked = true;
      }
    } catch (e) { /* older serve.py: no endpoint */ }
    workerFound = url ? String(url).replace(/\/+$/, "") : null;
    return workerFound;
  }
  // One entry a map, its newest model (the worker lists newest first), and on a console
  // with a short list only those maps, in the list's order. Pure, for the tests.
  function offered(drops, maps) {
    const first = new Map();
    for (const d of drops) if (!first.has(d.map)) first.set(d.map, d);
    if (!maps) return [...first.values()];
    return maps.filter((m) => first.has(m)).map((m) => first.get(m));
  }

  function createPanel(ctx, ui, hooks) {
    const { THREE, scene, camera, controls, canvas } = ctx;
    const root = new THREE.Group();
    root.visible = false;
    scene.add(root);
    let model = null, loadedUrl = null, points = null, timer = null, active = false;
    let reachable = null, hover = null, picked = null, press = null, savedLimits = null;
    const surfMeshes = [];
    // The look: the voxel model itself (the default since 2026-12-12), or the map's Gaussian
    // splat as the picture with the surfaces and waypoints over it (hooks.backdrop,
    // operator_cloud.js). The switch shows only when the worker has a splat of this map.
    let modelMap = null, lookSeq = 0, splatBehind = false, wantSplat = false;
    try { wantSplat = localStorage.getItem("sortbots.dropLook") === "splat"; } catch (e) { /* voxels */ }
    const seen = new Map(); // job id -> state, to notice "done"
    const ray = new THREE.Raycaster();
    const pin = makePin();
    root.add(pin);
    const wpGroup = new THREE.Group();
    root.add(wpGroup);
    // The robot drawn at each waypoint: one shared geometry, loaded once; null until then
    // (or for good, if the file is missing), when a waypoint is drawn without it.
    let robotGeo = null, robotMat = null, robotLoading = null;
    // The Robots toggle (2026-12-14): the robot models stand over the benches and hide the
    // drop rings and the tops behind them in a demo view; off, a waypoint is its floor arrow.
    let showBots = true;
    try { showBots = localStorage.getItem("sortbots.dropBots") !== "0"; } catch (e) { /* shown */ }
    const lights = [new THREE.HemisphereLight(0xffffff, 0x404040, 0.9), new THREE.DirectionalLight(0xffffff, 0.6)];
    lights[1].position.set(2, -3, 5);
    root.add(...lights);
    function loadRobot() {
      if (robotLoading) return robotLoading;
      robotLoading = fetch(ROBOT_URL).then((r) => (r.ok ? r.arrayBuffer() : Promise.reject(new Error(r.status)))).then((buf) => {
        const m = parseRobot(buf);
        robotGeo = new THREE.BufferGeometry();
        robotGeo.setAttribute("position", new THREE.BufferAttribute(m.positions, 3));
        robotGeo.setAttribute("color", new THREE.BufferAttribute(m.colors, 3));
        robotGeo.setIndex(new THREE.BufferAttribute(m.index, 1));
        robotGeo.computeVertexNormals();
        robotGeo.computeBoundingSphere();
        robotMat = new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide }); // the URDF meshes are open shells
        drawWaypoints();
      }).catch(() => { /* no model: waypoints keep the disc and chevron */ });
      return robotLoading;
    }
    let tool = "drop";            // "drop": click a surface | "wp": click + drag the floor for a waypoint
    let wpDraft = null;           // {name, x, y, yaw, place, prev}: the waypoint the popover edits
    let wpDrag = null;            // {x, y}: the press point while dragging a new waypoint's heading
    let rotDrag = false;          // turning the open waypoint by its ring
    let rotPick = null;           // the ring's (invisible, wider) click target
    let wpList = [];

    const status = (text, title) => { ui.status.textContent = text || ""; ui.status.title = title || ""; ui.status.hidden = !text; };
    const message = (text) => { ui.msg.textContent = text || ""; ui.msg.hidden = !text; };

    async function wfetch(path, opts) {
      const base = await resolveWorker();
      if (!base) throw new Error("no splat worker configured (configs/splat.yaml worker_url)");
      const res = await fetch(base + path, opts);
      if (!res.ok) {
        const body = await res.json().catch(() => ({}));
        throw new Error(body.error || `${res.status} ${res.statusText}`);
      }
      return res;
    }

    function setReachable(ok, err) {
      reachable = ok;
      ui.pick.disabled = !ok;
      if (!ok) {
        ui.build.disabled = true;
        status("worker unreachable", String((err && err.message) || err || ""));
        if (!model) message(DOWN_MSG);
      }
    }

    // The map the running session uses (/api/session map_name, a saved map only). When a session
    // starts on a map, the view switches to that map's model once, and Build offers that map;
    // picking another model afterwards sticks (2026-12-08: the Session panel's map and this
    // picker were unrelated, so a run on seh3040 still showed whichever map was last opened).
    let followedMap = null;
    async function sessionMap() {
      try {
        const s = await (await fetch("/api/session", { cache: "no-store" })).json();
        return ["starting", "running"].includes(s.state) ? s.map_name || null : null;
      } catch (e) { return null; }
    }

    async function refreshLists() {
      const live = await sessionMap();
      const follow = !!live && live !== followedMap;
      if (live) followedMap = live;
      let drops;
      try { ({ drops } = await (await wfetch("/api/drops")).json()); } catch (e) { setReachable(false, e); return false; }
      setReachable(true);
      // Every build of every map the worker ever made was one flat list here: 28 entries on
      // the real console, sim warehouses among them (2026-12-12).
      drops = offered(drops, offer.maps);
      // By map, not by model: a rebuild replaces the map's entry, and the view stays on the map.
      const keep = (ui.pick.selectedOptions[0] && ui.pick.selectedOptions[0].dataset.map) || null;
      ui.pick.textContent = "";
      for (const d of drops) {
        const o = document.createElement("option");
        o.value = d.url; o.dataset.map = d.map;
        // The cube size too: two builds of one map differ by nothing else you can read here.
        const cm = d.voxel ? ` · ${+(d.voxel * 100).toFixed(1)} cm` : "";
        o.textContent = `${d.map} · ${plural(d.surfaces, "surface")}${cm}`;
        o.title = `${d.job} · ${(d.count || 0).toLocaleString()} voxels · from ${d.source}`;
        ui.pick.appendChild(o);
      }
      if (!drops.length) {
        const o = document.createElement("option");
        o.value = ""; o.textContent = "(no models yet)";
        ui.pick.appendChild(o);
      } else if (follow && [...ui.pick.options].some((o) => o.dataset.map === live)) {
        ui.pick.value = [...ui.pick.options].find((o) => o.dataset.map === live).value; // newest first
        remember();
      } else if (keep && [...ui.pick.options].some((o) => o.dataset.map === keep)) {
        ui.pick.value = [...ui.pick.options].find((o) => o.dataset.map === keep).value;
      } else {
        // First load: ?drop_map=, else the map starred in this browser, else the map last
        // looked at, else this console's default: never just the newest model of any map
        // (a rebuild of another map took over the view, 2026-12-03).
        const byMap = (m) => m && [...ui.pick.options].find((o) => o.dataset.map === m);
        const opt = byMap(new URLSearchParams(location.search).get("drop_map")) || byMap(startupMap())
          || byMap(remembered()) || byMap(offer.def);
        if (opt) ui.pick.value = opt.value;
      }
      syncStartup();
      let maps = [];
      try { maps = ((await (await fetch("/api/maps")).json()).maps || []).filter((m) => m.db_state === "complete"); } catch (e) { /* no library */ }
      if (offer.maps) maps = offer.maps.map((n) => maps.find((m) => m.name === n)).filter(Boolean);
      const keepMap = ui.mapSel.value;
      ui.mapSel.textContent = "";
      for (const m of maps) {
        const o = document.createElement("option");
        o.value = m.name; o.textContent = m.name; o.title = m.title || m.name;
        ui.mapSel.appendChild(o);
      }
      if (!maps.length) {
        const o = document.createElement("option");
        o.value = ""; o.textContent = "(no saved maps)";
        ui.mapSel.appendChild(o);
      } else if (follow && maps.some((m) => m.name === live)) ui.mapSel.value = live;
      else if (keepMap && maps.some((m) => m.name === keepMap)) ui.mapSel.value = keepMap;
      ui.mapSel.disabled = !maps.length;
      ui.build.disabled = !maps.length;
      if (follow && !drops.some((d) => d.map === live)) {
        const note = maps.some((m) => m.name === live)
          ? `No reconstruction of ${live} yet, the map this run uses. Press Build (about a minute).`
          : `This run uses ${live}, which isn't in this machine's saved maps, so no model can be built here.`;
        if (!model) message(note); else status(`${live}: no reconstruction yet`, note);
      } else if (!model) {
        message(drops.length ? "" : maps.length
          ? "No reconstruction yet. Pick a saved map and press Build (about a minute)."
          : "No reconstruction yet, and no saved map to build one from. Save a map first.");
      }
      return true;
    }

    // The star: the map this browser opens on, whatever was looked at last. Pressed while
    // the map in view is that one; a press on another map moves it, a second press clears it.
    const STARTUP_KEY = "sortbots.dropStartup";
    function startupMap() { try { return localStorage.getItem(STARTUP_KEY); } catch (e) { return null; } }
    function syncStartup() {
      if (!ui.startup) return;
      const o = ui.pick.selectedOptions[0], map = o && o.dataset.map;
      const on = !!map && startupMap() === map;
      ui.startup.disabled = !map;
      ui.startup.setAttribute("aria-pressed", String(on));
      ui.startup.textContent = on ? "★" : "☆";
      ui.startup.title = on ? `${map} opens when the page starts in this browser. Click to clear`
        : "Open this map when the page starts (kept in this browser)";
    }
    if (ui.startup) ui.startup.addEventListener("click", () => {
      const o = ui.pick.selectedOptions[0], map = o && o.dataset.map;
      if (!map) return;
      try {
        if (startupMap() === map) localStorage.removeItem(STARTUP_KEY); else localStorage.setItem(STARTUP_KEY, map);
      } catch (e) { /* private mode */ }
      syncStartup();
    });

    // The map of the model in view, kept across reloads.
    function remembered() { try { return localStorage.getItem("sortbots.dropMap"); } catch (e) { return null; } }
    function remember() {
      const o = ui.pick.selectedOptions[0];
      try { if (o && o.dataset.map) localStorage.setItem("sortbots.dropMap", o.dataset.map); } catch (e) { /* this tab only */ }
    }

    async function loadPicked() {
      const rel = ui.pick.value;
      if (!rel) return;
      const base = await resolveWorker();
      const url = base + rel;
      if (url === loadedUrl) return;
      loadedUrl = url;
      status("loading…");
      try {
        const meta = await (await fetch(url)).json();
        const buf = await (await fetch(url.replace(/\.json$/, ".bin"))).arrayBuffer();
        modelMap = (ui.pick.selectedOptions[0] && ui.pick.selectedOptions[0].dataset.map) || meta.map || null;
        show3d(parseModel(meta, buf));
        syncLook();
        status("");
        message(model.meta.surfaces.length ? "" : "This map has no flat surfaces between "
          + `${model.meta.params.min_height} and ${model.meta.params.max_height} m to drop on.`);
      } catch (e) {
        loadedUrl = null;
        status("load failed", String(e.message || e));
      }
    }

    function show3d(m) {
      clearModel();
      model = m;
      const g = new THREE.BufferGeometry();
      m.colors = tintSurfaces(m.positions, m.colors, m.meta.surfaces, m.meta.voxel,
        [(SURF >> 16 & 255) / 255, (SURF >> 8 & 255) / 255, (SURF & 255) / 255]);
      g.setAttribute("position", new THREE.BufferAttribute(m.positions, 3));
      g.setAttribute("vcol", new THREE.BufferAttribute(m.colors, 3));
      const mat = new THREE.ShaderMaterial({
        vertexShader: VERT, fragmentShader: FRAG,
        uniforms: { size: { value: m.meta.voxel * 1.05 }, scale: { value: 500 }, minPx: { value: 1.5 } },
      });
      points = new THREE.Points(g, mat);
      points.frustumCulled = false;
      root.add(points);
      for (const s of m.meta.surfaces) {
        const sg = new THREE.BufferGeometry();
        sg.setAttribute("position", new THREE.BufferAttribute(surfaceGeometry(s, m.meta.voxel), 3));
        const mesh = new THREE.Mesh(sg, new THREE.MeshBasicMaterial({
          color: SURF, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false,
        }));
        mesh.userData.surface = s;
        mesh.renderOrder = 1;
        root.add(mesh); surfMeshes.push(mesh);
      }
      applyLimits(); frame(); scaleUniform();
      applyVoxel();
      drawWaypoints();
      hooks.requestRender();
    }

    // The Voxel slider, live (2026-12-12: it only set the next Build's size, so moving it
    // did nothing you could see). Coarser than the model was built: its cubes are drawn
    // merged to that size at once (regrid). Finer: nothing to draw that was not measured, so
    // the model stays as built and the bar says to press Build. The tops are not redrawn:
    // they are the build's, and they are what a drop is checked against.
    function infoLine() {
      if (!model) return "reconstruction";
      const built = +(model.meta.voxel * 100).toFixed(1);
      const shown = points ? points.geometry.getAttribute("position").count : model.count;
      const at = shown === model.count ? `${built} cm` : `${voxelCm(ui)} cm, built at ${built} cm`;
      return `reconstruction · ${plural(shown, "voxel")} at ${at} · ${plural(model.meta.surfaces.length, "surface")}`;
    }
    function applyVoxel() {
      if (!model || !points) return;
      const cm = voxelCm(ui), built = model.meta.voxel;
      const size = cm != null && cm / 100 > built + 1e-6 ? cm / 100 : built;
      const src = size > built ? regrid(model.positions, model.colors, size) : model;
      const g = points.geometry;
      g.setAttribute("position", new THREE.BufferAttribute(src.positions, 3));
      g.setAttribute("vcol", new THREE.BufferAttribute(src.colors, 3));
      points.material.uniforms.size.value = size * 1.05;
      if (ui.voxelV) {
        ui.voxelV.textContent = `${cm} cm`;
        ui.voxelV.title = cm != null && cm / 100 < built - 1e-6
          ? `This model was built at ${+(built * 100).toFixed(1)} cm: press Build for ${cm} cm cubes` : "";
        ui.voxelV.classList.toggle("needs-build", !!ui.voxelV.title);
      }
      hooks.setInfo(infoLine());
      hooks.requestRender();
    }

    // Splat behind, or the cubes themselves. The cubes show until the splat is in (a few
    // seconds of download), so the view is never empty.
    function applyLook(on) {
      splatBehind = on;
      if (points) points.material.colorWrite = !on;
      // Over the splat the highlight is all there is to see of a top (the cubes are not
      // drawn, and the tint on them with them), so it is stronger, and raised clear of its
      // own cube layer: the hidden cubes still write depth, to keep a top behind a wall
      // hidden, and at the measured height they cut the sheet to speckle (2026-12-12; it
      // was 0.42, fainter than over the cubes, and hard to make out). Clicks read the
      // surface's own z, not the sheet's.
      const lift = on && model ? Math.max(0.03, 1.5 * model.meta.voxel) : 0;
      for (const m of surfMeshes) { m.material.opacity = on ? 0.72 : 0.55; m.position.z = lift; }
      hooks.requestRender();
    }
    async function syncLook() {
      const bd = hooks.backdrop, seq = ++lookSeq;
      const has = !!(bd && model && modelMap && await bd.has(modelMap));
      if (seq !== lookSeq) return;
      if (ui.look) {
        ui.look.hidden = !has;
        for (const b of ui.look.querySelectorAll("button")) b.classList.toggle("active", (b.dataset.l === "splat") === wantSplat);
      }
      if (!has || !wantSplat || !active) { if (bd) bd.hide(); applyLook(false); return; }
      const ok = await bd.show(modelMap);
      if (seq !== lookSeq) return;
      applyLook(ok && active);
    }
    if (ui.bots) {
      ui.bots.setAttribute("aria-pressed", String(showBots));
      ui.bots.classList.toggle("active", showBots);
      ui.bots.addEventListener("click", () => {
        showBots = !showBots;
        ui.bots.setAttribute("aria-pressed", String(showBots));
        ui.bots.classList.toggle("active", showBots);
        try { localStorage.setItem("sortbots.dropBots", showBots ? "1" : "0"); } catch (err) { /* this page only */ }
        drawWaypoints();
      });
    }
    if (ui.look) ui.look.addEventListener("click", (e) => {
      const b = e.target.closest("button[data-l]");
      if (!b || (b.dataset.l === "splat") === wantSplat) return;
      wantSplat = b.dataset.l === "splat";
      try { localStorage.setItem("sortbots.dropLook", wantSplat ? "splat" : "voxels"); } catch (err) { /* this page only */ }
      syncLook();
    });

    function clearModel() {
      closePop(); closeWpPop();
      if (points) { root.remove(points); points.geometry.dispose(); points.material.dispose(); points = null; }
      for (const m of surfMeshes) { root.remove(m); m.geometry.dispose(); m.material.dispose(); }
      surfMeshes.length = 0;
      hover = null; model = null;
    }

    // -- camera: held to the model --------------------------------------------------------
    const box = () => model && model.meta.bounds;
    function applyLimits() {
      const b = box();
      if (!b) return;
      if (!savedLimits) {
        savedLimits = { minDistance: controls.minDistance, maxDistance: controls.maxDistance,
          maxPolarAngle: controls.maxPolarAngle, screenSpacePanning: controls.screenSpacePanning };
      }
      const diag = Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1]);
      controls.minDistance = 0.6;
      controls.maxDistance = Math.max(6, 0.9 * diag);       // the whole map, never more
      controls.maxPolarAngle = Math.PI / 2 - 0.15;            // stays above the floor, looking down
      controls.screenSpacePanning = false;                    // right-drag slides along the floor
    }
    function restoreLimits() {
      if (savedLimits) Object.assign(controls, savedLimits);
      savedLimits = null;
    }
    // The orbit point can't leave the floor plan: pan past a wall and it stops at the wall.
    function clampTarget() {
      const b = box();
      if (!b || !active) return;
      const t = controls.target, f = model.meta.floor_z;
      const cx = Math.min(b.max[0], Math.max(b.min[0], t.x)), cy = Math.min(b.max[1], Math.max(b.min[1], t.y));
      const cz = Math.min(f + 1.5, Math.max(f, t.z));
      if (cx !== t.x || cy !== t.y || cz !== t.z) {
        const d = new THREE.Vector3(cx - t.x, cy - t.y, cz - t.z);
        t.add(d); camera.position.add(d);
      }
    }
    controls.addEventListener("change", () => { if (active) { clampTarget(); scaleUniform(); } });
    // From high over one side, the whole floor plan in view. Steep: from lower down the
    // near floor fills the frame and the shelves are a strip along the top (2026-12-03).
    function frame() {
      const b = box();
      if (!b) return;
      const cx = (b.min[0] + b.max[0]) / 2, cy = (b.min[1] + b.max[1]) / 2, f = model.meta.floor_z;
      const r = Math.max(4, 0.45 * Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1]));
      controls.target.set(cx, cy, f);
      camera.position.set(cx - 0.2 * r, cy - 0.55 * r, f + 1.25 * r);
      controls.update();
    }
    function scaleUniform() {
      if (!points) return;
      const h = canvas.clientHeight || 1;
      points.material.uniforms.scale.value = h / (2 * Math.tan((camera.fov * Math.PI) / 360));
    }

    // -- hover and click on surfaces ------------------------------------------------------
    function hitAt(ev) {
      if (!surfMeshes.length) return null;
      const r = canvas.getBoundingClientRect();
      const ndc = new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
      ray.setFromCamera(ndc, camera);
      const hits = ray.intersectObjects(surfMeshes, false);
      return hits.length ? { mesh: hits[0].object, point: hits[0].point } : null;
    }
    function setHover(mesh) {
      if (hover === mesh) return;
      if (hover && hover !== (picked && picked.mesh)) hover.material.color.setHex(SURF);
      hover = mesh;
      if (hover) hover.material.color.setHex(SURF_HOVER);
      canvas.style.cursor = hover ? "pointer" : "";
      hooks.requestRender();
    }
    // Set pose (real robot): where a lost robot really stands, press on the floor and drag the
    // way it faces, or click a waypoint it is parked on. The operator view sends it to
    // RTAB-Map's initialpose (operator.js setPose), the same as the 2D map's Set pose tool.
    let poseDrag = null, poseObj = null;
    function drawPose() {
      if (poseObj) { root.remove(poseObj); disposeGroup(poseObj); poseObj = null; }
      if (poseDrag) { poseObj = waypointObject({ name: "Robot is here", ...poseDrag }, "#ffffff"); root.add(poseObj); }
      hooks.requestRender();
    }
    function onMove(ev) {
      if (!active || !model) return;
      if (poseDrag) {
        const f = floorAt(ev);
        if (f && Math.hypot(f.x - poseDrag.x, f.y - poseDrag.y) >= MIN_DRAG_M) {
          poseDrag.yaw = Math.atan2(f.y - poseDrag.y, f.x - poseDrag.x); poseDrag.turned = true; drawPose();
        }
        return;
      }
      if (wpDrag) { dragHeading(ev); return; }
      if (rotDrag) { turnTo(ev); return; }
      if (press) { if (Math.hypot(ev.clientX - press.x, ev.clientY - press.y) > CLICK_PX) press.moved = true; return; }
      if (placing() && ringAt(ev)) { setHover(null); canvas.style.cursor = "grab"; return; }
      if (placing()) { const h = hitAt(ev); setHover(h ? h.mesh : null); if (h) return; }
      if (tool === "wp") { canvas.style.cursor = floorAt(ev) ? "crosshair" : ""; return; }
      if (tool === "pose") { canvas.style.cursor = wpAt(ev) ? "pointer" : floorAt(ev) ? "crosshair" : ""; return; }
      const w = wpAt(ev);
      if (w) { setHover(null); canvas.style.cursor = "pointer"; return; }
      const h = hitAt(ev);
      setHover(h ? h.mesh : null);
    }
    // Capture phase: this runs before OrbitControls' own pointerdown, so a heading drag in the
    // waypoint tool never also orbits the camera.
    function onDownCapture(ev) {
      if (!active || !model || ev.button !== 0) return;
      // The open waypoint's ring, in either tool: turn it, and never orbit while doing so.
      if (placing() && ringAt(ev)) {
        controls.enabled = false;
        rotDrag = true; canvas.style.cursor = "grabbing";
        turnTo(ev);
        return;
      }
      if (tool === "pose") {
        if (wpAt(ev)) return;                   // a click on a waypoint: its pose (onUp)
        const f = floorAt(ev);
        if (!f) return;
        controls.enabled = false;
        poseDrag = { x: f.x, y: f.y, yaw: 0, turned: false };
        drawPose();
        return;
      }
      if (tool !== "wp") return;
      if (placing() && hitAt(ev)) return;      // a click on a surface sets the open waypoint's place
      const f = floorAt(ev);
      if (!f) return;
      controls.enabled = false;
      wpDrag = { x: f.x, y: f.y };
      closePop(); closeWpPop();
      wpDraft = { name: (hooks.ops && hooks.ops.nextWaypointName && hooks.ops.nextWaypointName()) || "A",
        x: f.x, y: f.y, yaw: 0, place: null, prev: null };
      drawDraft();
    }
    function onDown(ev) { if (active && ev.button === 0 && !wpDrag && !rotDrag) press = { x: ev.clientX, y: ev.clientY, moved: false }; }
    function onUp(ev) {
      if (poseDrag) {
        const p = poseDrag; poseDrag = null; controls.enabled = true; drawPose();
        // No drag, no heading: a guess 180 deg off is the wrong-table snap all over again.
        if (!p.turned) { if (hooks.ops && hooks.ops.toast) hooks.ops.toast("Drag the way the robot faces, or click the waypoint it is on"); return; }
        if (hooks.ops && hooks.ops.setPose) hooks.ops.setPose(p.x, p.y, p.yaw, `(${p.x.toFixed(1)}, ${p.y.toFixed(1)})`);
        setTool("drop");
        return;
      }
      if (wpDrag) { wpDrag = null; controls.enabled = true; openWpPop(ev); return; }
      if (rotDrag) { rotDrag = false; controls.enabled = true; canvas.style.cursor = "grab"; return; }
      const p = press; press = null;
      if (!active || !p || p.moved || ev.button !== 0) return;
      if (placing()) {
        const h = hitAt(ev);
        if (h) { setPlace(h.mesh, h.point); return; }
      }
      const w = wpAt(ev);
      if (tool === "pose") {
        if (w && hooks.ops && hooks.ops.setPose) { hooks.ops.setPose(w.x, w.y, w.yaw || 0, w.name); setTool("drop"); }
        return;
      }
      if (w) { closePop(); editWaypoint(w, ev); return; }
      const h = hitAt(ev);
      if (!h) { closePop(); return; }
      closeWpPop();
      openPop(h.mesh, h.point, ev);
    }
    canvas.addEventListener("pointermove", onMove);
    canvas.addEventListener("pointerdown", onDownCapture, true);
    canvas.addEventListener("pointerdown", onDown);
    canvas.addEventListener("pointerup", onUp);
    canvas.addEventListener("pointerleave", () => { if (active) setHover(null); });

    // -- waypoints -------------------------------------------------------------------------
    const ndcOf = (ev) => {
      const r = canvas.getBoundingClientRect();
      return new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    };
    // The floor point under the pointer, inside the model's floor plan; null off it.
    function floorAt(ev) {
      const b = box();
      if (!b) return null;
      ray.setFromCamera(ndcOf(ev), camera);
      const p = new THREE.Vector3();
      if (!ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), -model.meta.floor_z), p)) return null;
      if (p.x < b.min[0] || p.x > b.max[0] || p.y < b.min[1] || p.y > b.max[1]) return null;
      return p;
    }
    function wpAt(ev) {
      const hit = [];
      for (const g of wpGroup.children) if (g.userData.wp && g.userData.pick) hit.push(...g.userData.pick);
      if (!hit.length) return null;
      ray.setFromCamera(ndcOf(ev), camera);
      const h = ray.intersectObjects(hit, false);
      return h.length ? h[0].object.userData.wp : null;
    }
    function label(text) {
      const c = document.createElement("canvas"), g = c.getContext("2d");
      g.font = "600 30px system-ui, sans-serif";
      const w = Math.ceil(g.measureText(text).width) + 24;
      c.width = w; c.height = 44;
      g.font = "600 30px system-ui, sans-serif";
      g.fillStyle = "rgba(10,12,16,.75)"; g.fillRect(0, 0, w, 44);
      g.fillStyle = "#f5c46b"; g.textBaseline = "middle"; g.fillText(text, 12, 23);
      const tex = new THREE.CanvasTexture(c);
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
      sp.scale.set(0.0055 * w, 0.0055 * 44, 1);
      sp.renderOrder = 3;
      return sp;
    }
    // An arrow on the floor along the heading (the robot's footprint, ~0.4 m), a post with the
    // name over it, and, with a place, a dashed line up to a ring on that surface.
    function waypointObject(w, color) {
      const g = new THREE.Group();
      const f = model.meta.floor_z + 0.01;
      const yaw = w.yaw || 0;
      // A chevron on the floor just ahead of the robot: its heading, readable from straight
      // above, where the robot's own shape says little.
      const shape = new THREE.Shape();
      shape.moveTo(0.1, 0); shape.lineTo(-0.04, 0.09); shape.lineTo(0, 0); shape.lineTo(-0.04, -0.09); shape.closePath();
      const arrow = new THREE.Mesh(new THREE.ShapeGeometry(shape),
        new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, opacity: 0.95, depthTest: false }));
      arrow.geometry.translate(0.3, 0, 0);
      arrow.position.set(w.x, w.y, f); arrow.rotation.z = yaw; arrow.renderOrder = 2;
      const disc = new THREE.Mesh(new THREE.CircleGeometry(0.3, 40),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.18, depthTest: false }));
      disc.position.set(w.x, w.y, f - 0.002); disc.renderOrder = 2;
      const tag = label(w.name);
      tag.position.set(w.x, w.y, f + 1.4);
      g.add(disc, arrow, tag);
      const picks = [disc];
      if (robotGeo && showBots) {
        // The robot as it will park: base_link on the floor, facing the heading.
        const bot = new THREE.Mesh(robotGeo, robotMat);
        bot.position.set(w.x, w.y, model.meta.floor_z); bot.rotation.z = yaw;
        bot.userData = { shared: true, wp: w, robot: true };
        g.add(bot);
        picks.push(bot);
      } else if (showBots) {
        const post = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 0.01, 0.5, 6), new THREE.MeshBasicMaterial({ color }));
        post.rotation.x = Math.PI / 2; post.position.set(w.x, w.y, f + 0.25);
        g.add(post);
      }
      if (w.place) {
        const pts = [new THREE.Vector3(w.x, w.y, f + 0.76), new THREE.Vector3(w.place.x, w.place.y, w.place.z + 0.02)];
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
          new THREE.LineDashedMaterial({ color, dashSize: 0.06, gapSize: 0.04, depthTest: false }));
        line.computeLineDistances(); line.renderOrder = 2;
        const ring = new THREE.Mesh(new THREE.RingGeometry(0.05, 0.08, 32),
          new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, depthTest: false }));
        ring.position.set(w.place.x, w.place.y, w.place.z + 0.015); ring.renderOrder = 2;
        // the dashes run from the robot's head to the table: with the robots hidden they cross
        // the view from nothing (2026-12-14), so they go too and the ring on the table stays
        if (showBots) g.add(line); else { line.geometry.dispose(); line.material.dispose(); }
        g.add(ring);
      }
      // What a click hits: the disc (big enough to find from far out) and the robot.
      g.userData = { wp: w, pick: picks };
      disc.userData.wp = w;
      return g;
    }
    function disposeGroup(g) {
      g.traverse((o) => {
        if (o.userData && o.userData.shared) return;     // the robot's geometry outlives its waypoint
        if (o.geometry) o.geometry.dispose();
        if (o.material) { if (o.material.map) o.material.map.dispose(); o.material.dispose(); }
      });
    }
    function drawWaypoints() {
      for (const g of [...wpGroup.children]) { wpGroup.remove(g); disposeGroup(g); }
      if (!model) return;
      for (const w of wpList) {
        if (wpDraft && wpDraft.prev === w.name) continue;   // drawn as the draft instead
        wpGroup.add(waypointObject(w, WP));
      }
      rotPick = null;
      if (wpDraft) {
        const g = waypointObject(wpDraft, WP_SEL);
        g.userData.pick = null;                              // the draft isn't a click target
        if (!wpDrag) {
          g.add(rotationRing(wpDraft));
          // the ring's arrow says the heading now; two arrows a few cm apart read as noise
          const chev = g.children.find((o) => o.geometry && o.geometry.type === "ShapeGeometry");
          if (chev) chev.visible = false;
        }
        wpGroup.add(g);
      }
      hooks.requestRender();
    }
    // A ring on the floor round the open waypoint, a knob on it where the arrow points:
    // grab anywhere on the ring and turn. The click target is wider than what is drawn, so
    // it is easy to catch from far out.
    function rotationRing(w) {
      const f = model.meta.floor_z + 0.012;
      const g = new THREE.Group();
      const mat = (opacity) => new THREE.MeshBasicMaterial({ color: WP_SEL, side: THREE.DoubleSide, transparent: true, opacity, depthTest: false });
      const ring = new THREE.Mesh(new THREE.RingGeometry(ROT_R - 0.018, ROT_R + 0.018, 72), mat(0.7));
      ring.position.set(w.x, w.y, f); ring.renderOrder = 2;
      const ticks = [];
      for (let k = 0; k < 4; k++) {            // map +x, +y, -x, -y: something to line up against
        const a = (k * Math.PI) / 2;
        const t = new THREE.Mesh(new THREE.PlaneGeometry(0.06, 0.012), mat(0.5));
        t.position.set(w.x + Math.cos(a) * (ROT_R + 0.05), w.y + Math.sin(a) * (ROT_R + 0.05), f);
        t.rotation.z = a; t.renderOrder = 2;
        ticks.push(t);
      }
      // The forward arrow, on the ring where the robot faces: the handle to turn it by.
      const head = new THREE.Shape();
      head.moveTo(0.11, 0); head.lineTo(-0.05, 0.085); head.lineTo(-0.02, 0); head.lineTo(-0.05, -0.085); head.closePath();
      const knob = new THREE.Mesh(new THREE.ShapeGeometry(head), mat(1));
      knob.geometry.translate(ROT_R, 0, 0);
      knob.position.set(w.x, w.y, f + 0.001); knob.rotation.z = w.yaw; knob.renderOrder = 4;
      const pick = new THREE.Mesh(new THREE.RingGeometry(ROT_R - 0.12, ROT_R + 0.14, 48),
        new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide }));
      pick.position.set(w.x, w.y, f);
      g.add(ring, ...ticks, knob, pick);
      g.userData.rotation = { ring, knob };
      rotPick = pick;
      return g;
    }
    function ringAt(ev) {
      if (!rotPick) return false;
      ray.setFromCamera(ndcOf(ev), camera);
      return ray.intersectObject(rotPick, false).length > 0;
    }
    // The floor plane under the pointer, unbounded: turning near a wall must not stop.
    function planeAt(ev) {
      ray.setFromCamera(ndcOf(ev), camera);
      const p = new THREE.Vector3();
      return ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), -model.meta.floor_z), p) ? p : null;
    }
    function turnTo(ev) {
      const p = planeAt(ev);
      if (!p || !wpDraft) return;
      let yaw = Math.atan2(p.y - wpDraft.y, p.x - wpDraft.x);
      if (ev.shiftKey) yaw = Math.round(yaw / ROT_SNAP) * ROT_SNAP;
      wpDraft.yaw = yaw;
      headText();
      drawDraft();
    }
    function headText() {
      ui.wpHead.textContent = `(${wpDraft.x.toFixed(2)}, ${wpDraft.y.toFixed(2)}) · heading ${deg(wpDraft.yaw)}°`;
    }
    const drawDraft = drawWaypoints;
    function setWaypoints(list) {
      wpList = Array.isArray(list) ? list.map((w) => ({ ...w })) : [];
      drawWaypoints();
    }
    function dragHeading(ev) {
      const f = floorAt(ev);
      if (!f || !wpDraft) return;
      const dx = f.x - wpDrag.x, dy = f.y - wpDrag.y;
      if (Math.hypot(dx, dy) >= MIN_DRAG_M) { wpDraft.yaw = Math.atan2(dy, dx); drawDraft(); }
    }
    const deg = (r) => Math.round(((r * 180) / Math.PI + 360) % 360);
    // The waypoint popover is open: a click on a surface is its place, not a drop.
    const placing = () => !!wpDraft && !ui.wpop.hidden;
    // Which surface a saved place is on (same height, over one of its cells), or null.
    function surfaceOf(place) {
      const v = model.meta.voxel;
      // 6 cm: a place saved against a model whose tops were a cube layer's top face (before
      // 2026-12-07) is up to a cube above the measured top it belongs to now.
      return model.meta.surfaces.find((s) => Math.abs(s.z - place.z) < 0.06
        && s.cells.some(([i, j]) => Math.abs((i + 0.5) * v - place.x) < v && Math.abs((j + 0.5) * v - place.y) < v)) || null;
    }
    function renderPlace(note) {
      const pl = wpDraft.place;
      ui.wpPlace.textContent = note || (pl
        ? `${(pl.height != null ? pl.height : pl.z - model.meta.floor_z).toFixed(2)} m high · ${Math.hypot(pl.x - wpDraft.x, pl.y - wpDraft.y).toFixed(2)} m away`
        : "Click a surface in the view");
      ui.wpPlace.classList.toggle("set", !!pl && !note);
      if (ui.wpClear) ui.wpClear.hidden = !pl;
      showDrop();
      highlightPlace();
    }
    function highlightPlace() {
      for (const m of surfMeshes) if (m !== hover) m.material.color.setHex(SURF);
      const sid = wpDraft && wpDraft.placeSurface;
      const m = sid != null && surfMeshes.find((x) => x.userData.surface.id === sid);
      if (m) m.material.color.setHex(SURF_HOVER);
      hooks.requestRender();
    }
    // The exact spot clicked, on the surface's top; refused past PLACE_MAX_M, which the
    // server would refuse anyway.
    function setPlace(mesh, point) {
      const s = mesh.userData.surface;
      const d = Math.hypot(point.x - wpDraft.x, point.y - wpDraft.y);
      if (d > PLACE_MAX_M) { renderPlace(`That spot is ${d.toFixed(1)} m away; the most is ${PLACE_MAX_M} m.`); return; }
      wpDraft.place = { x: +point.x.toFixed(3), y: +point.y.toFixed(3), z: s.z, height: s.height, cls: ui.wpCls.value || "table" };
      wpDraft.placeSurface = s.id;
      drawDraft(); renderPlace();
    }
    if (ui.wpClear) ui.wpClear.addEventListener("click", () => {
      if (!wpDraft) return;
      wpDraft.place = null; wpDraft.placeSurface = null;
      drawDraft(); renderPlace();
    });
    // "Drop here" needs a place to drop on; without one the waypoint is only a pose.
    function showDrop() { if (ui.wpDrop) ui.wpDrop.hidden = !(wpDraft && wpDraft.place); }
    ui.wpCls.addEventListener("change", () => { if (wpDraft && wpDraft.place) wpDraft.place.cls = ui.wpCls.value; });
    function openWpPop(ev) {
      if (!wpDraft) return;
      ui.wpTitle.textContent = wpDraft.prev ? `Waypoint ${wpDraft.prev}` : "New waypoint";
      ui.wpName.value = wpDraft.name; ui.wpName.disabled = !!wpDraft.prev;
      headText();
      const classes = (hooks.ops && hooks.ops.surfaceClasses && hooks.ops.surfaceClasses()) || ["table"];
      ui.wpCls.innerHTML = "";
      for (const c of classes) { const o = document.createElement("option"); o.textContent = c; ui.wpCls.appendChild(o); }
      if (wpDraft.place && classes.includes(wpDraft.place.cls)) ui.wpCls.value = wpDraft.place.cls;
      // One class is no choice (configs/dynamic_segment.yaml surface_classes): the row hides,
      // its one value still goes with the place.
      ui.wpCls.closest("label").hidden = classes.length < 2;
      const on = wpDraft.place && surfaceOf(wpDraft.place);
      wpDraft.placeSurface = on ? on.id : null;
      ui.wpop.hidden = false;
      drawDraft();                            // with its rotation ring, now the drag is over
      ui.hint.textContent = "Drag the ring to turn the waypoint (Shift: 15° steps) · click a surface for its place, within 2 m";
      renderPlace();
      if (!wpDraft.prev) ui.wpName.focus();
      hooks.requestRender();
    }
    function editWaypoint(w, ev) {
      closeWpPop();
      wpDraft = { name: w.name, x: w.x, y: w.y, yaw: w.yaw || 0, place: w.place ? { ...w.place } : null, prev: w.name };
      drawDraft();
      openWpPop(ev);
    }
    function closeWpPop() {
      const was = !ui.wpop.hidden;
      ui.wpop.hidden = true;
      if (was) setTool(tool);                 // its hint back
      if (wpDraft) { wpDraft = null; drawWaypoints(); }
      for (const m of surfMeshes) if (m !== hover && m !== (picked && picked.mesh)) m.material.color.setHex(SURF);
      hooks.requestRender();
    }
    ui.wpCancel.addEventListener("click", closeWpPop);
    // The draft as a waypoint, or null (and why, in the popover) when its name won't do.
    function draftWaypoint() {
      const name = ui.wpName.value.trim();
      const taken = wpList.some((w) => w.name === name && w.name !== wpDraft.prev);
      if (!name || name.length > 32 || taken) {
        ui.wpHead.textContent = !name ? "A waypoint needs a name." : taken ? `There is already a waypoint called ${name}.`
          : "Waypoint names are at most 32 characters.";
        return null;
      }
      const wp = { name, x: +wpDraft.x.toFixed(3), y: +wpDraft.y.toFixed(3), yaw: +wpDraft.yaw.toFixed(3) };
      if (wpDraft.place) wp.place = { ...wpDraft.place, cls: ui.wpCls.value || wpDraft.place.cls || "table" };
      return wp;
    }
    function saveDraft(wp) {
      hooks.ops.saveWaypoint(wp, wpDraft.prev);
      // Shown at once; the operator view's save sends the list back through setWaypoints.
      wpList = wpList.filter((w) => w.name !== (wpDraft.prev || wp.name)).concat([wp]);
      closeWpPop();
      setTool("drop");
    }
    ui.wpSave.addEventListener("click", () => {
      if (!wpDraft || !hooks.ops || !hooks.ops.saveWaypoint) return;
      const wp = draftWaypoint();
      if (wp) saveDraft(wp);
    });
    // Save, then the drop task with the waypoint's pose as where to park (task_manager `park`):
    // sent in the task, so it doesn't wait on the save reaching the file.
    if (ui.wpDrop) ui.wpDrop.addEventListener("click", () => {
      if (!wpDraft || !wpDraft.place || !hooks.ops || !hooks.ops.saveWaypoint || !hooks.ops.queueDrop) return;
      if (!hooks.ops.selected()) { ui.wpHead.textContent = "Select the robot carrying the package first."; return; }
      const wp = draftWaypoint();
      if (!wp) return;
      const p = wp.place;
      hooks.ops.queueDrop({ x: p.x, y: p.y, cls: p.cls, z: p.z, ...(p.height != null ? { height: p.height } : {}) },
        { name: wp.name, x: wp.x, y: wp.y, yaw: wp.yaw });
      saveDraft(wp);
    });
    ui.wpop.addEventListener("keydown", (e) => {
      if (e.key === "Enter" && e.target !== ui.wpCancel) { e.preventDefault(); ui.wpSave.click(); }
      if (e.key === "Escape") { e.stopPropagation(); closeWpPop(); }
    });
    function setTool(t) {
      tool = t;
      ui.wpAdd.classList.toggle("active", t === "wp");
      ui.wpAdd.setAttribute("aria-pressed", String(t === "wp"));
      if (ui.pose) { ui.pose.classList.toggle("active", t === "pose"); ui.pose.setAttribute("aria-pressed", String(t === "pose")); }
      ui.hint.textContent = t === "wp"
        ? "Click the floor where the robot should stand · drag to set its heading · Esc to cancel"
        : t === "pose"
        ? "Press the floor where the robot really is · drag the way it faces · or click the waypoint it is on · Esc to cancel"
        : "Click a highlighted surface to drop there · a waypoint to edit it · drag to orbit · right-drag to slide · scroll to zoom";
      if (t === "wp" || t === "pose") { closePop(); closeWpPop(); setHover(null); }
      canvas.style.cursor = "";
    }
    ui.wpAdd.addEventListener("click", () => setTool(tool === "wp" ? "drop" : "wp"));
    if (ui.pose) ui.pose.addEventListener("click", () => setTool(tool === "pose" ? "drop" : "pose"));
    document.addEventListener("keydown", (e) => {
      if (active && e.key === "Escape" && (tool === "wp" || tool === "pose") && ui.wpop.hidden) { poseDrag = null; drawPose(); controls.enabled = true; setTool("drop"); }
    });

    function makePin() {
      const g = new THREE.Group();
      const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.35, 8), new THREE.MeshBasicMaterial({ color: 0xffffff }));
      stem.rotation.x = Math.PI / 2; stem.position.z = 0.175;
      const head = new THREE.Mesh(new THREE.SphereGeometry(0.05, 16, 12), new THREE.MeshBasicMaterial({ color: 0xffffff }));
      head.position.z = 0.37;
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.06, 0.085, 32), new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide }));
      ring.position.z = 0.003;
      g.add(stem, head, ring);
      g.visible = false;
      g.userData.parts = [stem, head, ring];
      return g;
    }
    function placePin(x, y, z, color) {
      pin.position.set(x, y, z + 0.012);
      for (const m of pin.userData.parts) m.material.color.set(color);
      pin.visible = true;
      hooks.requestRender();
    }

    function openPop(mesh, point, ev) {
      const s = mesh.userData.surface, ops = hooks.ops || {};
      const who = ops.selected ? ops.selected() : null;
      if (picked && picked.mesh !== mesh) picked.mesh.material.color.setHex(SURF);
      picked = { mesh, x: point.x, y: point.y, z: s.z, s };
      mesh.material.color.setHex(SURF_HOVER);
      placePin(point.x, point.y, s.z, (who && ops.colorOf && ops.colorOf(who)) || "#ffffff");
      ui.popAt.textContent = `(${point.x.toFixed(2)}, ${point.y.toFixed(2)}) · ${s.height.toFixed(2)} m high · ${s.area_m2.toFixed(2)} m²`;
      const classes = (ops.surfaceClasses && ops.surfaceClasses()) || ["table"];
      const keep = ui.popCls.value;
      ui.popCls.innerHTML = "";
      for (const c of classes) { const o = document.createElement("option"); o.textContent = c; ui.popCls.appendChild(o); }
      if (classes.includes(keep)) ui.popCls.value = keep;
      ui.popCls.closest("label").hidden = classes.length < 2;
      ui.popWho.textContent = who
        ? `${ops.nameOf(who)} drives beside this surface and sets its package down on a free spot near the pin.`
        : "Select the robot carrying the package first (Robots list), then confirm.";
      ui.popGo.disabled = !who;
      ui.pop.hidden = false;
      // Beside the click, kept inside the view so a click near an edge doesn't push it off.
      const host = ui.pop.offsetParent || canvas.parentElement, hr = host.getBoundingClientRect();
      const px = ev.clientX - hr.left, py = ev.clientY - hr.top;
      ui.pop.style.left = `${Math.max(8, Math.min(hr.width - ui.pop.offsetWidth - 8, px + 14))}px`;
      ui.pop.style.top = `${Math.max(8, Math.min(hr.height - ui.pop.offsetHeight - 8, py + 14))}px`;
      hooks.requestRender();
    }
    function closePop() {
      ui.pop.hidden = true;
      if (picked) { if (picked.mesh !== hover) picked.mesh.material.color.setHex(SURF); picked = null; }
      pin.visible = false;
      hooks.requestRender();
    }
    ui.popCancel.addEventListener("click", closePop);
    ui.popGo.addEventListener("click", () => {
      const ops = hooks.ops || {};
      if (!picked || !ops.queueDrop) return;
      const who = ops.selected && ops.selected();
      if (!who) return;
      const drop = { x: +picked.x.toFixed(3), y: +picked.y.toFixed(3), cls: ui.popCls.value || "table",
        z: +picked.z.toFixed(3), height: +picked.s.height.toFixed(3), surface: picked.s.id };
      ops.queueDrop(drop);
      // The pin stays where it was sent; the confirm and the highlight go.
      const keepPin = pin.position.clone();
      closePop();
      pin.position.copy(keepPin); pin.visible = true;
      hooks.requestRender();
    });
    ui.pop.addEventListener("keydown", (e) => {
      if (e.key === "Enter" && e.target !== ui.popCancel) { e.preventDefault(); ui.popGo.click(); }
      if (e.key === "Escape") { e.stopPropagation(); closePop(); }
    });

    // -- the worker: list, build, poll ----------------------------------------------------
    async function poll() {
      let jobs;
      try { ({ jobs } = await (await wfetch("/api/jobs")).json()); } catch (e) { setReachable(false, e); return; }
      if (reachable === false) { await refreshLists(); if (!active) return; loadPicked(); }
      const running = jobs.find((j) => j.kind === "drop" && !TERMINAL.includes(j.state));
      let finished = null;
      for (const j of jobs) {
        const prev = seen.get(j.id);
        if (prev && prev !== j.state && j.state === "done" && j.drop_url) finished = j;
        seen.set(j.id, j.state);
      }
      if (running) status(`${running.map}: ${running.state.replace(/_/g, " ")}`);
      else if (finished) status("");
      if (finished) {
        await refreshLists();
        const opt = [...ui.pick.options].find((o) => o.value === finished.drop_url);
        if (opt) { ui.pick.value = opt.value; remember(); syncStartup(); loadPicked(); }
      }
    }
    async function build() {
      const map = ui.mapSel.value;
      if (!map) return;
      const noChairs = !!(ui.noChairs && ui.noChairs.checked);
      const cm = voxelCm(ui);
      ui.build.disabled = true;
      try {
        const base = await resolveWorker();
        const job = await (await wfetch("/api/jobs", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ map, source: sourceFor(base, location), kind: "drop",
            ...(noChairs ? { min_height: NO_CHAIRS_MIN_HEIGHT } : {}),
            ...(cm != null ? { voxel_m: cm / 100 } : {}) }),
        })).json();
        seen.set(job.id, job.state);
        status(`${map}: queued${noChairs ? ", no chairs" : ""}${cm != null ? `, ${cm} cm cubes` : ""}`);
      } catch (e) {
        status("build refused", String(e.message || e));
      } finally {
        ui.build.disabled = !reachable;
      }
    }
    ui.pick.addEventListener("change", () => { remember(); syncStartup(); loadPicked(); });
    ui.build.addEventListener("click", build);
    if (ui.noChairs) {
      try { ui.noChairs.checked = localStorage.getItem(NO_CHAIRS_KEY) === "1"; } catch (e) { /* private mode */ }
      ui.noChairs.addEventListener("change", () => {
        try { localStorage.setItem(NO_CHAIRS_KEY, ui.noChairs.checked ? "1" : "0"); } catch (e) { /* private mode */ }
      });
    }

    if (ui.voxel) {
      const showCm = () => { if (ui.voxelV) ui.voxelV.textContent = `${voxelCm(ui)} cm`; };
      try { const v = Number(localStorage.getItem(VOXEL_KEY)); if (v >= 2 && v <= 8) ui.voxel.value = String(v); } catch (e) { /* private mode */ }
      showCm();
      ui.voxel.addEventListener("input", () => {
        showCm();
        applyVoxel();
        try { localStorage.setItem(VOXEL_KEY, String(voxelCm(ui))); } catch (e) { /* private mode */ }
      });
    }

    function show() {
      active = true;
      root.visible = true;
      ui.ctl.hidden = false; ui.hint.hidden = false;
      loadRobot();
      if (hooks.ops && hooks.ops.waypoints) setWaypoints(hooks.ops.waypoints());
      setTool("drop");
      if (model) { syncLook(); applyLimits(); frame(); }
      hooks.setInfo(infoLine());
      if (!timer) {
        refreshLists().then((ok) => { if (ok && active) loadPicked(); });
        poll();
        timer = setInterval(poll, POLL_MS);
      } else refreshLists().then((ok) => { if (ok && active) loadPicked(); }); // a session may have started on another map
      
      hooks.requestRender();
    }
    function hide() {
      active = false;
      root.visible = false;
      ui.ctl.hidden = true; ui.hint.hidden = true;
      closePop(); closeWpPop(); setHover(null);
      lookSeq++;
      if (hooks.backdrop) hooks.backdrop.hide();
      applyLook(false);
      wpDrag = null; rotDrag = false; controls.enabled = true;
      restoreLimits();
      if (timer) { clearInterval(timer); timer = null; }
      message("");
    }

    return {
      show, hide, resize: scaleUniform, setWaypoints,
      get waypointObjects() { return wpGroup.children; },
      get tool() { return tool; },
      get model() { return model; },
      get surfaces() { return surfMeshes; },
      get picked() { return picked; },
      get pin() { return pin; },
      // test hook: the click path, from a surface id and a point on it
      pickSurface(id, x, y) {
        const mesh = surfMeshes.find((m) => m.userData.surface.id === id);
        if (!mesh) return false;
        const r = canvas.getBoundingClientRect();
        openPop(mesh, { x, y }, { clientX: r.left + r.width / 2, clientY: r.top + r.height / 2 });
        return true;
      },
    };
  }

  window.sortbotsDrop = { createPanel, parseModel, parseRobot, surfaceGeometry, tintSurfaces, nearbySurfaces, sourceFor, resolveWorker, offered, regrid, BIN_STRIDE };
})();
