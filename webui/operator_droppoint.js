// Drop point mode of the 3D view (operator_cloud.js): a clean model of a SAVED map that the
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
// A confirmed click becomes the same task as the 2D map's Drop tool (task_manager's drop
// task, {drop: {x, y, cls}}), plus the surface's height and id for the operator's record.
//
// window.sortbotsDrop = { createPanel(ctx, ui, hooks), parseModel(meta, buffer), surfaceGeometry, BIN_STRIDE }

(() => {
  "use strict";

  const BIN_STRIDE = 10;           // splat/dropmodel.py BIN_DTYPE: int16 x3, uint8 rgb, pad
  const POLL_MS = 3000;
  const TERMINAL = ["done", "failed", "cancelled"];
  const DOWN_MSG = "Splat worker not running. Start it on the workstation: scripts/splat.sh serve";
  const SURF = 0x2bb3a3, SURF_HOVER = 0x6ff2df; // teal on the dark scene, brighter under the pointer
  const CLICK_PX = 5;              // a press that moves more than this was an orbit, not a click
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
  // status, msg, pop, popAt, popCls, popWho, popGo, popCancel, hint}; hooks: {requestRender(),
  // setInfo(t), workerUrl() -> Promise<string|null>, sourceFor(base), ops} where ops is the
  // operator view's {selected(), nameOf(id), colorOf(id), surfaceClasses(), queueDrop(drop)}.
  function createPanel(ctx, ui, hooks) {
    const { THREE, scene, camera, controls, canvas } = ctx;
    const root = new THREE.Group();
    root.visible = false;
    scene.add(root);
    let model = null, loadedUrl = null, points = null, timer = null, active = false;
    let reachable = null, hover = null, picked = null, press = null, savedLimits = null;
    const surfMeshes = [];
    const seen = new Map(); // job id -> state, to notice "done"
    const ray = new THREE.Raycaster();
    const pin = makePin();
    root.add(pin);

    const status = (text, title) => { ui.status.textContent = text || ""; ui.status.title = title || ""; ui.status.hidden = !text; };
    const message = (text) => { ui.msg.textContent = text || ""; ui.msg.hidden = !text; };

    async function wfetch(path, opts) {
      const base = await hooks.workerUrl();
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

    async function refreshLists() {
      let drops;
      try { ({ drops } = await (await wfetch("/api/drops")).json()); } catch (e) { setReachable(false, e); return false; }
      setReachable(true);
      const keep = ui.pick.value;
      ui.pick.textContent = "";
      for (const d of drops) {
        const o = document.createElement("option");
        o.value = d.url; o.dataset.map = d.map;
        o.textContent = `${d.map} · ${plural(d.surfaces, "surface")}`;
        o.title = `${d.job} · ${(d.count || 0).toLocaleString()} voxels · from ${d.source}`;
        ui.pick.appendChild(o);
      }
      if (!drops.length) {
        const o = document.createElement("option");
        o.value = ""; o.textContent = "(no models yet)";
        ui.pick.appendChild(o);
      } else if (keep && [...ui.pick.options].some((o) => o.value === keep)) ui.pick.value = keep;
      else {
        // First load: the newest model OF THE MAP last looked at, not the newest of any map
        // (a rebuild of another map took over the view, 2026-12-03). ?drop_map= wins.
        const want = new URLSearchParams(location.search).get("drop_map") || remembered();
        const opt = want && [...ui.pick.options].find((o) => o.dataset.map === want);
        if (opt) ui.pick.value = opt.value;
      }
      let maps = [];
      try { maps = ((await (await fetch("/api/maps")).json()).maps || []).filter((m) => m.db_state === "complete"); } catch (e) { /* no library */ }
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
      } else if (keepMap && maps.some((m) => m.name === keepMap)) ui.mapSel.value = keepMap;
      ui.mapSel.disabled = !maps.length;
      ui.build.disabled = !maps.length;
      if (!model) {
        message(drops.length ? "" : maps.length
          ? "No drop model yet. Pick a saved map and press Build (about a minute)."
          : "No drop model yet, and no saved map to build one from. Save a map first.");
      }
      return true;
    }

    // The map of the model in view, kept across reloads.
    function remembered() { try { return localStorage.getItem("sortbots.dropMap"); } catch (e) { return null; } }
    function remember() {
      const o = ui.pick.selectedOptions[0];
      try { if (o && o.dataset.map) localStorage.setItem("sortbots.dropMap", o.dataset.map); } catch (e) { /* this tab only */ }
    }

    async function loadPicked() {
      const rel = ui.pick.value;
      if (!rel) return;
      const base = await hooks.workerUrl();
      const url = base + rel;
      if (url === loadedUrl) return;
      loadedUrl = url;
      status("loading…");
      try {
        const meta = await (await fetch(url)).json();
        const buf = await (await fetch(url.replace(/\.json$/, ".bin"))).arrayBuffer();
        show3d(parseModel(meta, buf));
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
      hooks.setInfo(`drop model · ${plural(m.count, "voxel")} · ${plural(m.meta.surfaces.length, "surface")}`);
      applyLimits(); frame(); scaleUniform();
      hooks.requestRender();
    }

    function clearModel() {
      closePop();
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
    function onMove(ev) {
      if (!active || !model) return;
      if (press) { if (Math.hypot(ev.clientX - press.x, ev.clientY - press.y) > CLICK_PX) press.moved = true; return; }
      const h = hitAt(ev);
      setHover(h ? h.mesh : null);
    }
    function onDown(ev) { if (active && ev.button === 0) press = { x: ev.clientX, y: ev.clientY, moved: false }; }
    function onUp(ev) {
      const p = press; press = null;
      if (!active || !p || p.moved || ev.button !== 0) return;
      const h = hitAt(ev);
      if (!h) { closePop(); return; }
      openPop(h.mesh, h.point, ev);
    }
    canvas.addEventListener("pointermove", onMove);
    canvas.addEventListener("pointerdown", onDown);
    canvas.addEventListener("pointerup", onUp);
    canvas.addEventListener("pointerleave", () => { if (active) setHover(null); });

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
        if (opt) { ui.pick.value = opt.value; remember(); loadPicked(); }
      }
    }
    async function build() {
      const map = ui.mapSel.value;
      if (!map) return;
      ui.build.disabled = true;
      try {
        const base = await hooks.workerUrl();
        const job = await (await wfetch("/api/jobs", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ map, source: hooks.sourceFor(base), kind: "drop" }),
        })).json();
        seen.set(job.id, job.state);
        status(`${map}: queued`);
      } catch (e) {
        status("build refused", String(e.message || e));
      } finally {
        ui.build.disabled = !reachable;
      }
    }
    ui.pick.addEventListener("change", () => { remember(); loadPicked(); });
    ui.build.addEventListener("click", build);

    function show() {
      active = true;
      root.visible = true;
      ui.ctl.hidden = false; ui.hint.hidden = false;
      if (model) { applyLimits(); frame(); hooks.setInfo(`drop model · ${plural(model.count, "voxel")} · ${plural(model.meta.surfaces.length, "surface")}`); }
      else hooks.setInfo("drop model");
      if (!timer) {
        refreshLists().then((ok) => { if (ok && active) loadPicked(); });
        poll();
        timer = setInterval(poll, POLL_MS);
      }
      hooks.requestRender();
    }
    function hide() {
      active = false;
      root.visible = false;
      ui.ctl.hidden = true; ui.hint.hidden = true;
      closePop(); setHover(null);
      restoreLimits();
      if (timer) { clearInterval(timer); timer = null; }
      message("");
    }

    return {
      show, hide, resize: scaleUniform,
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

  window.sortbotsDrop = { createPanel, parseModel, surfaceGeometry, BIN_STRIDE };
})();
