// 3D view for the operator map (webui/operator.html): the fused fleet point cloud
// (/fleet/recon_cloud, nodes/recon_cloud_merge.py) with a marker per robot, as the
// alternative to the 2D map. Two modes, switched by the bar over the view:
//   cloud  the live fused point cloud: points only (no voxels), because this is for
//          "where is everything", not for inspecting the reconstruction;
//   drop   "Reconstruction": a clean voxel model of a SAVED map with its flat surfaces, to
//          click a drop point on (operator_droppoint.js, splat/dropmodel.py).
// A third, Splat (a Gaussian splat of the saved map, and the Reconstruction's backdrop), was
// taken out 2026-12-12: the two views that get used are the live cloud and the voxel model.
// The splat came back the same day as a LOOK of the Reconstruction (Voxels | Splat in its
// bar, operator_splat.js): the map's splat as the picture, surfaces and waypoints over it.
//
// The cloud is subscribed ONLY while the 3D view is showing in cloud mode. It is up to a
// few MB of base64 per message, so a hidden view (or one showing the model) must not
// keep rosbridge encoding it.
//
// window.sortbotsCloud = { mount(container, ros, ops), show(), hide(), setRobots(list), setMode(m), mode, drop }
// where list is [{id, color, pose: {x, y, yaw} | null}] and ops is what the Reconstruction mode
// needs from the operator view (operator_droppoint.js createPanel's hooks.ops).

(() => {
  "use strict";

  const TOPIC = "/fleet/recon_cloud";
  // The relay emits every ~3 s, ~4 MB of base64 each. This is an overview, not the
  // inspection panel: one every 8 s halves what rosbridge has to encode and buffer for
  // a far-away (tailnet) browser.
  const THROTTLE_MS = 8000;
  const MAX_POINTS = 400000;         // decimate above this, same budget as app.js

  let container = null, ros = null, info = null, ops = null, drop = null;
  const MODES = ["cloud", "drop"];
  let renderer = null, scene, camera, controls, points = null, sub = null;
  let needsRender = true, fitted = false, visible = false;
  const markers = new Map(); // robot id -> Group (cone + heading arrowhead)
  // ?recon=drop opens straight into Reconstruction; otherwise the last choice. "splat" in an
  // old link or a remembered choice is the mode that was removed: it lands on the model too.
  const QS = new URLSearchParams(location.search);
  const asMode = (m) => (m === "drop" || m === "splat" ? "drop" : null);
  let mode = asMode(QS.get("recon")) || "cloud";
  let lastBounds = null, grid = null, splat = null, backdropOn = false;
  const BG = 0x0a0c10;

  function mount(el, rosConn, opsHooks) {
    container = el; ros = rosConn; ops = opsHooks || null;
    info = document.createElement("div");
    info.className = "cloud-info";
    info.textContent = "Waiting for the point cloud…";
    container.appendChild(info);
    if (typeof THREE === "undefined") { info.textContent = "3D view unavailable (three.js didn't load)"; return; }
    // No WebGL (GPU-less browser, acceleration off) throws here. Say so instead of
    // leaving a blank pane that reads like a dead topic (see app.js, same trap).
    // alpha: the Reconstruction's splat look shows through this canvas (showBackdrop).
    try { renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true }); } catch (e) {
      info.textContent = "3D view needs WebGL, which this browser isn't providing. Check chrome://gpu.";
      renderer = null; return;
    }
    renderer.setPixelRatio(window.devicePixelRatio || 1);
    container.insertBefore(renderer.domElement, info);

    scene = new THREE.Scene();
    scene.background = new THREE.Color(BG);
    camera = new THREE.PerspectiveCamera(60, 1, 0.05, 500);
    camera.up.set(0, 0, 1); // map frame is z-up
    camera.position.set(-6, -6, 8);
    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true; controls.dampingFactor = 0.1;
    controls.maxPolarAngle = Math.PI / 2 - 0.02; // never swing under the floor
    controls.addEventListener("change", () => { needsRender = true; });

    grid = new THREE.GridHelper(60, 60, 0x2a2e35, 0x1c1f24);
    grid.rotation.x = Math.PI / 2;
    scene.add(grid);

    new ResizeObserver(size).observe(container);
    size();
    mountBar();
    requestAnimationFrame(loop);
  }

  // The bar's markup is static in operator.html (#cloud .cl-bar); this wires it.
  function mountBar() {
    const $ = (sel) => container.querySelector(sel);
    if (!QS.has("recon")) {
      try { mode = asMode(localStorage.getItem("sortbots.cloudMode")) || mode; } catch (e) { /* cloud */ }
    }
    const dropBtn = $('#cl-mode [data-m="drop"]');
    // The Reconstruction's Splat look (2026-12-12, back by request after the Splat mode went):
    // operator_splat.js draws the map's splat on its own canvas under this one. Its panel
    // wants the old mode's controls; they are made here and never put on the page.
    if (window.sortbotsSplat) {
      const el = (t) => document.createElement(t);
      splat = window.sortbotsSplat.createPanel(container, {
        pick: el("select"), mapSel: el("select"), build: el("button"), status: el("span"), msg: el("div"),
      }, { requestRender: () => { needsRender = true; }, frame: () => {}, setInfo: () => {} });
    }
    if (window.sortbotsDrop && $("#drop3d-ctl")) {
      drop = window.sortbotsDrop.createPanel(
        { THREE, scene, camera, controls, canvas: renderer.domElement, renderer },
        { ctl: $("#drop3d-ctl"), pick: $("#drop3d-pick"), look: $("#drop3d-look"), startup: $("#drop3d-startup"), mapSel: $("#drop3d-map"), build: $("#drop3d-build"), noChairs: $("#drop3d-nochairs"), voxel: $("#drop3d-voxel"), voxelV: $("#drop3d-voxel-v"),
          status: $("#drop3d-status"), msg: $("#drop3d-msg"), hint: $("#drop3d-hint"),
          pop: $("#drop3d-pop"), popAt: $("#drop3d-at"), popCls: $("#drop3d-cls"), popWho: $("#drop3d-who"),
          popGo: $("#drop3d-go"), popCancel: $("#drop3d-cancel"),
          wpAdd: $("#drop3d-wp"), bots: $("#drop3d-bots"), pose: $("#drop3d-pose"), wpop: $("#drop3d-wpop"), wpTitle: $("#drop3d-wp-title"), wpName: $("#drop3d-wp-name"),
          wpHead: $("#drop3d-wp-head"), wpPlace: $("#drop3d-wp-place"), wpClear: $("#drop3d-wp-clear"), wpCls: $("#drop3d-wp-cls"),
          wpSave: $("#drop3d-wp-save"), wpCancel: $("#drop3d-wp-cancel"), wpDrop: $("#drop3d-wp-drop") },
        {
          requestRender: () => { needsRender = true; },
          setInfo: (t) => { if (mode === "drop") { info.textContent = t; info.hidden = false; } },
          backdrop: splat ? { has: (map) => splat.hasBackdrop(map), show: showBackdrop, hide: hideBackdrop } : null,
          ops,
        });
    } else if (dropBtn) dropBtn.hidden = true;
    for (const b of container.querySelectorAll("#cl-mode button")) {
      b.addEventListener("click", () => setMode(b.dataset.m));
    }
    syncMode();
  }

  function setMode(m) {
    if (!MODES.includes(m)) return;
    if (m === "drop" && !drop) m = "cloud";
    // Back from the model the camera is where the model framed it: look at the cloud
    // from its overview corner again.
    if (m === "cloud" && mode !== "cloud" && lastBounds) fit(lastBounds.min, lastBounds.max);
    mode = m;
    try { localStorage.setItem("sortbots.cloudMode", m); } catch (e) { /* this tab only */ }
    syncMode();
  }

  // #stage.splatting hides the "waiting for the robots" / link-down cards (operator.html):
  // the model is of a saved map, so no robot has to be online for it to be worth looking at.
  // (The class kept its name from the Splat mode it was first made for.)
  function markStage() {
    const stage = container && container.parentElement;
    if (stage) stage.classList.toggle("splatting", visible && mode === "drop" && !!drop);
  }

  // The Reconstruction's Splat look: the map's splat on its own canvas UNDER this one, which
  // then clears to transparent and draws only what goes over it. The grid goes too: it sits
  // at z = 0, not at the map's floor, and over a photoreal floor it is just lines.
  async function showBackdrop(map) {
    const ok = await splat.backdrop(map);
    // The mode may have changed while the splat downloaded.
    if (!ok || mode !== "drop" || !visible) { if (ok) splat.backdropOff(); return false; }
    backdropOn = true;
    scene.background = null; renderer.setClearColor(0x000000, 0);
    grid.visible = false;
    needsRender = true;
    return true;
  }
  function hideBackdrop() {
    if (!backdropOn) return;
    backdropOn = false;
    scene.background = new THREE.Color(BG);
    grid.visible = true;
    splat.backdropOff();
    needsRender = true;
  }

  function syncMode() {
    if (!renderer) return;
    markStage();
    for (const b of container.querySelectorAll("#cl-mode button")) b.classList.toggle("active", b.dataset.m === mode);
    if (!visible) return;
    // Hide what's leaving before showing what's coming: the drop panel puts the orbit
    // limits it changed back on hide, and the others must not inherit them.
    if (mode !== "drop" && drop) drop.hide();
    if (points) points.visible = mode === "cloud" && !!lastBounds;
    if (mode === "drop") {
      unsubscribe();
      drop.show();
    } else {
      subscribe();
      info.textContent = lastBounds ? info.dataset.cloud || "" : "Waiting for the point cloud…";
    }
    needsRender = true;
  }

  function size() {
    if (!renderer) return;
    const w = container.clientWidth || 1, h = container.clientHeight || 1;
    renderer.setSize(w, h, false);
    camera.aspect = w / h; camera.updateProjectionMatrix();
    if (drop) drop.resize();
    needsRender = true;
  }

  function loop() {
    requestAnimationFrame(loop);
    if (!visible) return;
    if (controls.update()) needsRender = true; // damping keeps it moving after a drag
    if (!needsRender) return;
    needsRender = false;
    if (backdropOn) splat.render(camera);
    renderer.render(scene, camera);
  }

  function b64ToBytes(b64) {
    const bin = atob(b64), out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }

  function onCloud(msg) {
    const total = (msg.width || 0) * (msg.height || 0);
    if (!total) { // the "map was cleared" signal (recon_cloud_merge.py, on recon_reset)
      if (points) points.visible = false;
      info.textContent = "No point cloud yet"; info.hidden = false; needsRender = true; return;
    }
    const bytes = typeof msg.data === "string" ? b64ToBytes(msg.data) : Uint8Array.from(msg.data);
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const off = {};
    for (const f of msg.fields) off[f.name] = f.offset;
    if (off.x == null || off.y == null || off.z == null) { info.textContent = "Cloud has no x/y/z fields"; return; }
    const stride = Math.max(1, Math.ceil(total / MAX_POINTS)), n = Math.ceil(total / stride);
    const pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
    const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
    let k = 0;
    for (let i = 0; i < total; i += stride) {
      const b = i * msg.point_step;
      const x = dv.getFloat32(b + off.x, true), y = dv.getFloat32(b + off.y, true), z = dv.getFloat32(b + off.z, true);
      if (!isFinite(x) || !isFinite(y) || !isFinite(z)) continue;
      pos[k * 3] = x; pos[k * 3 + 1] = y; pos[k * 3 + 2] = z;
      if (off.rgb != null) { // packed 0x00RRGGBB
        const v = dv.getUint32(b + off.rgb, true);
        col[k * 3] = ((v >> 16) & 255) / 255; col[k * 3 + 1] = ((v >> 8) & 255) / 255; col[k * 3 + 2] = (v & 255) / 255;
      } else col[k * 3] = col[k * 3 + 1] = col[k * 3 + 2] = 0.8;
      for (let a = 0; a < 3; a++) { const v = pos[k * 3 + a]; if (v < min[a]) min[a] = v; if (v > max[a]) max[a] = v; }
      k++;
    }
    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.BufferAttribute(pos.subarray(0, k * 3), 3));
    geom.setAttribute("color", new THREE.BufferAttribute(col.subarray(0, k * 3), 3));
    // Fixed PIXEL size: sized in metres (app.js's 3 cm), points framed from high enough
    // to see a whole warehouse are far below a pixel and the view reads as empty.
    // A message already on its way when the mode changed must not show over the model.
    if (points) { points.geometry.dispose(); points.geometry = geom; points.visible = mode === "cloud"; }
    else { points = new THREE.Points(geom, new THREE.PointsMaterial({ size: 2.5, sizeAttenuation: false, vertexColors: true })); scene.add(points); }
    info.dataset.cloud = `${k.toLocaleString()} points${stride > 1 ? ` (1 in ${stride})` : ""}`;
    lastBounds = { min, max };
    if (mode === "cloud") info.textContent = info.dataset.cloud;
    if (!fitted) { fit(min, max); fitted = true; }
    needsRender = true;
  }

  // Look down at the cloud from a corner, high enough to see the whole floor plan.
  function fit(min, max) {
    const cx = (min[0] + max[0]) / 2, cy = (min[1] + max[1]) / 2;
    const r = Math.max(4, 0.5 * Math.hypot(max[0] - min[0], max[1] - min[1]));
    controls.target.set(cx, cy, 0);
    camera.position.set(cx - r * 0.6, cy - r * 0.9, r * 1.1);
    controls.update();
  }

  function setRobots(list) {
    if (!renderer) return;
    for (const r of list) {
      let m = markers.get(r.id);
      if (!m) {
        // A cone standing on the robot, and an arrowhead ahead of it along the heading. The
        // cone alone is a dot from above, which is how this view is mostly looked at: it said
        // where the robot was and not which way it faced (asked for 2026-12-12).
        const mat = new THREE.MeshBasicMaterial({ color: new THREE.Color(r.color) });
        const cone = new THREE.Mesh(new THREE.ConeGeometry(0.22, 0.6, 16), mat);
        cone.rotation.x = Math.PI / 2; // ConeGeometry points +y; stand it up along +z
        const head = new THREE.Shape();
        head.moveTo(0.72, 0); head.lineTo(0.34, 0.2); head.lineTo(0.42, 0); head.lineTo(0.34, -0.2); head.closePath();
        // Flat, at the cone's mid-height, and drawn over the cloud: a desk between the camera
        // and the floor must not hide which way the robot points.
        const arrow = new THREE.Mesh(new THREE.ShapeGeometry(head),
          new THREE.MeshBasicMaterial({ color: new THREE.Color(r.color), side: THREE.DoubleSide, depthTest: false }));
        arrow.renderOrder = 3;
        m = new THREE.Group();
        m.add(cone, arrow);
        scene.add(m); markers.set(r.id, m);
      }
      m.visible = !!r.pose;
      if (r.pose) {
        const yaw = r.pose.yaw || 0;
        const moved = Math.abs(m.position.x - r.pose.x) > 1e-3 || Math.abs(m.position.y - r.pose.y) > 1e-3
          || Math.abs(m.rotation.z - yaw) > 1e-3;
        m.position.set(r.pose.x, r.pose.y, 0.35);
        m.rotation.z = yaw;   // the group turns about map z: the arrowhead's +x is the robot's forward
        if (moved) needsRender = true;
      }
      syncPath(r);
    }
  }
  // Nav2's current plan (/<id>/plan) as a line on the floor, in the robot's colour (2026-12-07):
  // where it means to go, in the cloud and the Reconstruction alike. Just above the
  // floor the model was built on (the drop model's floor_z when there is one), drawn over it.
  const paths = new Map(); // id -> {line, key}
  function syncPath(r) {
    let p = paths.get(r.id);
    const plan = r.plan && r.plan.length > 1 && r.pose ? r.plan : null;
    const key = plan ? `${plan.length}:${plan[0]}:${plan[plan.length - 1]}` : "";
    if (p && p.key === key) return;
    if (!p) {
      const line = new THREE.Line(new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: new THREE.Color(r.color), depthTest: false, transparent: true, opacity: 0.95 }));
      line.renderOrder = 4; line.frustumCulled = false;
      scene.add(line); p = { line, key: "" }; paths.set(r.id, p);
    }
    p.key = key;
    p.line.visible = !!plan;
    if (plan) {
      const z = ((drop && drop.model && drop.model.meta && drop.model.meta.floor_z) || 0) + 0.04;
      p.line.geometry.dispose();
      p.line.geometry = new THREE.BufferGeometry().setFromPoints(plan.map(([x, y]) => new THREE.Vector3(x, y, z)));
    }
    needsRender = true;
  }

  function subscribe() {
    if (!renderer || sub) return;
    sub = new ROSLIB.Topic({ ros, name: TOPIC, messageType: "sensor_msgs/PointCloud2", throttle_rate: THROTTLE_MS, queue_length: 1, reconnect_on_close: true });
    sub.subscribe(onCloud);
  }
  function unsubscribe() {
    if (sub) { sub.unsubscribe(); sub = null; }
  }
  function show() {
    visible = true;
    if (!renderer) return;
    size();
    syncMode(); // subscribes in cloud mode, starts the worker polls in the model's
  }
  function hide() {
    visible = false;
    markStage();
    unsubscribe();
    if (drop) drop.hide(); // stops polling the worker
  }

  // camera / controls: for the offline tests (webui/tests/droppoint_test.mjs), which project
  // the scene to the screen to click it for real.
  window.sortbotsCloud = { mount, show, hide, setRobots, setMode, get mode() { return mode; }, get drop() { return drop; },
    get camera() { return camera; }, get controls() { return controls; } };
})();
