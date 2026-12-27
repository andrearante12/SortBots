// SortBots operator view (webui/operator.html). Fleet-first: every robot, one map,
// the task list and the waypoints, with one robot's live view a click away. It is
// the only GUI: the old per-robot dashboard (app.js) was removed 2026-10-23, and
// comments below that cite "app.js" mean its lessons, kept for the rationale.
//
// Talks to two things, like the rest of the webui:
//   - rosbridge (9090)   live topics: /map, /tf, per-robot plan / explore_status /
//                        task_status / action status / obstacles, and the commands this page
//                        sends (dispatch_task, explore_cmd, navigate_to_pose, cmd_vel)
//                        and the fleet auction's /fleet/task_board (gateway:
//                        liveness, battery, who owns which task, latched alarms)
//   - serve.py (HTTP)    /api/robots, /api/nav_waypoints (waypoints, which are
//                        also the task endpoints), /api/session (console control)
// The session panel itself is scenarios.js, unchanged apart from tolerating the
// missing live-view panes; this file only reads /api/session to label the header.
//
// Every ROSLIB.Topic passes reconnect_on_close: true for the same reason app.js
// does: roslib reopens the websocket but does NOT resend subscribe ops.

(() => {
  "use strict";

  const HOST = window.location.hostname || "localhost";
  // Over https (Tailscale Funnel, 2026-10-28) the browser forbids ws:// and http://
  // sub-requests (mixed content), and Funnel only exposes 443/8443/10000, so the
  // funnel maps 8443 -> rosbridge 9090.
  const SECURE = window.location.protocol === "https:";
  const ROSBRIDGE_URL = SECURE ? `wss://${HOST}:8443` : `ws://${HOST}:9090`;
  // Camera frames come from serve.py (same origin), never web_video_server's 8080:
  // 3.1.0 deadlocks for good with ~4 /snapshot requests in flight (2026-11-28), and
  // Split mode in two tabs was exactly that. serve.py sends one request per topic
  // upstream and shares it between tabs (webui/snapshot_proxy.py).
  const snapshotUrl = (topic) => `/api/snapshot?topic=${encodeURIComponent(topic)}&_=${Date.now()}`;
  // A robot whose base_link transform hasn't updated for this long is "not responding".
  const ONLINE_TTL_MS = 5000;
  // explore_status / task_status are heartbeats; silence means the node is gone.
  const EXPLORE_TTL_MS = 6000;
  const COLORS = ["#2f6fed", "#ef7d1a", "#8a5cf0", "#e0457b", "#1aa6a6", "#7a8b1f"];
  // obstacle_detector.py publishes at ~10 Hz; a robot whose last list is older than
  // this has its markers dropped rather than left frozen where someone used to be.
  const OBSTACLE_TTL_MS = 1500;
  const OBSTACLE_RED = "#e5484d";
  const GOAL_STATES = { 1: "accepted", 2: "navigating", 3: "cancelling", 4: "arrived", 5: "cancelled", 6: "failed" };

  const $ = (s) => document.querySelector(s);
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
  const nameOf = (id) => id.replace(/^robot_/, "Robot ");

  // -- state ------------------------------------------------------------------

  const robots = new Map(); // id -> {id, color, pose, linkAt, plan, explore, exploreAt, task, taskAt, queueDepth, nav, navStamp, odom, odomAt}
  // Cards can be open for several robots at once (each with its own camera). `selected`
  // is the one map commands go to: the card opened or clicked into most recently.
  const open = new Set();
  let selected = null;
  let tool = "select";
  let view3d = false; // main stage is the 3D point cloud
  let stageView = "2d"; // "2d" map | "3d" cloud | "sim" (Isaac's own render, sim only) | "drive" (real base, operator_drive.js)
  let waypoints = []; // [{name, x, y, yaw}], the server's copy — also the task endpoints
  let gateway = null; // {x, y}: the fleet gateway pin (comms overlay), server's copy
  let platform = null; // "sim" | "real", from serve.py; the Teleport tool is sim-only
  let tasks = []; // [{id, kind: "goto"|"pickup"|"drop", goto, pickup, dropoff, drop, robot, state, at, reason}]
  let surfaceClasses = ["table"]; // what a Drop can set a package down on (serve.py /api/surface_classes)
  let dropAt = null; // {x, y}: the Drop tool's clicked point while its confirm is open
  let session = null; // last /api/session body, null until the first answer
  const START_WAIT_MS = 30000;
  let startAskedAt = null; // when a start was asked for, until the session says it is starting
  let controlAvailable = true; // false once /api/session answers 503
  let mapInfo = null;
  let mapCanvas = null;
  let mappedM2 = 0;
  let knownBox = null; // [minX, minY, maxX, maxY] of non-unknown cells, world metres
  let dirty = true;

  // -- the robot's computer rebooting or dropping off Wi-Fi ----------------------------------
  // The page is served by the robot's own console, so while it is down nothing at this address
  // answers: a fresh load can only show the browser's error. A page that is ALREADY open can do
  // better, and say what has come back as the robot boots (2026-11-16: it sat on a stale view).
  // Stages: the GUI server answers (/api/session), the live link (rosbridge), the robot stack
  // (session + robots online). Shown once the server has been gone OUTAGE_SHOW_MS, so a Wi-Fi
  // blip doesn't flash it; it closes by itself OUTAGE_DONE_MS after the robots are back.
  const OUTAGE_SHOW_MS = 4000, OUTAGE_DONE_MS = 2500;
  const outage = {
    downAt: null, serverAt: null, rosAt: null, rosUp: false, doneAt: null, timer: null, dismissed: false,
    server(ok) {
      const now = performance.now();
      if (!ok && this.downAt === null) { this.downAt = now; this.serverAt = this.rosAt = this.doneAt = null; this.dismissed = false; }
      if (ok && this.downAt !== null && this.serverAt === null) {
        this.serverAt = now;
        // the console restarted: what it serves may have changed (branch, consoles, robots)
        refreshRoster(); loadVersion(); loadConsoles();
      }
      this.tick();
    },
    ros(up) {
      this.rosUp = up;
      if (up && this.downAt !== null && this.rosAt === null) this.rosAt = performance.now();
      this.tick();
    },
    tick() {
      if (this.downAt === null) return;
      const now = performance.now(), el = $("#outage");
      if (!el) return;
      const mmss = (ms) => { const t = Math.max(0, Math.round(ms / 1000)); return `${Math.floor(t / 60)}:${String(t % 60).padStart(2, "0")}`; };
      const since = (t) => (t === null ? "" : mmss(t - this.downAt));
      const list = [...robots.values()], up = list.filter(online).length;
      const running = session && session.state === "running", starting = session && session.state === "starting";
      let stack, stackOk = false;
      if (this.serverAt === null) stack = "";
      else if (!controlAvailable) { stack = "no session control on this console"; stackOk = true; }
      else if (running && list.length && up === list.length) { stack = `${up} of ${list.length} online`; stackOk = true; }
      else if (running) stack = `starting: ${up} of ${list.length || "?"} robots online`;
      else if (starting) stack = PHASE_TEXT[session.phase] || session.phase_label || "starting";
      else { stack = "not started"; stackOk = true; }
      const done = this.serverAt !== null && this.rosUp && stackOk;
      if (done && this.doneAt === null) this.doneAt = now;
      if (!done) this.doneAt = null;
      if (this.doneAt !== null && now - this.doneAt > OUTAGE_DONE_MS) {
        this.downAt = null; el.hidden = true; clearInterval(this.timer); this.timer = null; return;
      }
      if (now - this.downAt < OUTAGE_SHOW_MS || this.dismissed) return;
      el.hidden = false;
      if (!this.timer) this.timer = setInterval(() => this.tick(), 1000);
      const row = (ok, pend, text, at) => `<li class="${ok ? "ok" : pend ? "pend" : "wait"}"><i>${ok ? "&#10003;" : pend ? "&hellip;" : "&middot;"}</i><span>${text}</span><time>${at}</time></li>`;
      $("#outage-title").textContent = done ? "Robot back online" : this.serverAt === null ? "Robot offline: rebooting or out of Wi-Fi" : "Robot coming back";
      $("#outage-time").textContent = mmss(now - this.downAt);
      $("#outage-steps").innerHTML =
        row(this.serverAt !== null, this.serverAt === null, this.serverAt === null ? "Waiting for the robot's computer (a boot takes about a minute)" : "GUI server back", since(this.serverAt)) +
        row(this.rosUp && this.rosAt !== null, this.serverAt !== null && !this.rosUp, "Live link (rosbridge)", since(this.rosAt)) +
        row(stackOk && this.serverAt !== null, this.serverAt !== null && !stackOk, `Robot stack${stack ? ": " + esc(stack) : ""}`, "");
      const late = this.serverAt === null && now - this.downAt > 180000;
      $("#outage-hint").hidden = !late;
      $("#outage-start").hidden = !(this.serverAt !== null && controlAvailable && !running && !starting);
    },
  };

  // -- rosbridge --------------------------------------------------------------

  // The fleet hub (serve.py --hub, webui/hub.py, 2026-12-06) sets window.__sortbotsHub before
  // this script: one page for every real robot, each robot keeping its own stack and its own
  // rosbridge. The page opens one connection per robot. A robot's /<id>/... topics go to that
  // robot's connection; a global topic (/tf, /map_anchors, /map, /fleet/*) is subscribed on
  // every connection, since each robot publishes its own frames, and published on the first
  // only, so a request isn't sent once per robot. Off the hub: one connection, as before.
  const HUB = window.__sortbotsHub && Array.isArray(window.__sortbotsHub.robots) && window.__sortbotsHub.robots.length
    ? window.__sortbotsHub : null;
  const ROBOT_TOPIC = /^\/(robot_[A-Za-z0-9_]+)\//;
  const connUp = new Map();
  function linkChanged() {
    const any = [...connUp.values()].some(Boolean);   // the hub: down only when every robot is
    $("#link-down").hidden = any;
    outage.ros(any);
    if (HUB) renderFleet();   // a robot's card turns "connected" or "offline" with its own link
  }
  function openRos(url, key) {
    const r = new ROSLIB.Ros({ url });
    r.on("connection", () => { connUp.set(key, true); linkChanged(); });
    r.on("close", () => {
      connUp.set(key, false);
      linkChanged();
      setTimeout(() => r.connect(url), 2000);
    });
    r.on("error", (e) => { if (!HUB) $("#link-down").hidden = false; console.error(`rosbridge error (${key})`, e); });
    return r;
  }
  const conns = new Map(); // robot id -> its rosbridge (hub only)
  if (HUB) for (const r of HUB.robots) conns.set(r.id, openRos(r.rosbridge, r.id));
  const ros = HUB ? conns.values().next().value : openRos(ROSBRIDGE_URL, "local");
  const rosFor = (name) => { const m = HUB && ROBOT_TOPIC.exec(name || ""); return (m && conns.get(m[1])) || ros; };
  function fanTopic(name, messageType, extra) {
    const parts = [...conns].map(([id, r]) => ({ id, t: new ROSLIB.Topic({ ros: r, name, messageType, reconnect_on_close: true, ...extra }) }));
    return {
      name,
      subscribe(cb) { for (const p of parts) p.t.subscribe((msg) => cb(msg, p.id)); },
      unsubscribe() { for (const p of parts) p.t.unsubscribe(); },
      advertise() { if (parts[0]) parts[0].t.advertise(); },
      publish(m) { if (parts[0]) parts[0].t.publish(m); },
    };
  }
  const topic = (name, messageType, extra) => (HUB && !ROBOT_TOPIC.test(name)
    ? fanTopic(name, messageType, extra)
    : new ROSLIB.Topic({ ros: rosFor(name), name, messageType, reconnect_on_close: true, ...extra }));
  // The hub gets a /map from every robot (each runs its own map_merge): it draws the selected
  // robot's, else the first robot's, rather than flick between them.
  const mapFromHere = (from) => !HUB || !from || from === (selected && conns.has(selected) ? selected : conns.keys().next().value);
  const publishers = new Map();
  function publish(name, messageType, msg) {
    if (!publishers.has(name)) publishers.set(name, topic(name, messageType));
    publishers.get(name).publish(new ROSLIB.Message(msg));
  }
  const publishString = (name, data) => publish(name, "std_msgs/String", { data });

  // -- TF: robot poses ----------------------------------------------------------
  // Same approach as app.js: compose map -> <id>/map -> <id>/odom -> <id>/base_link
  // from /tf, /tf_static and /map_anchors ourselves rather than ask a tf2 node.
  // Every robot lives in the one world `map` frame, so one tree serves the fleet.

  const tfTree = new Map(); // child -> {parent, t, q}
  const normFrame = (f) => (f || "").replace(/^\//, "");

  function quatMul(a, b) {
    return {
      x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
  }
  function quatRotate(q, v) {
    const { x, y, z, w } = q;
    const tx = 2 * (y * v.z - z * v.y), ty = 2 * (z * v.x - x * v.z), tz = 2 * (x * v.y - y * v.x);
    return { x: v.x + w * tx + (y * tz - z * ty), y: v.y + w * ty + (z * tx - x * tz), z: v.z + w * tz + (x * ty - y * tx) };
  }
  function lookupPose(frame) {
    let acc = { t: { x: 0, y: 0, z: 0 }, q: { x: 0, y: 0, z: 0, w: 1 } };
    let cur = normFrame(frame);
    for (let hops = 0; hops < 16; hops++) { // bounded: a cycle must not spin a /tf callback
      if (cur === "map") {
        return { x: acc.t.x, y: acc.t.y, yaw: Math.atan2(2 * (acc.q.w * acc.q.z + acc.q.x * acc.q.y), 1 - 2 * (acc.q.y * acc.q.y + acc.q.z * acc.q.z)) };
      }
      const link = tfTree.get(cur);
      if (!link) return null;
      const r = quatRotate(link.q, acc.t);
      acc = { t: { x: link.t.x + r.x, y: link.t.y + r.y, z: link.t.z + r.z }, q: quatMul(link.q, acc.q) };
      cur = link.parent;
    }
    return null;
  }

  function onTf(msg) {
    const now = performance.now();
    for (const tr of msg.transforms || []) {
      const child = normFrame(tr.child_frame_id);
      tfTree.set(child, { parent: normFrame(tr.header.frame_id), t: tr.transform.translation, q: tr.transform.rotation });
      if (child.endsWith("/base_link")) {
        const r = robots.get(child.slice(0, -"/base_link".length));
        if (r) r.linkAt = now;
      }
    }
  }
  topic("/tf", "tf2_msgs/TFMessage", { throttle_rate: 50 }).subscribe(onTf);
  topic("/tf_static", "tf2_msgs/TFMessage").subscribe(onTf);
  // map_merge's per-robot map -> <id>/map anchors; its own subscription because
  // sharing /tf's throttle window starves it (see app.js).
  topic("/map_anchors", "tf2_msgs/TFMessage").subscribe(onTf);

  // -- map ----------------------------------------------------------------------

  // -- theme --------------------------------------------------------------------------
  // CSS owns the palette (custom properties, dark via prefers-color-scheme or a pinned
  // data-theme). Canvas code can't use var(), so it reads the resolved values here and
  // re-reads them whenever the theme changes.
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  // "#rrggbb" -> 0xAABBGGRR, the byte order of a Uint32 view over little-endian RGBA.
  const abgr = (hex) => { const n = parseInt(hex.slice(1), 16); return (0xff000000 | ((n & 0xff) << 16) | (n & 0xff00) | (n >> 16)) >>> 0; };
  let palette = {};
  function readPalette() {
    palette = {
      bg: css("--map-bg"), ink: css("--map-ink"), robotInk: css("--map-robot-ink"),
      unknown: abgr(css("--map-unknown")), free: abgr(css("--map-free")), occ: abgr(css("--map-occ")),
      occCss: css("--map-occ"), // the People layer paints its blocks in the map's own ink
    };
  }
  const systemDark = window.matchMedia("(prefers-color-scheme: dark)");
  const isDark = () => (document.documentElement.dataset.theme ? document.documentElement.dataset.theme === "dark" : systemDark.matches);
  function applyTheme() {
    const btn = $("#theme"), dark = isDark();
    btn.textContent = dark ? "\u2600" : "\u263E"; // sun / moon: the mode a click switches to
    btn.title = btn.ariaLabel = dark ? "Switch to light mode" : "Switch to dark mode";
    readPalette();
    if (lastMap) handleMap(lastMap); // the grid is rasterised with palette colours
    dirty = true;
  }
  $("#theme").addEventListener("click", () => {
    const next = isDark() ? "light" : "dark";
    document.documentElement.dataset.theme = next;
    try { localStorage.setItem("sortbots.theme", next); } catch (e) { /* private window: still works for this tab */ }
    applyTheme();
  });
  systemDark.addEventListener("change", applyTheme); // only matters while nothing is pinned

  let lastMap = null;
  topic("/map", "nav_msgs/OccupancyGrid").subscribe((msg, from) => { if (!mapFromHere(from)) return; lastMap = msg; handleMap(msg); });
  function handleMap(msg) {
    const { width: w, height: h, resolution: res, origin } = msg.info;
    if (!w || !h) return;
    const off = mapCanvas || document.createElement("canvas");
    off.width = w; off.height = h;
    const octx = off.getContext("2d");
    const img = octx.createImageData(w, h);
    const px = new Uint32Array(img.data.buffer);
    let known = 0, minC = w, maxC = -1, minR = h, maxR = -1;
    for (let row = 0; row < h; row++) {
      const dst = (h - 1 - row) * w; // grid row 0 is the bottom; image row 0 is the top
      for (let col = 0; col < w; col++) {
        const v = msg.data[row * w + col];
        // unknown: transparent, so the grid's rectangle doesn't show as a box (a diamond once the
        // view is turned, 2026-11-20); the canvas background is under it
        if (v < 0) { px[dst + col] = 0; continue; }
        px[dst + col] = v >= 50 ? palette.occ : palette.free;
        known++;
        if (col < minC) minC = col; if (col > maxC) maxC = col;
        if (row < minR) minR = row; if (row > maxR) maxR = row;
      }
    }
    octx.putImageData(img, 0, 0);
    mapCanvas = off;
    mapInfo = msg.info;
    mappedM2 = known * res * res;
    knownBox = maxC < 0 ? null : [
      origin.position.x + minC * res, origin.position.y + minR * res,
      origin.position.x + (maxC + 1) * res, origin.position.y + (maxR + 1) * res,
    ];
    if (!view.moved) fitView();
    render();
  }

  // -- view (pan / zoom / rotate) -------------------------------------------------
  // rot (2026-11-20): how far the map is turned on screen, radians, counter-clockwise; the
  // view's only, never the map's. Text stays upright. Remembered per browser.

  const view = { cx: 0, cy: 0, scale: 20, rot: 0, moved: false }; // centre in world m, px per m
  try { view.rot = Number(localStorage.getItem("sortbots.mapRot")) || 0; } catch (e) { /* storage blocked: north up */ }
  const canvas = $("#map");
  const ctx = canvas.getContext("2d");
  let cssW = 0, cssH = 0;

  function resize() {
    const r = canvas.parentElement.getBoundingClientRect(), d = window.devicePixelRatio || 1;
    if (!r.width || !r.height) return; // the left bar has taken the whole window: keep the last fit
    cssW = r.width; cssH = r.height;
    canvas.width = Math.round(cssW * d); canvas.height = Math.round(cssH * d);
    ctx.setTransform(d, 0, 0, d, 0, 0);
    if (!view.moved) fitView();
    dirty = true;
  }
  // Everything the map draws or hit-tests goes through these two (and screenToWorldDelta for
  // pan and zoom), so the rotation lives here; a world angle drawn straight onto the canvas
  // adds view.rot itself (the robot and waypoint arrows, the movers' arrows and ellipses).
  const toPx = (x, y) => {
    const ex = (x - view.cx) * view.scale, ey = (y - view.cy) * view.scale, c = Math.cos(view.rot), s = Math.sin(view.rot);
    return [cssW / 2 + ex * c - ey * s, cssH / 2 - (ex * s + ey * c)];
  };
  // A screen offset (px, y down) as a world offset (m).
  const screenToWorldDelta = (dpx, dpy) => {
    const c = Math.cos(view.rot), s = Math.sin(view.rot), ex = dpx, ey = -dpy;
    return [(ex * c + ey * s) / view.scale, (-ex * s + ey * c) / view.scale];
  };
  const toWorld = (px, py) => {
    const [dx, dy] = screenToWorldDelta(px - cssW / 2, py - cssH / 2);
    return [view.cx + dx, view.cy + dy];
  };
  function setMapRot(rad) {
    view.rot = Math.atan2(Math.sin(rad), Math.cos(rad));   // keep it in (-pi, pi]
    if (Math.abs(view.rot) < 1e-9) view.rot = 0;
    try { localStorage.setItem("sortbots.mapRot", String(view.rot)); } catch (e) { /* this tab only */ }
    syncMapDial();
    dirty = true;
  }
  // The gizmo's x and y arrows lie where the map's axes do on screen; the readout is the turn.
  function syncMapDial() {
    const dial = $("#map-dial");
    if (!dial) return;
    const deg = Math.round(view.rot * 180 / Math.PI);
    dial.querySelector(".frame").setAttribute("transform", `rotate(${-view.rot * 180 / Math.PI})`);
    dial.querySelector(".deg").textContent = `${deg}°`;
    dial.setAttribute("aria-valuenow", String(deg));
  }

  function fitView() {
    let box = knownBox ? [...knownBox] : null;
    for (const r of robots.values()) {
      if (!r.pose) continue;
      box = box ? [Math.min(box[0], r.pose.x), Math.min(box[1], r.pose.y), Math.max(box[2], r.pose.x), Math.max(box[3], r.pose.y)]
                : [r.pose.x, r.pose.y, r.pose.x, r.pose.y];
    }
    if (!box || !cssW) return;
    const pad = 2; // m of breathing room
    const bw = Math.max(box[2] - box[0] + 2 * pad, 8), bh = Math.max(box[3] - box[1] + 2 * pad, 8);
    // the turned box's extent on screen
    const c = Math.abs(Math.cos(view.rot)), s = Math.abs(Math.sin(view.rot)), w = bw * c + bh * s, h = bw * s + bh * c;
    view.scale = Math.min((cssW - 120) / w, (cssH - 80) / h);
    view.cx = (box[0] + box[2]) / 2; view.cy = (box[1] + box[3]) / 2;
    dirty = true;
  }

  // -- obstacles (nodes/obstacle_detector.py) ----------------------------------------
  // Positions arrive in <id>/base_link and velocities in the detector's world frame
  // (<id>/odom, or base_link when it had no odom TF). Both are placed in `map` once, on
  // arrival, with the poses /tf gives right then, so a marker stays put while the robot
  // carries on moving instead of swinging around with it until the next message.
  // The Kalman look-ahead (`pred`, points in the world frame) and the position
  // covariance (`cov`) go through the world frame's full pose, not just its yaw.
  function obstaclesInMap(p, base, world) {
    const c = Math.cos(base.yaw), s = Math.sin(base.yaw);
    const toMap = (x, y) => [base.x + c * x - s * y, base.y + s * x + c * y];
    const w = world || base, vc = Math.cos(w.yaw), vs = Math.sin(w.yaw);
    const wToMap = (x, y) => [w.x + vc * x - vs * y, w.y + vs * x + vc * y];
    return (p.obstacles || []).map((o) => {
      const [x0, y0] = o.min, [x1, y1] = o.max, v = o.vel || [0, 0];
      let cov = null;
      if (o.cov) { // R C R^T for the 2x2 [[sxx, sxy], [sxy, syy]]
        const [a, b, d] = o.cov;
        cov = [vc * (vc * a - vs * b) - vs * (vc * b - vs * d),
               vs * (vc * a - vs * b) + vc * (vc * b - vs * d),
               vs * (vs * a + vc * b) + vc * (vs * b + vc * d)];
      }
      return {
        id: o.track_id, moving: !!o.moving, speed: o.speed_mps || 0, range: o.range_m,
        at: toMap(o.centroid[0], o.centroid[1]),
        corners: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]].map(([a, b]) => toMap(a, b)),
        vel: [vc * v[0] - vs * v[1], vs * v[0] + vc * v[1]],
        pred: (o.pred || []).map(([h, x, y]) => [h, ...wToMap(x, y)]),
        cov,
      };
    });
  }
  // 2-sigma ellipse axes (semi-major, semi-minor, angle) of a [sxx, sxy, syy] covariance.
  function covEllipse(cov) {
    const [a, b, d] = cov, tr = (a + d) / 2, det = a * d - b * b;
    const disc = Math.sqrt(Math.max(0, tr * tr - det));
    const l1 = Math.max(tr + disc, 1e-9), l2 = Math.max(tr - disc, 1e-9);
    return [2 * Math.sqrt(l1), 2 * Math.sqrt(l2), Math.abs(b) < 1e-12 ? (a >= d ? 0 : Math.PI / 2) : Math.atan2(l1 - a, b)];
  }
  function onObstacles(r, p) {
    r.obstacles = p; r.obstaclesAt = performance.now();
    const base = lookupPose(`${r.id}/base_link`);
    const world = p.world_frame ? lookupPose(p.world_frame) : null;
    const had = r.obstaclesMap.some((o) => o.moving);
    r.obstaclesMap = base ? obstaclesInMap(p, base, world) : [];
    if (had || r.obstaclesMap.some((o) => o.moving)) dirty = true;
    drawCamObstacles(r.id);
  }

  // Map: only MOVING obstacles. Static ones are mostly shelving the map already shows,
  // and drawing every cluster would bury the robots under boxes.
  function drawObstacles() {
    ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
    for (const r of robots.values()) {
      for (const o of r.obstaclesMap) {
        if (!o.moving) continue;
        ctx.fillStyle = OBSTACLE_RED; ctx.strokeStyle = OBSTACLE_RED; ctx.lineWidth = 2;
        ctx.globalAlpha = 0.3; ctx.beginPath();
        o.corners.forEach(([x, y], i) => { const [a, b] = toPx(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
        ctx.closePath(); ctx.fill(); ctx.globalAlpha = 1; ctx.stroke();
        const [a, b] = toPx(o.at[0], o.at[1]);
        ctx.beginPath(); ctx.arc(a, b, 5, 0, 7); ctx.fill();
        // A person's footprint is a few pixels at fleet zoom; the halo is what's found.
        ctx.globalAlpha = 0.35; ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(a, b, 12, 0, 7); ctx.stroke();
        ctx.globalAlpha = 1; ctx.lineWidth = 2;
        // Where it will be in one second at this velocity, floored so a slow walker's
        // arrow is still visible at fleet zoom.
        const len = Math.max(Math.hypot(o.vel[0], o.vel[1]) * view.scale, 14);
        const ang = Math.atan2(-o.vel[1], o.vel[0]) - view.rot; // canvas y points down; the view's turn
        const ex = a + Math.cos(ang) * len, ey = b + Math.sin(ang) * len;
        ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(ex, ey); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(ex, ey);
        ctx.lineTo(ex - Math.cos(ang - 0.45) * 8, ey - Math.sin(ang - 0.45) * 8);
        ctx.lineTo(ex - Math.cos(ang + 0.45) * 8, ey - Math.sin(ang + 0.45) * 8);
        ctx.closePath(); ctx.fill();
        // The Kalman look-ahead: a dotted line through the predicted points and a
        // 2-sigma ellipse of the position uncertainty at the last one — where the
        // costmap's predicted ribbon ends. Faint, so it never reads as a plan.
        if (o.pred && o.pred.length) {
          ctx.globalAlpha = 0.6; ctx.setLineDash([3, 4]); ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.moveTo(a, b);
          for (const [, px, py] of o.pred) { const [qa, qb] = toPx(px, py); ctx.lineTo(qa, qb); }
          ctx.stroke(); ctx.setLineDash([]);
          // The end point solid: it is where the costmap's predicted ribbon ends.
          const [, lx, ly] = o.pred[o.pred.length - 1], [la, lb] = toPx(lx, ly);
          ctx.globalAlpha = 1; ctx.beginPath(); ctx.arc(la, lb, 3.5, 0, 7); ctx.fill();
          if (o.cov) {
            const [r1, r2, ang] = covEllipse(o.cov);
            ctx.globalAlpha = 0.15; ctx.beginPath();
            ctx.ellipse(la, lb, Math.max(3, r1 * view.scale), Math.max(3, r2 * view.scale), -(ang + view.rot), 0, 7);
            ctx.fill();
          }
          ctx.globalAlpha = 1; ctx.lineWidth = 2;
        }
        const label = `moving · ${o.speed.toFixed(1)} m/s`;
        const tw = ctx.measureText(label).width + 10;
        ctx.fillRect(a - tw / 2, b - 30, tw, 16);
        ctx.fillStyle = "#fff"; ctx.fillText(label, a, b - 18);
      }
    }
  }

  // -- map layers: People and Costmap (2026-11-20; blocks, not trails, 2026-11-25) ------------
  // The SLAM map is the permanent record, so movers are kept out of it (depth_static) and a
  // keyframe can't be un-painted. These two are the live picture beside it:
  //   People: /<id>/movers (nodes/dynamic_obstacle_filter.py mover_cells), the segmented
  //     movers' floor cells, painted as occupied blocks in the map's own ink so a person reads
  //     as the obstacle they are, and red while they move. Only the newest report is drawn:
  //     each one replaces the last (held MOVER_HOLD_MS so one missed report doesn't blink),
  //     nothing trails or fades, and where they were is plain floor again. The red fading
  //     trail this replaced read as a smear and hid that the person had moved on.
  //   Costmap: Nav2's local costmap (/<id>/local_costmap/costmap, from raw depth, people
  //     included): what the planner avoids right now. Subscribed only while shown (~50 KB a
  //     message through rosbridge).
  //   Whole map: Nav2's global costmap (/<id>/global_costmap/costmap, 2026-12-08): the saved or
  //     live SLAM map with its inflation, i.e. everywhere the planner can and can't route, not
  //     just the patch around the robot. Fainter than the local one, which draws over it.
  //     Throttled to one message in 5 s: a large map is a large grid through rosbridge.
  // All remembered per browser; toggled by the buttons over the map (operator.html #map-layers).
  // Moving: the obstacle detector's verdict when one of its moving tracks is within
  // MOVER_TRACK_M of the blob (it tracks velocity in odom, Kalman-damped, and trails a walker
  // by up to ~1 m, 2026-11-25); otherwise the blob's own displacement from the nearest blob of
  // the previous report, over SIM time (the reports' stamps): wall time halved every speed
  // when the sim ran at 0.5x and a 1.2 m/s walker came out gray. MOVER_MOVING_MPS sits above
  // the centroid jitter of a standing person (~0.05 m a report at 5 Hz) and well below a walk.
  const MOVER_HOLD_MS = 1000, MOVER_TRACK_M = 1.5, MOVER_MOVING_MPS = 0.4, COST_INK = [138, 92, 240]; // --tc of .pill.exploring
  const layers = { people: true, costmap: false, gcostmap: false, actors: true }; // actors: the sim's TRUE walkers and their routes (drawWorld)
  // The two costmap layers: topic, throttle, and how strong (lethal alpha, ramp scale).
  const COSTMAPS = {
    gcostmap: { topic: "global_costmap/costmap", throttle: 5000, lethal: 110, ramp: 0.55, base: 10 },
    costmap: { topic: "local_costmap/costmap", throttle: 500, lethal: 170, ramp: 0.9, base: 20 },
  };
  try { Object.assign(layers, JSON.parse(localStorage.getItem("sortbots.mapLayers") || "{}")); } catch (e) { /* defaults */ }

  function onMovers(r, p) {
    const base = lookupPose(p.frame || `${r.id}/base_link`);
    if (!base) return;
    const c = Math.cos(base.yaw), s = Math.sin(base.yaw);
    const toMap = ([x, y]) => [base.x + c * x - s * y, base.y + s * x + c * y];
    const now = performance.now(), prev = r.movers[0];
    const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
    const blobs = (p.movers || []).map((m) => ({ at: toMap(m.at), cells: m.cells.map(toMap), moving: false }));
    for (const b of blobs) {
      if (r.obstaclesMap.some((o) => o.moving && dist(o.at, b.at) <= MOVER_TRACK_M)) { b.moving = true; continue; }
      if (!prev || !prev.blobs.length) continue;
      const dt = typeof p.stamp === "number" && typeof prev.stamp === "number" ? p.stamp - prev.stamp : (now - prev.t) / 1000;
      const d = Math.min(...prev.blobs.map((q) => dist(q.at, b.at)));
      b.moving = dt > 0 && d <= MOVER_TRACK_M && d / dt >= MOVER_MOVING_MPS;
    }
    r.movers = blobs.length ? [{ t: now, stamp: p.stamp, cell: p.cell_m || 0.1, blobs }] : [];
    dirty = true;
  }
  function drawMovers() {
    if (!layers.people) return;
    for (const r of robots.values()) {
      const m = r.movers[0];
      if (!m) continue;
      const half = Math.max(1.5, (m.cell * view.scale) / 2);
      for (const b of m.blobs) {
        ctx.fillStyle = b.moving ? OBSTACLE_RED : palette.occCss;
        for (const [x, y] of b.cells) {
          const [a, bb] = toPx(x, y);
          ctx.save(); ctx.translate(a, bb); ctx.rotate(-view.rot); ctx.fillRect(-half, -half, 2 * half, 2 * half); ctx.restore();
        }
      }
    }
  }
  const moversShown = () => layers.people && [...robots.values()].some((r) => r.movers.length);

  // Rasterised once per message; placed at draw time with the grid frame's live pose.
  function onCostmap(r, msg, kind = "costmap") {
    const { width: w, height: h } = msg.info;
    if (!w || !h) return;
    const k0 = COSTMAPS[kind], held = r.costmaps[kind];
    const off = (held && held.canvas) || document.createElement("canvas");
    off.width = w; off.height = h;
    const octx = off.getContext("2d"), img = octx.createImageData(w, h), d = img.data;
    for (let row = 0; row < h; row++) {
      const dst = (h - 1 - row) * w; // grid row 0 is the bottom
      for (let col = 0; col < w; col++) {
        const v = msg.data[row * w + col];
        if (v <= 0) continue;
        // lethal and inscribed strong; the inflation ramp faint, so it reads as a margin
        const a = v >= 99 ? k0.lethal : k0.base + Math.round(v * k0.ramp), k = 4 * (dst + col);
        d[k] = COST_INK[0]; d[k + 1] = COST_INK[1]; d[k + 2] = COST_INK[2]; d[k + 3] = a;
      }
    }
    octx.putImageData(img, 0, 0);
    r.costmaps[kind] = { canvas: off, info: msg.info, frame: msg.header.frame_id };
    dirty = true;
  }
  function drawCostmaps() {
    for (const kind of Object.keys(COSTMAPS)) if (layers[kind]) drawCostmap(kind); // whole map first, local over it
  }
  function drawCostmap(kind) {
    for (const r of robots.values()) {
      const cm = r.costmaps[kind];
      const pose = cm && lookupPose(cm.frame);
      if (!pose) continue;
      const { width: w, height: h, resolution: res, origin } = cm.info;
      // the image's top-left (grid x min, y max) in map, then turned by the frame's yaw and the view's
      const ox = origin.position.x, oy = origin.position.y + h * res, c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
      const [dx, dy] = toPx(pose.x + c * ox - s * oy, pose.y + s * ox + c * oy);
      ctx.imageSmoothingEnabled = false;
      ctx.save(); ctx.translate(dx, dy); ctx.rotate(-(view.rot + pose.yaw));
      ctx.drawImage(cm.canvas, 0, 0, w * res * view.scale, h * res * view.scale);
      ctx.restore();
    }
  }
  function syncCostmapSub(r) {
    for (const [kind, c] of Object.entries(COSTMAPS)) {
      if (layers[kind] && !r.costmapSubs[kind]) {
        r.costmapSubs[kind] = topic(`/${r.id}/${c.topic}`, "nav_msgs/OccupancyGrid", { throttle_rate: c.throttle, queue_length: 1 });
        r.costmapSubs[kind].subscribe((msg) => onCostmap(r, msg, kind));
      } else if (!layers[kind] && r.costmapSubs[kind]) {
        r.costmapSubs[kind].unsubscribe(); delete r.costmapSubs[kind]; delete r.costmaps[kind];
      }
    }
  }
  // A robot that joins after a layer was switched on gets its subscription here too.
  setInterval(() => { for (const r of robots.values()) syncCostmapSub(r); }, 2000);
  function setLayer(name, on) {
    layers[name] = on;
    try { localStorage.setItem("sortbots.mapLayers", JSON.stringify(layers)); } catch (e) { /* this tab only */ }
    const b = document.querySelector(`#map-layers [data-layer="${name}"]`);
    if (b) { b.classList.toggle("on", on); b.setAttribute("aria-pressed", String(on)); }
    if (name in COSTMAPS) for (const r of robots.values()) syncCostmapSub(r);
    dirty = true;
  }

  // Camera tile, in a world with packages: what the plate detector found, which is what the
  // pick aims at. The obstacle boxes would only frame the table. Green is the plate the pick
  // controller has locked (/pick_status); amber is everything else the detector reports. Both
  // solid and labelled: a faint dashed box vanished against cardboard (2026-11-05).
  const PLATE_INK = "#22c55e", PLATE_OTHER_INK = "#f59e0b", BOX_INK = "#38bdf8";
  const PLATES_TTL_MS = 1500, PLATE_SEEN_S = 0.35, PLATE_TARGET_M = 0.2;
  const packageWorld = () => !!(worldLayout && worldLayout.packages && worldLayout.packages.length);
  // In a world whose packages carry markers, a colour guess is noise: printed cartons
  // are full of dark shapes.
  const markerWorld = () => packageWorld() && worldLayout.packages.some((k) => k.marker != null);
  const platesSeen = (r) => (r.plates && performance.now() - r.platesAt < PLATES_TTL_MS
    ? (r.plates.plates || []).filter((p) => (p.age_s || 0) <= PLATE_SEEN_S && (p.marker != null || !markerWorld())) : []);
  function plateTarget(r, plates) {
    const t = r.pick && r.pick.target;
    if (!t) return null;
    const dist = (p) => Math.hypot(p.x - t[0], p.y - t[1], p.z - t[2]);
    const best = plates.reduce((a, p) => (!a || dist(p) < dist(a) ? p : a), null);
    return best && dist(best) <= PLATE_TARGET_M ? best : null;
  }
  function drawCamPlates(c, g, r) {
    const plates = platesSeen(r), target = plateTarget(r, plates), iw = r.plates && r.plates.w, ih = r.plates && r.plates.h;
    const boxes = r.boxes && performance.now() - r.boxesAt < PLATES_TTL_MS ? r.boxes.boxes || [] : [];
    syncPerception(c, r, plates, target, boxes);
    if ((!plates.length && !boxes.length) || !iw || !ih) return;
    g.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; g.textBaseline = "bottom";
    for (const pic of c.el.querySelectorAll(".pic")) {
      const pw = pic.offsetWidth, ph = pic.offsetHeight, px = pic.offsetLeft, py = pic.offsetTop;
      if (!pw || !ph) continue;
      const k = Math.max(pw / iw, ph / ih), ox = px + (pw - iw * k) / 2, oy = py + (ph - ih * k) / 2;
      g.save(); g.beginPath(); g.rect(px, py, pw, ph); g.clip();
      for (const b of boxes) { // from depth alone: the box, where the plates below are its magnet
        const [u, v, bw, bh] = b.px, x = ox + u * k, y = oy + v * k;
        g.strokeStyle = BOX_INK; g.lineWidth = 2.5; g.strokeRect(x, y, bw * k, bh * k);
        const label = `box · ${b.size.map((s) => Math.round(s * 100)).join(" × ")} cm`, tw = g.measureText(label).width + 8, ly = Math.min(y + bh * k + 15, py + ph);
        g.fillStyle = BOX_INK; g.fillRect(x, ly - 15, tw, 15);
        g.fillStyle = "#04202e"; g.fillText(label, x + 4, ly - 1);
      }
      for (const p of plates) {
        const [u, v, bw, bh] = p.px, x = ox + u * k, y = oy + v * k, on = p === target;
        g.strokeStyle = on ? PLATE_INK : PLATE_OTHER_INK; g.lineWidth = on ? 3 : 2;
        g.strokeRect(x, y, bw * k, bh * k);
        const cx = ox + p.uv[0] * k, cy = oy + p.uv[1] * k;
        g.beginPath(); g.moveTo(cx - 7, cy); g.lineTo(cx + 7, cy); g.moveTo(cx, cy - 7); g.lineTo(cx, cy + 7); g.stroke();
        const label = `${p.marker != null ? `marker ${p.marker}` : on ? "target plate" : "plate?"} · ${p.range_m.toFixed(2)} m`, tw = g.measureText(label).width + 8, ly = Math.max(y, py + 16);
        g.fillStyle = on ? PLATE_INK : PLATE_OTHER_INK; g.fillRect(x, ly - 15, tw, 15);
        g.fillStyle = "#14130a"; g.fillText(label, x + 4, ly - 1);
      }
      g.restore();
    }
  }
  // The same detection in words: where it was in the picture, how far the depth image says
  // it is, and where those two put it on the map.
  function syncPerception(c, r, plates, target, boxes) {
    const set = (key, text) => { const el = c.perc.querySelector(`[data-p="${key}"]`); if (el.textContent !== text) el.textContent = text; };
    const shown = target || plates.reduce((a, p) => (!a || p.conf * p.px[2] * p.px[3] > a.conf * a.px[2] * a.px[3] ? p : a), null);
    const aim = r.pick && r.pick.target;
    c.perc.classList.toggle("locked", !!target);
    set("state", target ? "On target" : aim ? "Aiming at its last fix" : plates.length ? "Candidates" : "Nothing in view");
    set("n", String(plates.length));
    set("mode", r.pick && r.pick.mode === "manipulation" ? "Manipulation" : "Nav");
    set("marker", shown && shown.marker != null ? `ArUco ${shown.marker}: this side has the magnet` : "—");
    const b = boxes[0];
    set("box", b ? `x ${b.x.toFixed(3)}  y ${b.y.toFixed(3)}  z ${b.z.toFixed(3)}, on a surface at ${b.support_z.toFixed(2)} m` : "—");
    if (shown) {
      set("img", `pixel (${shown.uv.map((v) => Math.round(v)).join(", ")}), ${shown.px[2]} × ${shown.px[3]} px`);
      set("depth", `${shown.range_m.toFixed(3)} m from the lens, plane fit`);
    } else { set("img", "—"); set("depth", "—"); }
    const at = shown ? [shown.x, shown.y, shown.z] : aim;
    set("map", at ? `x ${at[0].toFixed(3)}  y ${at[1].toFixed(3)}  z ${at[2].toFixed(3)}` : "—");
    set("face", shown ? `${(Math.atan2(shown.ny, shown.nx) * 180 / Math.PI).toFixed(1)}° in the map, ${Math.round(shown.conf * 100)}% confidence` : "—");
  }

  // Camera tile: every obstacle, boxed in the depth image's pixels (in sim one camera
  // makes both images; the D435's depth is aligned to colour). The picture is drawn
  // `background-size: cover`, so invert a cover crop, not a contain letterbox.
  // The Obstacles toggle: hides these boxes on every tile and remembers it per browser. Drawing
  // only; the robot's obstacle data and the map are untouched.
  function syncObstButton(c) {
    const b = c.el.querySelector("[data-cam-obst]");
    b.classList.toggle("on", c.obstOn);
    b.setAttribute("aria-pressed", String(c.obstOn));
  }
  function setCamObst(on) {
    obstDefault = on;
    try { localStorage.setItem("sortbots.camObstacles", on ? "on" : "off"); } catch (e) { /* this tab only */ }
    for (const [id, c] of cams) { c.obstOn = on; syncObstButton(c); drawCamObstacles(id); }
  }
  function drawCamObstacles(id) {
    const c = cams.get(id);
    if (!c || !open.has(id)) return;
    const cv = c.overlay, w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    if (cv.width !== w) cv.width = w;
    if (cv.height !== h) cv.height = h;
    const g = cv.getContext("2d");
    g.clearRect(0, 0, w, h);
    const r = robots.get(id), p = r && r.obstacles;
    c.perc.hidden = !packageWorld();
    if (r && packageWorld()) return drawCamPlates(c, g, r);
    // Manipulation mode: the boxes are the table and the package the arm is working on, and
    // they covered what the operator was aiming at (2026-11-16). Back in nav mode.
    if (r && r.mode && r.mode.mode === "manip") return;
    if (!c.obstOn) return;
    if (!p || performance.now() - r.obstaclesAt > OBSTACLE_TTL_MS || !p.w || !p.h) return;
    g.font = '600 10px "IBM Plex Sans", system-ui, sans-serif'; g.textBaseline = "bottom";
    // Each picture showing gets the boxes: the depth is aligned to colour, so the same
    // pixels apply to both.
    for (const pic of c.el.querySelectorAll(".pic")) {
      const pw = pic.offsetWidth, ph = pic.offsetHeight, px = pic.offsetLeft, py = pic.offsetTop;
      if (!pw || !ph) continue;
      const k = Math.max(pw / p.w, ph / p.h), ox = px + (pw - p.w * k) / 2, oy = py + (ph - p.h * k) / 2;
      g.save(); g.beginPath(); g.rect(px, py, pw, ph); g.clip();
      for (const o of p.obstacles || []) {
        const [u0, v0, u1, v1] = o.uv;
        const x = ox + u0 * k, y = oy + v0 * k, bh = (v1 - v0) * k, color = o.moving ? OBSTACLE_RED : "#f5a524";
        g.strokeStyle = color; g.lineWidth = o.moving ? 2.5 : 1.5;
        g.strokeRect(x, y, (u1 - u0) * k, bh);
        const label = o.moving ? `moving · ${o.range_m.toFixed(1)} m` : `${o.range_m.toFixed(1)} m`;
        // Inside the box's bottom edge: the top of the tile belongs to the Camera/Depth
        // switch, and a person's box reaches it.
        const tw = g.measureText(label).width + 6, ly = Math.min(y + bh, py + ph);
        g.fillStyle = color; g.fillRect(x, ly - 13, tw, 13);
        g.fillStyle = o.moving ? "#fff" : "#15191e"; g.fillText(label, x + 3, ly - 1);
      }
      g.restore();
    }
  }

  // -- world overlay: props and scripted walkers (configs/worlds/, sim only) -----------
  // From GROUND TRUTH, never from what a robot perceived: /sim/world is the latched
  // layout (shapes, colours, paths), /sim/ground_truth the 10 Hz poses. Drawn under
  // the robots, so a running test reads at a glance: the walker, where it is going,
  // and whether the robot's red obstacle marker sits on it. Same data and look as
  // app.js's overlay; neither topic exists on a real robot, so nothing draws there.
  const WORLD_TRUTH_TTL_MS = 3000; // sim gone quiet: stop drawing walkers frozen mid-stride
  const PACKAGE_HELD_INK = "#16a34a";   // a package the magnet is holding
  const PACKAGE_PLATE_INK = "#1b1b1f";  // the magnet plate's face (simtest.world.PLATE_COLOR, near-black)
  let worldLayout = null, worldTruth = null, worldTruthAt = -Infinity;
  topic("/sim/world", "std_msgs/String").subscribe((msg) => {
    try { worldLayout = JSON.parse(msg.data); } catch (e) { return; }
    dirty = true;
  });
  topic("/sim/ground_truth", "std_msgs/String", { throttle_rate: 100, queue_length: 1 }).subscribe((msg) => {
    try { worldTruth = JSON.parse(msg.data); } catch (e) { return; }
    worldTruthAt = performance.now(); dirty = true;
    syncHeads();
    // The Sim camera's pose as Isaac has it, unless the viewer is mid-move (their
    // newer pose would be overwritten by one the sim hasn't caught up to yet).
    if (stageView === "sim" && !$("#simview").classList.contains("dragging") && performance.now() - simCam.lastSend > 1000) simCamFromTruth();
  });
  const worldLive = () => !!(worldLayout && worldLayout.world && worldTruth && performance.now() - worldTruthAt < WORLD_TRUTH_TTL_MS);
  const rgba = (c, a) => `rgba(${Math.round(c[0] * 255)},${Math.round(c[1] * 255)},${Math.round(c[2] * 255)},${a})`;
  // A simtest.geometry shape: ["circle", [x, y], r] | ["poly", [[x, y], ...]].
  function traceShape(shape) {
    ctx.beginPath();
    if (shape[0] === "circle") {
      const [a, b] = toPx(shape[1][0], shape[1][1]);
      ctx.arc(a, b, Math.max(3, shape[2] * view.scale), 0, 7);
      return;
    }
    shape[1].forEach(([x, y], i) => { const [a, b] = toPx(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
    ctx.closePath();
  }
  function actorShape(a, p) {
    // usd actors (a person, a forklift) carry the floor footprint the metrics
    // score against: a disc (radius) or a rectangle along their heading.
    if (a.shape === "cylinder" || (a.shape === "usd" && a.radius)) return ["circle", [p.x, p.y], a.radius];
    const [sx, sy] = a.shape === "usd" ? a.footprint : a.size, c = Math.cos(p.yaw), s = Math.sin(p.yaw);
    return ["poly", [[sx / 2, sy / 2], [-sx / 2, sy / 2], [-sx / 2, -sy / 2], [sx / 2, -sy / 2]]
      .map(([x, y]) => [p.x + c * x - s * y, p.y + s * x + c * y])];
  }
  function drawWorld() {
    if (!worldLive()) return;
    ctx.save();
    for (const p of worldLayout.props || []) {
      traceShape(p.footprint);
      ctx.fillStyle = rgba(p.color, 0.35); ctx.strokeStyle = rgba(p.color, 0.9); ctx.lineWidth = 1.5;
      ctx.fill(); ctx.stroke();
    }
    ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
    const deferred = []; // drawn over the packages
    // Marked areas: where a place test wants the package set down. Under the packages.
    for (const m of worldLayout.marks || []) {
      const [x, y, yaw] = m.pose, [hx, hy] = [m.size[0] / 2, m.size[1] / 2], c = Math.cos(yaw), s = Math.sin(yaw);
      traceShape(["poly", [[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]].map(([a, b]) => [x + c * a - s * b, y + s * a + c * b])]);
      ctx.fillStyle = rgba(m.color, 0.3); ctx.strokeStyle = rgba(m.color, 1); ctx.lineWidth = 1.5;
      ctx.setLineDash([5, 3]); ctx.fill(); ctx.stroke(); ctx.setLineDash([]);
    }
    // Where the robot itself thinks the plate is, with a tick along its normal: on the box,
    // if the camera, the depth and the transforms all agree with ground truth.
    for (const r of robots.values()) {
      const seen = plateTarget(r, platesSeen(r));
      if (!seen) continue;
      const [ax, ay] = toPx(seen.x, seen.y), [bx, by] = toPx(seen.x + seen.nx * 0.25, seen.y + seen.ny * 0.25);
      deferred.push(() => {
        ctx.strokeStyle = PLATE_INK; ctx.lineWidth = 2.5;
        ctx.beginPath(); ctx.arc(ax, ay, 7, 0, 2 * Math.PI); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
      });
    }
    // Packages the magnet effector picks up (simtest/magnet.py). Where one IS comes from
    // ground truth; it turns green while the magnet holds it, and the thick dark edge is
    // the face that carries the magnet plate (the side the arm has to come at).
    const PLATE_EDGE = { "+x": [[1, 1], [1, -1]], "-x": [[-1, 1], [-1, -1]],
                         "+y": [[1, 1], [-1, 1]], "-y": [[1, -1], [-1, -1]] };
    for (const k of worldLayout.packages || []) {
      const p = worldTruth.packages && worldTruth.packages[k.id];
      if (!p) continue;
      const held = !!p.held_by, [sx, sy] = k.size, c = Math.cos(p.yaw), s = Math.sin(p.yaw);
      const at = (x, y) => [p.x + c * x - s * y, p.y + s * x + c * y];
      traceShape(["poly", [[sx / 2, sy / 2], [-sx / 2, sy / 2], [-sx / 2, -sy / 2], [sx / 2, -sy / 2]]
        .map(([x, y]) => at(x, y))]);
      ctx.fillStyle = rgba(k.color, 0.95); ctx.strokeStyle = held ? PACKAGE_HELD_INK : palette.robotInk;
      ctx.lineWidth = held ? 3 : 1.5; ctx.fill(); ctx.stroke();
      ctx.strokeStyle = PACKAGE_PLATE_INK; ctx.lineWidth = 4; ctx.beginPath();
      if (PLATE_EDGE[k.magnet_face]) {
        const [[ax, ay], [bx, by]] = PLATE_EDGE[k.magnet_face];
        const [pa, pb] = [at(ax * sx / 2, ay * sy / 2), at(bx * sx / 2, by * sy / 2)].map(([x, y]) => toPx(x, y));
        ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]);
      } else { // a plate on top: a dot in the middle
        const [cx0, cy0] = toPx(p.x, p.y); ctx.moveTo(cx0, cy0); ctx.lineTo(cx0 + 0.1, cy0);
      }
      ctx.stroke();
      const [lx, ly] = toPx(p.x, p.y);
      ctx.fillStyle = held ? PACKAGE_HELD_INK : palette.ink;
      ctx.fillText((k.label || k.id) + (held ? " (held)" : ""), lx, ly + Math.max(sx, sy) * view.scale / 2 + 13);
    }
    // The Actors layer (map-layers): off, the walkers and their routes stay hidden so the
    // People layer can be judged on its own, without the answer drawn under it.
    for (const a of layers.actors ? worldLayout.actors || [] : []) {
      // The route it walks: dotted and faint, so it never reads as a Nav2 plan.
      ctx.setLineDash([2, 5]); ctx.strokeStyle = rgba(a.color, 0.5); ctx.lineWidth = 1.5;
      ctx.beginPath();
      (a.path || []).forEach(([x, y], i) => { const [px, py] = toPx(x, y); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); });
      if (a.mode === "loop") ctx.closePath();
      ctx.stroke(); ctx.setLineDash([]);
      const pose = worldTruth.actors && worldTruth.actors[a.id];
      if (!pose) continue;
      traceShape(actorShape(a, pose));
      ctx.fillStyle = rgba(a.color, 0.9); ctx.strokeStyle = palette.robotInk; ctx.lineWidth = 1.5;
      ctx.fill(); ctx.stroke();
      const [px, py] = toPx(pose.x, pose.y), r = Math.max(5, (a.radius || 0.3) * view.scale);
      // Heading tick, dashed while it stands still at a waypoint.
      ctx.strokeStyle = rgba(a.color, 1); ctx.lineWidth = 2; ctx.setLineDash(pose.moving ? [] : [3, 3]);
      ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px + r * 2 * Math.cos(pose.yaw + view.rot), py - r * 2 * Math.sin(pose.yaw + view.rot)); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = palette.ink; ctx.fillText(a.label || a.id, px, py + r + 13);
    }
    for (const draw of deferred) draw();
    ctx.restore();
  }

  // -- drawing ----------------------------------------------------------------------

  function drawFrame() {
    requestAnimationFrame(drawFrame);
    if (!dirty || !cssW) return;
    dirty = false;
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, cssW, cssH);

    if (mapCanvas && mapInfo) {
      const { width: w, height: h, resolution: res, origin } = mapInfo;
      // the image's top-left (world x min, y max), then turned with the view about that corner
      const [dx, dy] = toPx(origin.position.x, origin.position.y + h * res);
      ctx.imageSmoothingEnabled = false; // crisp cells
      ctx.save(); ctx.translate(dx, dy); ctx.rotate(-view.rot);
      ctx.drawImage(mapCanvas, 0, 0, w * res * view.scale, h * res * view.scale);
      ctx.restore();
    }
    drawCostmaps();

    drawWorld();

    for (const r of robots.values()) { // planned routes
      if (!r.plan.length || !r.pose) continue;
      ctx.strokeStyle = r.color; ctx.globalAlpha = 0.75; ctx.lineWidth = 2; ctx.setLineDash([6, 5]);
      ctx.beginPath();
      r.plan.forEach(([x, y], i) => { const [a, b] = toPx(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
      ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    }

    ctx.font = '500 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
    for (const w of waypoints) {
      const [a, b] = toPx(w.x, w.y);
      ctx.fillStyle = "#f2b705"; ctx.strokeStyle = palette.ink; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(a, b - 9); ctx.lineTo(a + 6, b); ctx.lineTo(a, b + 9); ctx.lineTo(a - 6, b); ctx.closePath();
      ctx.fill(); ctx.stroke();
      // its arrival heading: an arrow (canvas y points down; the view's turn applies), or a ring for "any"
      ctx.strokeStyle = palette.ink; ctx.lineWidth = 1.5;
      if (w.heading === "any") { ctx.beginPath(); ctx.arc(a, b, 13, 0, 2 * Math.PI); ctx.setLineDash([2, 3]); ctx.stroke(); ctx.setLineDash([]); }
      else {
        const t = -((w.yaw || 0) + view.rot);
        ctx.beginPath(); ctx.moveTo(a + Math.cos(t) * 9, b + Math.sin(t) * 9); ctx.lineTo(a + Math.cos(t) * 19, b + Math.sin(t) * 19);
        ctx.moveTo(a + Math.cos(t) * 19, b + Math.sin(t) * 19); ctx.lineTo(a + Math.cos(t) * 19 - Math.cos(t - 0.5) * 6, b + Math.sin(t) * 19 - Math.sin(t - 0.5) * 6);
        ctx.moveTo(a + Math.cos(t) * 19, b + Math.sin(t) * 19); ctx.lineTo(a + Math.cos(t) * 19 - Math.cos(t + 0.5) * 6, b + Math.sin(t) * 19 - Math.sin(t + 0.5) * 6);
        ctx.stroke();
      }
      ctx.fillStyle = palette.ink; ctx.fillText(w.name, a, b - 14);
    }
    // The gateway pin only matters to the comms overlay; shown while it or the tool is on.
    if (gateway && (tool === "gw" || (window.sortbotsComms && window.sortbotsComms.on))) {
      const [a, b] = toPx(gateway.x, gateway.y);
      ctx.fillStyle = palette.ink; ctx.strokeStyle = palette.bg; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(a, b - 10); ctx.lineTo(a + 9, b + 7); ctx.lineTo(a - 9, b + 7); ctx.closePath(); ctx.fill(); ctx.stroke();
      ctx.strokeStyle = palette.ink; ctx.lineWidth = 1.2;
      for (const r of [14, 19]) { ctx.beginPath(); ctx.arc(a, b - 2, r, -2.2, -0.95); ctx.stroke(); }
      ctx.fillStyle = palette.ink; ctx.fillText("Gateway", a, b + 21);
    }
    // Drop pins: the point being confirmed, and every drop task until it ends, in its robot's
    // colour. A ring with a down-tick, not a diamond: nothing is stored there, unlike a waypoint.
    const dropPin = (x, y, color, label) => {
      const [a, b] = toPx(x, y);
      ctx.strokeStyle = color; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(a, b, 7, 0, 7); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(a, b - 16); ctx.lineTo(a, b - 4); ctx.moveTo(a - 4, b - 8); ctx.lineTo(a, b - 4); ctx.lineTo(a + 4, b - 8); ctx.stroke();
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(a, b, 2.5, 0, 7); ctx.fill();
      ctx.fillStyle = palette.ink; ctx.fillText(label, a, b + 19);
    };
    for (const t of tasks) {
      if (t.kind !== "drop" || !t.drop || FINISHED.includes(t.state)) continue;
      const r = robots.get(t.robot);
      dropPin(t.drop.x, t.drop.y, r ? r.color : palette.ink, `Drop · ${t.drop.cls}`);
    }
    if (dropAt) dropPin(dropAt.x, dropAt.y, (robots.get(selected) || {}).color || palette.ink, "Drop?");

    drawObstacles();
    drawMovers();

    for (const r of robots.values()) {
      if (!r.pose) continue;
      const [a, b] = toPx(r.pose.x, r.pose.y), live = online(r);
      ctx.globalAlpha = live ? 1 : 0.4;
      if (open.has(r.id)) { ctx.strokeStyle = r.color; ctx.lineWidth = selected === r.id ? 2.5 : 1.25; ctx.beginPath(); ctx.arc(a, b, 17, 0, 7); ctx.stroke(); }
      ctx.fillStyle = r.color; ctx.beginPath(); ctx.arc(a, b, 10, 0, 7); ctx.fill();
      const yaw = -(r.pose.yaw + view.rot); // canvas y points down; the view's turn
      ctx.fillStyle = palette.robotInk; ctx.beginPath();
      ctx.moveTo(a + Math.cos(yaw) * 13, b + Math.sin(yaw) * 13);
      ctx.lineTo(a + Math.cos(yaw + 2.5) * 6, b + Math.sin(yaw + 2.5) * 6);
      ctx.lineTo(a + Math.cos(yaw - 2.5) * 6, b + Math.sin(yaw - 2.5) * 6);
      ctx.fill();
      ctx.fillStyle = palette.ink; ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif';
      ctx.fillText(nameOf(r.id), a, b + 28);
      ctx.globalAlpha = 1;
    }
    drawSteer();
    drawDrag();
    drawPoseDrag();
  }

  // The send being dragged: robot -> destination, in the robot's colour, with the
  // heading it will arrive at.
  function drawDrag() {
    const r = drag && robots.get(drag.id);
    if (!r || !r.pose) return;
    const [a, b] = toPx(r.pose.x, r.pose.y), [ex, ey] = toPx(drag.wx, drag.wy);
    // A teleport keeps the robot's heading (or a pin's); a send faces the way it travels.
    // canvas y points down; a world yaw also turns with the view (the free drag is screen-space already)
    const tp = drag.tp, yaw = drag.wp ? -((drag.wp.yaw || 0) + view.rot) : tp ? -(r.pose.yaw + view.rot) : Math.atan2(ey - b, ex - a);
    ctx.strokeStyle = r.color; ctx.fillStyle = r.color; ctx.lineWidth = 2.5;
    // No path line for a teleport: it doesn't travel, it appears.
    if (!tp) { ctx.setLineDash([7, 5]); ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(ex, ey); ctx.stroke(); ctx.setLineDash([]); }
    ctx.globalAlpha = 0.25; ctx.beginPath(); ctx.arc(ex, ey, 14, 0, 7); ctx.fill(); ctx.globalAlpha = 1;
    ctx.beginPath(); ctx.arc(ex, ey, 14, 0, 7); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(ex + Math.cos(yaw) * 12, ey + Math.sin(yaw) * 12);
    ctx.lineTo(ex + Math.cos(yaw + 2.5) * 7, ey + Math.sin(yaw + 2.5) * 7);
    ctx.lineTo(ex + Math.cos(yaw - 2.5) * 7, ey + Math.sin(yaw - 2.5) * 7);
    ctx.fill();
    const verb = tp ? "Teleport" : "Send";
    const label = drag.blocked ? "Occupied: can't teleport here" : drag.wp ? `${verb} ${nameOf(r.id)} to ${drag.wp.name}` : `${verb} ${nameOf(r.id)} here`;
    if (drag.blocked) ctx.fillStyle = palette.stop || "#d63b2f";
    ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
    const tw = ctx.measureText(label).width + 12;
    ctx.fillRect(ex - tw / 2, ey - 38, tw, 18);
    ctx.fillStyle = "#fff"; ctx.fillText(label, ex, ey - 25);
  }
  requestAnimationFrame(drawFrame);

  // -- robots --------------------------------------------------------------------------

  const online = (r) => !!r.pose && performance.now() - r.linkAt < ONLINE_TTL_MS;

  // Connected but not running (2026-12-08): worker2's node was up (rosbridge, console) while its
  // stack had failed for want of a D435, and the card read "Offline · Waiting for the robot",
  // the same as a robot that's switched off. A robot whose rosbridge answers is "connected":
  // its card stays greyed, with what its console says about the stack in a warning box.
  const linked = (r) => connUp.get(HUB ? r.id : "local") === true;
  const consoleOf = new Map(); // hub: robot id -> {session} | {down: true}, from its console
  const CONSOLE_POLL_MS = 5000;
  async function pollConsoles() {
    await Promise.all(HUB.robots.map(async (hr) => {
      try {
        const res = await fetch(`/api/session?robot=${encodeURIComponent(hr.id)}`, { cache: "no-store" });
        consoleOf.set(hr.id, res.ok ? { session: await res.json() } : { down: true });
      } catch (e) { consoleOf.set(hr.id, { down: true }); }
    }));
    renderFleet();
    setTimeout(pollConsoles, CONSOLE_POLL_MS);
  }
  // [headline, warning box] for a connected robot with no pose. Off the hub there is one robot
  // and the header's own /api/session poll is its console.
  function standbyOf(r) {
    const c = HUB ? consoleOf.get(r.id) : (session ? { session } : null);
    if (!c) return ["Connected", "Checking its console…"];
    if (c.down) return ["Console not answering", "Its rosbridge is up but its console doesn't answer, so the hub can't start or read its runs."];
    const s = c.session, name = s.scenario ? ` (${s.scenario})` : "";
    if (s.state === "failed" || s.state === "exited")
      return [`Robot stack ${s.state === "failed" ? "failed" : "stopped"}${name}`, s.reason || s.error || "The run ended; its log is in the Session panel."];
    if (s.state === "starting") return [`Robot stack starting${name}`, `${s.phase_label || "Starting"}. It comes online once SLAM publishes a pose.`];
    if (s.state === "running") return ["Waiting for a pose", `The stack${name} is up but hasn't published a pose yet: SLAM may still be starting, or it's lost.`];
    if (s.state === "stopping") return ["Robot stack stopping", "Shutting its run down."];
    return ["No robot stack running", "The robot is connected. Start a run for it from the Session panel."];
  }

  function addRobot(id) {
    if (robots.has(id)) return;
    const r = {
      id, color: COLORS[robots.size % COLORS.length], pose: null, linkAt: -Infinity, plan: [],
      explore: null, exploreAt: -Infinity, task: null, taskAt: -Infinity, queueDepth: 0,
      nav: null, seenStamp: {}, odom: null, odomAt: -Infinity,
      obstacles: null, obstaclesAt: -Infinity, obstaclesMap: [], movers: [], costmaps: {}, costmapSubs: {}, subs: [], plates: null, platesAt: -Infinity, pick: null, boxes: null, boxesAt: -Infinity, head: null, headAt: -Infinity, arm: null, armAt: -Infinity, mode: null,
    };
    robots.set(id, r);
    // Kept so removeRobot can drop them when a run leaves this robot out.
    const sub = (...a) => { const t = topic(...a); r.subs.push(t); return t; };

    // Always subscribed, not just while a card is open: moving obstacles go on the
    // fleet map. A few KB at 5 Hz per robot.
    sub(`/${id}/obstacle_tracks`, "std_msgs/String", { throttle_rate: 200, queue_length: 1 }).subscribe((msg) => {
      let p;
      try { p = JSON.parse(msg.data); } catch (e) { return; }
      onObstacles(r, p);
    });
    // The segmented movers for the map's People layer; quiet unless dynamic_seg is on and
    // something is in view.
    sub(`/${id}/movers`, "std_msgs/String", { queue_length: 1 }).subscribe((msg) => {
      let p;
      try { p = JSON.parse(msg.data); } catch (e) { return; }
      onMovers(r, p);
    });
    syncCostmapSub(r);

    // What the plate detector sees and what the pick is aiming at, for the camera tile.
    sub(`/${id}/packages`, "std_msgs/String", { throttle_rate: 200, queue_length: 1 }).subscribe((msg) => {
      try { r.plates = JSON.parse(msg.data); } catch (e) { return; }
      r.platesAt = performance.now(); dirty = true;
      drawCamObstacles(id);
    });
    sub(`/${id}/boxes`, "std_msgs/String", { throttle_rate: 200, queue_length: 1 }).subscribe((msg) => {
      try { r.boxes = JSON.parse(msg.data); } catch (e) { return; }
      r.boxesAt = performance.now();
      drawCamObstacles(id);
    });
    // The real head (nodes/arm_driver.py): where it is, in the sim's radians, so the sliders
    // under the camera tile show and track it as they do the sim's (syncHeads).
    sub(`/${id}/head_state`, "std_msgs/String", { throttle_rate: 200, queue_length: 1 }).subscribe((msg) => {
      let h;
      try { h = JSON.parse(msg.data); } catch (e) { return; }
      const was = r.head && r.head.state;
      // A report without a pose (arm_driver couldn't read one this time) keeps the last pose:
      // blanking it hid the sliders and the head pad every other second (2026-11-16).
      if (typeof h.pan !== "number" && r.head && typeof r.head.pan === "number") { h.pan = r.head.pan; h.tilt = r.head.tilt; }
      else if (typeof h.pan === "number") r.headAt = performance.now();
      const wasBoard = r.head && r.head.board;
      r.head = h; r.headMsgAt = performance.now();
      if ((h.state === "busy" || h.state === "error") && h.state !== was) toast(`${nameOf(id)}: head ${h.state}. ${h.message || ""}`);
      noteBoard(id, "arm/head board", wasBoard, h);
      syncHeads();
    });
    // The real arm and magnet (arm_driver's arm_state): shows the arm pad, reports refusals.
    sub(`/${id}/arm_state`, "std_msgs/String", { throttle_rate: 200, queue_length: 1 }).subscribe((msg) => {
      let a;
      try { a = JSON.parse(msg.data); } catch (e) { return; }
      const was = r.arm && r.arm.state, wasMag = r.arm && r.arm.magnet && r.arm.magnet.state;
      r.arm = a; r.armAt = performance.now();
      if ((a.state === "busy" || a.state === "error") && a.state !== was) toast(`${nameOf(id)}: arm ${a.state}. ${a.message || ""}`);
      if (a.magnet && a.magnet.state === "error" && wasMag !== "error") toast(`${nameOf(id)}: ${a.magnet.message}`);
      if (a.note) toast(`${nameOf(id)}: ${a.note}`);
      syncArmPads();
    });
    // Nav / manipulation (arm_driver): every page follows the robot's mode, so the pad in front
    // is the one that mode is for. Head is a manipulation pad, so manip leaves it in front.
    sub(`/${id}/robot_mode`, "std_msgs/String", { queue_length: 1 }).subscribe((msg) => {
      let m;
      try { m = JSON.parse(msg.data); } catch (e) { return; }
      const was = r.mode && r.mode.mode, wasNote = r.mode && r.mode.note;
      r.mode = m; r.modeAt = performance.now();
      if (m.mode !== was) renderFleet();
      if (m.note && m.note !== wasNote) toast(`${nameOf(id)}: ${m.note}`);
      const c = cams.get(id);
      if (c && m.mode !== was) { c.padMode = m.mode === "manip" ? "arm" : "drive"; applyPadMode(c); }
      if (c) syncHeadLock(c, r);
      if (m.mode !== was) drawCamObstacles(id);   // clear or restore the boxes now, not on the next obstacle message
      if (c) syncPickLine(c);
    });
    // Localized in the saved map or not (task_manager's loc_status, nodes/loc_status.py): the
    // card's coloured chip. Repeated every 2 s, so silence means no verdict.
    sub(`/${id}/loc_status`, "std_msgs/String", { queue_length: 1 }).subscribe((msg) => {
      let l;
      try { l = JSON.parse(msg.data); } catch (e) { return; }
      const was = r.loc && r.loc.state;
      r.loc = l; r.locAt = performance.now();
      if (was && was !== l.state && l.state === "localized" && was === "not_localized") toast(`${nameOf(id)}: localized in the map`);
      renderFleet();
    });
    sub(`/${id}/pick_status`, "std_msgs/String", { queue_length: 1 }).subscribe((msg) => {
      const was = cargoText(r.pick);
      try { r.pick = JSON.parse(msg.data); } catch (e) { /* keep the last one */ }
      r.pickAt = performance.now();
      renderFleet();   // cheap when nothing on the card changed (renderFleet's signature)
      const c = cams.get(id);
      if (c) { syncPickLine(c); syncSample(c, r.pick); }
    });
    // The real base (nodes/base_driver.py): say why the pad doesn't move it. Without this
    // a held arrow on a board the Robot view holds, or one unplugged, did nothing silently.
    sub(`/${id}/base_status`, "std_msgs/String", { queue_length: 1 }).subscribe((msg) => {
      let b;
      try { b = JSON.parse(msg.data); } catch (e) { return; }
      const was = r.base && r.base.state, wasBoard = r.base && r.base.board;
      const levelsWere = JSON.stringify(r.base && r.base.speed_levels);
      r.base = b; r.baseAt = performance.now();
      if (JSON.stringify(b.speed_levels) !== levelsWere) {   // this robot's own L1-L3 arrived
        const pad = cams.get(id) && cams.get(id).el.querySelector(".drive");
        if (pad && pad.showLevel) pad.showLevel();
      }
      if ((b.state === "busy" || b.state === "error") && b.state !== was) toast(`${nameOf(id)}: base ${b.state}. ${b.message || ""}`);
      noteBoard(id, "wheel board", wasBoard, b);
      const wc = cams.get(id);
      if (wc && wc.wheelsSync) wc.wheelsSync(b);
    });

    // Only the twist is used (speed / turn rate on the card); the pose comes from /tf.
    // Throttled: the card shows it to two decimals, 4 Hz is plenty.
    sub(`/${id}/odom`, "nav_msgs/Odometry", { throttle_rate: 250, queue_length: 1 }).subscribe((msg) => {
      r.odom = msg.twist.twist; r.odomAt = performance.now();
    });

    sub(`/${id}/plan`, "nav_msgs/Path").subscribe((msg) => {
      r.plan = (msg.poses || []).map((p) => [p.pose.position.x, p.pose.position.y]);
      dirty = true;
      if (view3d) syncCloudRobots();
    });
    sub(`/${id}/explore_status`, "std_msgs/String").subscribe((msg) => {
      try { r.explore = JSON.parse(msg.data); } catch (e) { return; }
      r.exploreAt = performance.now();
    });
    sub(`/${id}/task_status`, "std_msgs/String").subscribe((msg) => {
      let s;
      try { s = JSON.parse(msg.data); } catch (e) { return; }
      r.task = s; r.taskAt = performance.now(); r.queueDepth = s.queue_depth || 0;
      noteStatus(id, s);
      if (view3d) syncCloudRobots();   // a finished task takes its path line away
    });
    // Progress of a goal we sent: from each action's GoalStatusArray (roslib drops
    // rosbridge's action_result), same trick as app.js.
    for (const action of ["navigate_to_pose", "follow_waypoints"]) {
      sub(`/${id}/${action}/_action/status`, "action_msgs/msg/GoalStatusArray").subscribe((msg) => {
        const stamp = (g) => g.goal_info.stamp.sec + g.goal_info.stamp.nanosec * 1e-9;
        const newest = (msg.status_list || []).reduce((a, g) => (!a || stamp(g) > stamp(a) ? g : a), null);
        if (!newest) return;
        // Remember the newest goal seen per action so a goal we send later can tell its
        // own status apart from an earlier, already-finished goal still in the list.
        if (!(r.seenStamp[action] >= stamp(newest))) r.seenStamp[action] = stamp(newest);
        if (!r.nav || !r.nav.action.endsWith(`/${action}`)) return;
        if (stamp(newest) <= r.nav.afterStamp) return; // an earlier goal's status
        r.nav.state = GOAL_STATES[newest.status] || "navigating";
        if (newest.status >= 4) { r.nav.done = true; r.nav.at = performance.now(); }
        renderFleet();
      });
    }
    renderFleet();
  }

  // A run with fewer robots than the last one: its extra robots are gone, not
  // offline. Left listed, they read as dead robots and held the boot bar at
  // "Waiting for the robots (2 of 4)" for the whole run (2026-10-25).
  function removeRobot(id) {
    const r = robots.get(id);
    if (!r) return;
    if (open.has(id)) closeRobot(id);
    for (const t of r.subs) t.unsubscribe();
    for (const t of Object.values(r.costmapSubs)) t.unsubscribe();
    robots.delete(id);
    dirty = true;
    renderFleet();
  }

  function statusOf(r) {
    if (!online(r)) {
      if (linked(r)) return { tag: "connected", detail: standbyOf(r)[0] };
      return { tag: "offline", detail: r.pose ? "Not responding" : "Waiting for the robot" };
    }
    // The fleet's verdict, not ours: its TF is fine but its radio has gone quiet, so
    // the other robots treat it as gone (its tasks lease out to them).
    const fr = fleetOf(r);
    if (fr && fr.alive === false) return { tag: "silent", detail: "Not heard on the fleet radio" };
    const now = performance.now();
    // DONE / FAILED are one-message transients task_manager publishes just before IDLE.
    const busy = r.task && r.task.state && !FINISHED.includes(r.task.state) && r.task.state !== "IDLE";
    // task_manager repeats a running task's status every 2 s (STATUS_HEARTBEAT_S); an older one
    // without the heartbeat sends it only on change, which is what made a long leg read "Idle".
    if (busy && now - r.taskAt < EXPLORE_TTL_MS * 4) {
      const goal = r.task.task && r.task.task.goto;
      return { tag: "on a task", detail: r.task.state === "NAV_TO_GOAL" && goal ? `Going to ${goal}` : TASK_PHASE[r.task.state] || r.task.state };
    }
    if (r.nav && !r.nav.done) return { tag: "navigating", detail: `Going to ${r.nav.label}` };
    if (r.explore && r.explore.state === "exploring" && now - r.exploreAt < EXPLORE_TTL_MS) return { tag: "exploring", detail: "Exploring" };
    return { tag: "idle", detail: r.nav && r.nav.state === "failed" ? "Last goal failed" : "Idle" };
  }

  const isFree = (r) => online(r) && statusOf(r).tag === "idle" && !r.queueDepth;

  // -- tasks ---------------------------------------------------------------------------
  // task_manager keeps one queue per robot. Each /<id>/task_status carries the CURRENT
  // task ({task_id, state, task}) and the waiting ones in run order ({queue: [...]}),
  // published on every state change and every queue change. The list here is: tasks
  // this page dispatched (optimistic, QUEUED until a status mentions them) merged with
  // whatever the statuses report, so tasks queued from elsewhere still show up.
  // Any unfinished task can be cancelled (/<id>/cancel_task, by id).

  const TASK_PHASE = {
    NAV_TO_PICKUP: "Heading to pick-up", AWAIT_PICK: "Waiting for the fleet to confirm the pick", PICKING: "Picking up", NAV_TO_DROPOFF: "Heading to drop-off",
    PLACING: "Placing", NAV_TO_GOAL: "Moving", DONE: "Done", FAILED: "Failed", CANCELLED: "Cancelled",
  };
  // DONE / FAILED / CANCELLED are one-message transients task_manager publishes just before IDLE.
  const FINISHED = ["DONE", "FAILED", "CANCELLED"];
  // A status published before our dispatch landed can't list the new task yet, so a
  // task only counts as "gone from the queue" once it is older than this.
  const QUEUE_GRACE_MS = 3000;

  function upsertTask(robotId, summary, state) {
    let t = tasks.find((x) => x.id === summary.task_id);
    if (!t) { t = { id: summary.task_id, kind: summary.kind || "pickup", robot: robotId, state, at: Date.now() }; tasks.push(t); }
    if (summary.kind) Object.assign(t, { kind: summary.kind, goto: summary.goto, pickup: summary.pickup, dropoff: summary.dropoff, drop: summary.drop });
    if (summary.marker !== undefined) t.marker = summary.marker;
    if (t.state !== state) t.at = Date.now();
    t.robot = robotId; t.state = state;
    return t;
  }

  function noteStatus(robotId, s) {
    if (s.rejected) {
      const t = tasks.find((x) => x.id === s.rejected.task_id);
      if (t) { t.state = "FAILED"; t.reason = s.rejected.reason; t.at = Date.now(); }
      toast(`${nameOf(robotId)} rejected a task: ${s.rejected.reason}`);
    }
    if (s.task_id) {
      const t = upsertTask(robotId, s.task || { task_id: s.task_id }, s.state);
      // which part of a package task runs (task_manager `step`), and a failure's couple of words
      // (`brief`, the row's second line) with the whole `reason` as its tooltip
      t.step = s.step || null;
      if (s.state === "FAILED" && (s.brief || s.reason)) Object.assign(t, { reasonShort: s.brief || "failed", reason: s.reason || s.brief });
    }
    if (Array.isArray(s.queue)) { // an older task_manager sends no queue; trust nothing then
      const waiting = new Set(s.queue.map((q) => q.task_id));
      for (const q of s.queue) upsertTask(robotId, q, "QUEUED");
      for (const t of tasks) {
        if (t.robot !== robotId || t.state !== "QUEUED" || waiting.has(t.id) || t.id === s.task_id) continue;
        if (Date.now() - t.at > QUEUE_GRACE_MS) { t.state = "CANCELLED"; t.at = Date.now(); }
      }
    }
    trimTasks(); renderTasks(); renderFleet(); demoTick();
  }
  function trimTasks() {
    const finished = tasks.filter((t) => FINISHED.includes(t.state)).sort((a, b) => b.at - a.at);
    for (const t of finished.slice(8)) tasks.splice(tasks.indexOf(t), 1);
  }

  const TASK_LABEL = (t) => ({
    BIDDING: ["bidding", "bid"], CLAIMED: ["assigned", ""], QUEUED: ["waiting", ""], NAV_TO_PICKUP: ["en route", "active"], AWAIT_PICK: ["confirming pick", "active"], PICKING: ["picking up", "active"],
    NAV_TO_DROPOFF: ["en route", "active"], PLACING: ["placing", "active"], NAV_TO_GOAL: ["en route", "active"],
    DONE: ["done", "done"], FAILED: ["failed", "failed"], CANCELLED: ["cancelled", ""],
  }[t.state] || [t.state.toLowerCase(), "active"]);
  const taskTitle = (t) => (t.kind === "goto" && t.goto ? `Go to ${esc(t.goto)}`
    : t.kind === "drop" && t.drop ? `Drop on ${esc(t.drop.cls)} (${(+t.drop.x).toFixed(1)}, ${(+t.drop.y).toFixed(1)}${t.drop.height != null ? `, ${(+t.drop.height).toFixed(2)} m up` : ""})${t.park ? ` from ${esc(t.park.name)}` : ""}`
    : t.pickup ? `${esc(t.pickup)} to ${esc(t.dropoff)}${t.marker != null ? ` · box ${esc(t.marker)}` : ""}`
    : t.carrying && t.dropoff ? `Basket to ${esc(typeof t.dropoff === "string" ? t.dropoff : t.dropoff.name)}${t.marker != null ? ` · box ${esc(t.marker)}` : ""}`
    : `Task ${esc(t.id)}`);
  const TASK_STEP = { survey: "surveying", pick: "picking", nav_mode: "to nav mode", place: "unloading" };

  function renderTasks() {
    const rank = (t) => (FINISHED.includes(t.state) ? 2 : ["QUEUED", "BIDDING", "CLAIMED"].includes(t.state) ? 1 : 0);
    // Waiting tasks keep dispatch order (that IS the run order, per robot); `at` is
    // only the tie-break between robots.
    const list = [...tasks].sort((a, b) => rank(a) - rank(b) || (rank(a) === 1 ? 0 : a.at - b.at));
    $("#tasks").innerHTML = list.length ? list.map((t) => {
      const [label, cls] = TASK_LABEL(t), r = robots.get(t.robot), done = rank(t) === 2;
      return `<div class="tk ${done ? "finished" : ""}"><span class="t1">${taskTitle(t)}</span><span class="st ${cls}">${label}</span>
        ${done || t.pending ? "" : `<button class="x" data-cancel="${esc(t.id)}" title="Cancel this task" aria-label="Cancel task ${esc(t.id)}">&times;</button>`}
        <span class="t2"${t.reason ? ` title="${esc(t.reason)}"` : ""}>${t.reason ? esc(t.reasonShort || "rejected: unknown waypoint") : esc(t.pending ? "sent to the fleet" : t.id) + (t.loaded && !done ? " · loaded" : "") + (t.step && !done && TASK_STEP[t.step] ? ` · ${TASK_STEP[t.step]}` : "")}</span><span class="who">${r ? `<i style="--c:${r.color}"></i>${esc(nameOf(r.id))}` : t.fleet ? "Fleet" : ""}</span></div>`;
    }).join("") : `<div class="none">No tasks yet. Queue some below.</div>`;
    const active = tasks.filter((t) => rank(t) === 0).length, waiting = tasks.filter((t) => rank(t) === 1).length;
    $("#tk-count").textContent = tasks.length ? `${active} running, ${waiting} waiting` : "";
  }

  function cancelTask(id) {
    const t = tasks.find((x) => x.id === id);
    if (!t) return;
    if (id.startsWith(FLEET_PREFIX)) {
      // The fleet's task: withdraw it fleet-wide at the gateway. Cancelling it on the
      // robot alone would also work (fleet_tasks.py withdraws a hand-cancelled task),
      // but an unclaimed one has no robot to cancel it on.
      publishString("/fleet/task_cancel", JSON.stringify({ task_id: Number(id.slice(FLEET_PREFIX.length)) }));
      if (["BIDDING", "CLAIMED"].includes(t.state)) { t.state = "CANCELLED"; t.at = Date.now(); }
      return renderTasks();
    }
    publishString(`/${t.robot}/cancel_task`, id);
    // A waiting task is simply dropped, and nothing reports on it again. A running one
    // ends with a CANCELLED status, so leave its row to that.
    if (t.state === "QUEUED") { t.state = "CANCELLED"; t.at = Date.now(); }
    renderTasks();
  }

  // -- fleet auction board ----------------------------------------------------------------------
  // nodes/fleet_tasks.py --gateway publishes /fleet/task_board (latched, 1 Hz): every
  // robot the fleet hears (alive by the SAME silence rule the robots apply to each
  // other, battery, owned tasks), every auctioned task with its owner, and latched
  // alarms. It is the fleet's own state, so this page never disagrees with the robots
  // about who is gone. A task the fleet won is `fleet-<id>` on the robot's
  // task_status, so its row is one row whichever source spoke last.
  // No board (the real robot has no gateway, or task_manager:=false) = everything
  // below is inert and the page behaves exactly as it did before the auction.

  const FLEET_PREFIX = "fleet-";
  const BOARD_STALE_MS = 5000; // 1 Hz board; this much silence means the gateway is gone
  const LOW_BATTERY_PCT = 20;  // configs/fleet_tasks.yaml battery_reserve_pct: below it, no bids
  const PENDING_MS = 10000;    // a request the gateway never announced (unknown waypoint) gives up
  let board = null, boardAt = -Infinity, boardSeen = false;
  const seenAlarms = new Set();
  const fleetUp = () => !!board && performance.now() - boardAt < BOARD_STALE_MS;
  const fleetOf = (r) => (fleetUp() ? (board.robots || []).find((b) => b.id === r.id) || null : null);

  function onBoard(msg) {
    let b;
    try { b = JSON.parse(msg.data); } catch (e) { return; }
    if (!b || !Array.isArray(b.robots) || !Array.isArray(b.tasks)) return;
    board = b; boardAt = performance.now();
    for (const fr of b.robots) if (/^robot_\d+$/.test(fr.id || "")) addRobot(fr.id);
    for (const bt of b.tasks) mergeBoardTask(bt);
    // Toast only alarms raised while this page is open: on the first board, every
    // already-latched one is simply shown in the chip.
    for (const a of b.alarms || []) {
      if (seenAlarms.has(a.id)) continue;
      seenAlarms.add(a.id);
      if (boardSeen && a.active) toast(`Alarm: ${a.text || a.kind}`);
    }
    boardSeen = true;
    trimTasks(); renderTasks(); renderFleet(); renderAlarms();
  }
  topic("/fleet/task_board", "std_msgs/String").subscribe(onBoard);

  function mergeBoardTask(bt) {
    const id = FLEET_PREFIX + bt.task_id;
    let t = tasks.find((x) => x.id === id);
    if (!t) {
      // Ours, still waiting for its id? The gateway names it; match on the route.
      t = tasks.find((x) => x.pending && x.pickup === bt.pickup && x.dropoff === bt.dropoff);
      if (t) { t.id = id; delete t.pending; }
    }
    const owner = bt.owner && bt.owner !== "gateway" ? bt.owner : null;
    if (!t) {
      if (["done", "cancelled"].includes(bt.state)) return; // history from before this page opened
      t = { id, kind: "pickup", pickup: bt.pickup, dropoff: bt.dropoff, robot: owner, state: "BIDDING", at: Date.now() };
      tasks.push(t);
    }
    t.fleet = true; t.loaded = !!bt.committed;
    const set = (st) => { if (t.state !== st) { t.state = st; t.at = Date.now(); } };
    // The robot's own task_status is the finer source once it has the task (QUEUED,
    // NAV_TO_PICKUP, ...); the board only fills in what no robot reports: the auction
    // itself, a new owner after a re-auction, and how it ended.
    if (bt.state === "open" || bt.state === "bidding") {
      if (!FINISHED.includes(t.state)) { set("BIDDING"); t.robot = null; }
    } else if (bt.state === "claimed" && owner) {
      if (t.state === "BIDDING" || t.robot !== owner) set("CLAIMED");
      t.robot = owner;
    } else if (bt.state === "done" || bt.state === "cancelled") {
      if (!FINISHED.includes(t.state)) set(bt.state.toUpperCase());
    }
  }

  // "Any robot" with the fleet up: the gateway announces it, the robots bid, and the
  // winner's task_manager gets it as fleet-<id>. The row waits as "sent to the fleet"
  // until the board names it.
  function requestFleet(pickup, dropoff) {
    publishString("/fleet/task_request", JSON.stringify({ pickup, dropoff }));
    tasks.push({ id: `pending-${Math.random().toString(16).slice(2, 10)}`, kind: "pickup", pickup, dropoff,
      robot: null, state: "BIDDING", fleet: true, pending: true, at: Date.now() });
  }
  function expirePending() {
    let changed = false;
    for (const t of tasks) {
      if (!t.pending || t.state !== "BIDDING" || Date.now() - t.at < PENDING_MS) continue;
      Object.assign(t, { state: "FAILED", at: Date.now(), reasonShort: "the fleet didn't take it",
        reason: "The fleet gateway never announced this task: an unknown waypoint, or the gateway is down" });
      changed = true;
    }
    if (changed) renderTasks();
  }

  // -- alarms --
  const ALARM_KIND = { robot_silent: "Robot silent", owner_missing: "Owner missing", lease_expired: "Lease expired", task_stalled: "Task stalled" };
  let lastAlarmSig = "";
  function renderAlarms() {
    const alarms = fleetUp() ? board.alarms || [] : [];
    // A gateway that WAS publishing and stopped is itself the alarm: its own alarms can
    // no longer arrive. Only while a session runs; between runs silence is expected.
    const gwSilent = boardSeen && !fleetUp() && sessionActive();
    const active = alarms.filter((a) => a.active).length;
    const sig = JSON.stringify([alarms.map((a) => [a.id, a.active, a.acked]), gwSilent]);
    if (sig === lastAlarmSig) return;
    lastAlarmSig = sig;
    const chip = $("#alarms");
    chip.hidden = !alarms.length && !gwSilent;
    chip.classList.toggle("on", !!active || gwSilent);
    $("#alarms-label").textContent = gwSilent && !alarms.length ? "Fleet gateway silent"
      : active ? `${active} alarm${active > 1 ? "s" : ""}` : `${alarms.length} to acknowledge`;
    if (chip.hidden) $("#alarm-pop").hidden = true;
    const t0 = board ? board.t : 0;
    // Active first, newest first within each: the operator reads the top row.
    const list = [...alarms].sort((a, b) => (b.active - a.active) || (b.t - a.t));
    $("#alarm-list").innerHTML = (gwSilent ? `<li class="al on"><b>Fleet gateway silent</b><span>No task board for over ${BOARD_STALE_MS / 1000} s. Alarms can't reach this page until it's back.</span></li>` : "") +
      list.map((a) => `<li class="al ${a.active ? "on" : ""}" data-alarm="${esc(a.id)}"><b>${esc(ALARM_KIND[a.kind] || a.kind)}</b>
        <span>${esc(a.text || "")}</span><span class="age">${Math.round(Math.max(0, t0 - a.t))} s ago${a.active ? "" : " · cleared"}</span>
        <button class="btn small" data-ack="${esc(a.id)}" title="Acknowledge. The alarm leaves once its condition has also cleared">Acknowledge</button></li>`).join("");
  }
  $("#alarms").addEventListener("click", () => { $("#alarm-pop").hidden = !$("#alarm-pop").hidden; });
  // The display buttons' popover, below 1600 px (operator.html). It stays open through a
  // click on one of them, so hiding both side bars is one trip.
  const setViewOpts = (open) => {
    $("#view-opts").classList.toggle("open", open);
    $("#view-more").setAttribute("aria-expanded", String(open));
  };
  $("#view-more").addEventListener("click", () => setViewOpts(!$("#view-opts").classList.contains("open")));
  document.addEventListener("click", (e) => { if (!e.target.closest("#view-box")) setViewOpts(false); });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") setViewOpts(false); });
  $("#alarm-pop").addEventListener("click", (e) => {
    const id = e.target.dataset.ack;
    if (id !== undefined) publishString("/fleet/alarm_ack", JSON.stringify({ id: Number(id) }));
  });
  addEventListener("pointerdown", (e) => {
    if (!$("#alarm-pop").hidden && !e.target.closest("#alarm-pop, #alarms")) $("#alarm-pop").hidden = true;
  });

  // -- fleet list ---------------------------------------------------------------------------

  let lastFleetSig = "";
  const ODOM_TTL_MS = 2000; // a stale twist reads as "—", not as the last speed forever

  // What this robot is doing, coloured by kind of activity: drives the status pill
  // (cls) and the line under the name (title / sub, already HTML-escaped).
  function tileOf(r) {
    const st = statusOf(r), s = r.task;
    const waiting = r.queueDepth ? ` · ${r.queueDepth} waiting` : "";
    if (st.tag === "offline") return { cls: "off", title: "Offline", sub: st.detail };
    if (st.tag === "connected") return { cls: "off", title: "Connected", sub: st.detail };
    if (st.tag === "silent") return { cls: "failed", title: "Silent", sub: st.detail };
    if (st.tag === "on a task") {
      const t = s.task ? { id: s.task_id, ...s.task } : tasks.find((x) => x.id === s.task_id) || { id: s.task_id };
      const cls = ["AWAIT_PICK", "PICKING", "PLACING"].includes(s.state) ? "working" : "moving";
      // A move's phase is just "Moving", which the pill already says.
      if (t.kind === "goto" && t.goto) return { cls, title: `Going to ${esc(t.goto)}`, sub: waiting.slice(3) };
      return { cls, title: taskTitle(t), sub: (TASK_PHASE[s.state] || s.state) + waiting };
    }
    if (st.tag === "navigating") return { cls: "moving", title: `Going to ${esc(r.nav.label)}`, sub: "Direct goal" + waiting };
    if (st.tag === "exploring") return { cls: "exploring", title: "Exploring", sub: "Mapping new ground" + waiting };
    if (r.nav && r.nav.state === "failed") return { cls: "failed", title: "Last goal failed", sub: `Was going to ${esc(r.nav.label)}` + waiting };
    return { cls: "idle", title: "No task", sub: (r.queueDepth ? `${r.queueDepth} waiting` : "Ready for work") };
  }

  // The card's flags (2026-12-07): what exactly the robot is doing, beyond the pill. Localized
  // (loc_status), nav or manip (robot_mode), and the task's current step in words, from the
  // finest live source: the arm's pick phase while it picks or places, else task_manager's step.
  const LOC_TTL_MS = 6000, MODE_TTL_MS = 15000, PICK_TTL_MS = 15000;
  const LOC_FLAG = {
    localized: ["ok", "Localized"], drifting: ["warn", "Localized"], not_localized: ["bad", "Not localized"], mapping: ["", "Mapping"],
  };
  const PICK_DOING = {
    STARTING: "starting the arm", SEARCHING: "looking for the package", LOOKING: "looking for the package",
    LOCKED: "locked on", PLANNED: "planning the reach", MOVING: "reaching", HOVERING: "lining up over it",
    DESCENDING: "lowering onto it", PRESSING: "pressing the magnet on", LIFTING: "lifting it", HOLDING: "holding it", HELD: "holding it",
    FREE: "letting go", PLACED: "placed", PICKED: "picked up", FAILED: "pick failed", ABORTED: "pick aborted",
  };
  const PLACE_DOING = {
    STARTING: "starting the arm", SEARCHING: "looking for a free spot", LOOKING: "looking for a free spot", PLANNED: "planning the reach",
    MOVING: "reaching over the table", HOVERING: "lining up", DESCENDING: "lowering onto the table", PRESSING: "touching down",
    FREE: "letting go", LIFTING: "lifting away", PLACED: "placed",
  };
  function doingOf(r, st) {
    const s = r.task, now = performance.now();
    if (st.tag !== "on a task" || !s) return "";
    const p = r.pick && now - (r.pickAt || 0) < PICK_TTL_MS ? r.pick : null;
    const armStep = s.step === "pick" || s.step === "place" || s.state === "PICKING" || s.state === "PLACING";
    if (armStep && p && p.phase) {
      const placing = s.step === "place" || s.state === "PLACING";
      let w = (placing ? PLACE_DOING : PICK_DOING)[p.phase];
      if (p.phase === "LOCKED") {
        const b = (Array.isArray(p.boxes) ? p.boxes : []).find((x) => x.state === "next" || x.state === "picking");
        w = b ? `locked on box ${b.id}` : "locked on the package";
      }
      if (w) return w;
    }
    if (s.step === "survey") return "surveying the zone";
    if (s.step === "nav_mode") return "switching to nav mode";
    if (/^NAV_TO/.test(s.state)) {
      const tw = r.odom && now - r.odomAt < ODOM_TTL_MS ? r.odom : null;
      const still = tw && Math.hypot(tw.linear.x, tw.linear.y) < 0.02 && Math.abs(tw.angular.z) < 0.05;
      return still ? "navigating · stopped" : "navigating";
    }
    return s.step && TASK_STEP[s.step] ? TASK_STEP[s.step] : "";
  }
  function flagsOf(r, st) {
    if (!online(r)) return [];
    const now = performance.now(), out = [];
    if (r.loc && now - r.locAt < LOC_TTL_MS && LOC_FLAG[r.loc.state]) {
      const [tone, label] = LOC_FLAG[r.loc.state], l = r.loc;
      const tip = l.state === "localized" || l.state === "drifting"
        ? `${l.set ? `Pose set by hand ${Math.round(l.ago_s || 0)} s ago, no map match since` : `Last matched the saved map ${Math.round(l.ago_s || 0)} s ago`}${l.since_m != null ? `, ${l.since_m.toFixed(1)} m of dead reckoning since` : ""}`
        : l.state === "not_localized" ? "RTAB-Map hasn't matched the saved map yet: drive it past somewhere it mapped" : "Building a new map, not localizing in a saved one";
      out.push({ tone, text: (l.state === "drifting" ? `${label} ${l.since_m.toFixed(1)} m ago` : label) + (l.set ? " (set)" : ""), tip });
    }
    if (r.mode && r.mode.mode && now - (r.modeAt || 0) < MODE_TTL_MS) {
      out.push({ tone: "info", text: r.mode.mode === "manip" ? "Manip mode" : "Nav mode", tip: r.mode.mode === "manip" ? "Manipulation mode: the arm is in charge, mapping paused" : "Navigation mode: the base drives, mapping runs" });
    }
    if (r.task && r.task.waiting === "localize" && now - (r.taskAt || 0) < LOC_TTL_MS) {
      out.push({ tone: "warn", text: "Task waits to localize", tip: "The queue starts once RTAB-Map matches the saved map: turn the robot toward somewhere it mapped (the tables)" });
    }
    const d = doingOf(r, st);
    if (d) out.push({ tone: "doing", text: d, tip: r.pick && r.pick.note ? r.pick.note : "" });
    return out;
  }

  // Live numbers, patched in place every tick (see renderFleet for why not rebuilt).
  function factsOf(r) {
    const now = performance.now(), st = statusOf(r);
    const tw = r.odom && now - r.odomAt < ODOM_TTL_MS ? r.odom : null;
    // Nav2 replans from the robot's pose, so the plan's length IS the distance left;
    // once the goal is done the last plan lingers, hence the status gate.
    let togo = "—";
    if (r.plan.length > 1 && ["on a task", "navigating", "exploring"].includes(st.tag)) {
      let d = 0;
      for (let i = 1; i < r.plan.length; i++) d += Math.hypot(r.plan[i][0] - r.plan[i - 1][0], r.plan[i][1] - r.plan[i - 1][1]);
      togo = `${d.toFixed(1)} m`;
    }
    const ob = r.obstacles && now - r.obstaclesAt < OBSTACLE_TTL_MS ? r.obstacles : null;
    const nearest = ob && ob.obstacles && ob.obstacles.length ? ` · nearest ${ob.obstacles[0].range_m.toFixed(1)} m` : "";
    return {
      obst: !ob ? "—" : !ob.count ? "None in view" : `${ob.count}${ob.moving ? `, ${ob.moving} moving` : ""}${nearest}`,
      pos: r.pose ? `${r.pose.x.toFixed(2)}, ${r.pose.y.toFixed(2)} m` : "—",
      heading: r.pose ? `${Math.round(((r.pose.yaw * 180) / Math.PI + 360) % 360)}°` : "—",
      speed: tw ? `${Math.hypot(tw.linear.x, tw.linear.y).toFixed(2)} m/s` : "—",
      turn: tw ? `${Math.round((tw.angular.z * 180) / Math.PI)}°/s` : "—",
      togo,
      batt: battOf(r) == null ? "—" : `${battOf(r).toFixed(0)}%`,
      hw: hardwareOf(r),
    };
  }
  const FACTS = [["pos", "Position"], ["heading", "Heading"], ["speed", "Speed"], ["turn", "Turn rate"], ["togo", "To go"], ["obst", "Obstacles"], ["batt", "Battery"], ["hw", "Hardware"]];
  // The real robot's boards, as the drivers' own checks see them (feetech.probe's words). The
  // drivers look every few seconds and reconnect by themselves; this line and the toasts are
  // how the operator knows, instead of finding out from a press that did nothing (2026-11-19).
  const BOARD_WORD = { ok: "ok", no_usb: "unplugged", no_power: "no power", busy: "in use by another program", unknown: "checking…" };
  const boardWord = (b) => b.board === "partial" ? `servo${b.missing.length > 1 ? "s" : ""} ${b.missing.join(", ")} not answering` : BOARD_WORD[b.board] || b.board;
  const BOARD_TTL_MS = 5000;
  function noteBoard(id, what, was, b) {
    if (!b.board || b.board === was || !was || was === "unknown" || b.board === "unknown") return;
    toast(`${nameOf(id)}: ${what} ${b.board === "ok" ? "connected" : boardWord(b)}`);
  }
  function hardwareOf(r) {
    const now = performance.now(), parts = [];
    if (r.head && r.head.board && now - r.headMsgAt < BOARD_TTL_MS) parts.push(`Arm/head ${boardWord(r.head)}`);
    if (r.base && r.base.board && now - r.baseAt < BOARD_TTL_MS) parts.push(`Wheels ${boardWord(r.base)}`);
    const m = r.arm && r.arm.magnet;
    if (m && now - r.armAt < BOARD_TTL_MS) parts.push(`Magnet ${m.state === "error" ? "not answering" : m.state === "ok" ? "ok" : "checking…"}`);
    return parts.length ? parts.join(" · ") : "—";
  }
  // Only the board knows it (fleet_tasks.py: a real BatteryState, or the sim model).
  const battOf = (r) => { const fr = fleetOf(r); return fr && typeof fr.battery_pct === "number" ? fr.battery_pct : null; };

  function renderFleet() {
    const list = [...robots.values()];
    // The numbers change every few centimetres; patch them in place rather than
    // rebuilding the list under the operator's cursor (a rebuild between mousedown and
    // mouseup eats the click).
    for (const el of document.querySelectorAll("#fleet .facts[data-id]")) {
      const r = robots.get(el.dataset.id);
      if (!r) continue;
      const f = factsOf(r);
      for (const dd of el.querySelectorAll("dd[data-f]")) if (dd.textContent !== f[dd.dataset.f]) dd.textContent = f[dd.dataset.f];
    }
    const rows = list.map((r) => ({ r, st: statusOf(r), isOpen: open.has(r.id), tile: tileOf(r) }));
    const sig = JSON.stringify([fleetUp(), rows.map((x) => [x.r.id, x.st, x.isOpen, x.r.id === selected, online(x.r), explorerUp(x.r), x.tile, x.r.queueDepth, battOf(x.r) == null ? null : Math.round(battOf(x.r)), cargoText(x.r.pick), flagsOf(x.r, x.st), x.st.tag === "connected" ? standbyOf(x.r)[1] : null])]);
    if (sig === lastFleetSig) return;
    lastFleetSig = sig;
    const onlineN = list.filter(online).length;
    $("#n-robots").textContent = list.length ? `${onlineN} of ${list.length} online` : "";
    $("#fleet").innerHTML = list.length ? rows.map(({ r, st, isOpen, tile }) => {
      const f = isOpen ? factsOf(r) : null, busy = st.tag === "on a task" || r.queueDepth > 0;
      return `
      <div class="robot ${isOpen ? "sel" : ""} ${r.id === selected ? "active" : ""} ${online(r) ? "" : st.tag === "connected" ? "standby" : "offline"}" data-id="${esc(r.id)}" style="--c:${r.color}">
        <div class="l1" tabindex="0" role="button" aria-expanded="${isOpen}"><span class="sw"></span><span class="name">${esc(nameOf(r.id))}</span>${r.id === selected && open.size > 1 ? `<span class="ctl" title="Map clicks and waypoint sends go to this robot">controls</span>` : ""}${battOf(r) == null ? "" : `<span class="batt ${battOf(r) < LOW_BATTERY_PCT ? "low" : ""}" title="Battery${battOf(r) < LOW_BATTERY_PCT ? ": below the reserve, so it won't bid for new tasks" : ""}">${battOf(r).toFixed(0)}%</span>`}<span class="tag pill ${tile.cls}">${esc(st.tag)}</span></div>
        <div class="l2">${st.tag === "on a task" ? tile.title + (tile.sub ? ` · ${tile.sub}` : "") : esc(st.detail) + (r.queueDepth ? ` · ${r.queueDepth} waiting` : "")}</div>
        ${st.tag === "connected" ? `<div class="standby-note" role="status">${esc(standbyOf(r)[1])}</div>` : ""}
        ${(() => { const fl = flagsOf(r, st); return fl.length ? `<div class="flags">${fl.map((f) => `<span class="flag ${f.tone}"${f.tip ? ` title="${esc(f.tip)}"` : ""}>${esc(f.text)}</span>`).join("")}</div>` : ""; })()}
        ${cargoText(r.pick) ? `<div class="l3" title="What it carries: the magnet's box, and the basket's (remembered across restarts)">${esc(cargoText(r.pick))}</div>` : ""}
        ${isOpen ? `<div class="more">
          <div class="cam-slot" data-cam="${esc(r.id)}"></div>
          <dl class="facts" data-id="${esc(r.id)}">${FACTS.map(([k, label]) => `<div${k === "pos" ? ' class="wide"' : k === "obst" || k === "hw" ? ' class="full"' : ""}><dt>${label}</dt><dd data-f="${k}">${esc(f[k])}</dd></div>`).join("")}</dl>
          <div class="acts"><button class="btn small" data-act="stop">Stop</button>
            ${st.tag === "exploring" || explorerUp(r)
              ? `<button class="btn small" data-act="explore">${st.tag === "exploring" ? "Stop exploring" : "Explore"}</button>`
              : `<button class="btn small" data-act="explore" disabled title="${esc(NO_EXPLORER_TIP)}">Explore</button>`}
            ${busy ? `<button class="btn small" data-act="clear" title="Cancel this robot's current task and everything queued behind it">Clear tasks</button>` : ""}</div>
        </div>` : ""}
      </div>`;
    }).join("") : `<div class="none">No robots found.</div>`;
    for (const slot of document.querySelectorAll("#fleet .cam-slot")) { const c = camFor(slot.dataset.cam); slot.replaceWith(c.el, c.perc, c.head); }
    renderTargets();
  }

  // Camera tile per open robot: short /api/snapshot polls, never MJPEG; serve.py adds
  // qos_profile=sensor_data upstream (see app.js for the failure mode both avoid). The element
  // outlives list rebuilds (renderFleet re-slots it), so the picture doesn't blink.
  // Camera, depth or both stacked, per card; a new card starts on whichever was picked last.
  const CAM_TOPIC = { rgb: "camera/rgb", depth: "camera/depth_color" };
  const CAM_LABEL = { rgb: "camera", depth: "depth" };
  const feedsOf = (mode) => (mode === "split" ? ["rgb", "depth"] : [mode]);
  const cams = new Map(); // id -> {el, head, pics: {rgb, depth}, mode, timers, token}
  let camDefault = "rgb";
  try { const m = localStorage.getItem("sortbots.camMode"); if (m === "depth" || m === "split") camDefault = m; } catch (e) { /* storage blocked: rgb */ }
  // The Obstacles toggle (2026-11-20): on unless this browser turned it off.
  let obstDefault = true;
  try { obstDefault = localStorage.getItem("sortbots.camObstacles") !== "off"; } catch (e) { /* storage blocked: on */ }

  function camFor(id) {
    let c = cams.get(id);
    if (c) return c;
    const el = document.createElement("div");
    el.className = "cam";
    el.innerHTML = `<div class="pics"><div class="pic" data-feed="rgb" data-label="Camera"><span class="msg"></span></div><div class="pic" data-feed="depth" data-label="Depth"><span class="msg"></span></div></div><canvas class="obst"></canvas><canvas class="dynseg"></canvas><canvas class="feat"></canvas>
      <div class="camtoggles"><button type="button" class="featbtn" data-cam-features aria-pressed="false" title="Show the visual features RTAB-Map is tracking (green = inlier driving the pose, amber = matched to the map, grey = detected only)">Features</button><button type="button" class="featbtn segbtn" data-cam-seg aria-pressed="false" title="Show what dynamic_segment masks out of the map (magenta fill = masked; solid box = masked and why; dashed = what the detector saw). Runs only with dynamic_seg on">Seg</button><button type="button" class="featbtn obstbtn on" data-cam-obst aria-pressed="true" title="Show the live obstacle boxes from raw depth (obstacle_cloud.py: amber = static, red = moving, with range). They're for avoidance, so people stay in them even while Seg keeps them out of the map">Obstacles</button></div>
      <div class="camstats"><span class="featstat"></span><span class="segstat"></span></div>
      <div class="camsel" role="group" aria-label="Camera view"><button type="button" data-cam-mode="rgb">Camera</button><button type="button" data-cam-mode="depth">Depth</button><button type="button" data-cam-mode="split" title="Camera and depth, stacked">Split</button></div>
      <div class="padmode" role="tablist" aria-label="What the pad controls" hidden><button type="button" data-padmode="drive" role="tab" title="Nav mode: drive the base, mapping runs (M switches)">Nav</button><button type="button" data-padmode="arm" role="tab" title="Manipulation mode: the arm, pick and rest, and the head (keys H/J/K/L, C centres); mapping pauses">Manip</button></div>
      <div class="drive" role="group" aria-label="Drive by hand" title="Drive by hand: hold an arrow. Keys W/A/S/D move, Q/E rotate, Space stops (they drive the robot in control)">
        <span></span><button type="button" data-drive="fwd" aria-label="Forward">&#9650;</button><span></span>
        <button type="button" data-drive="left" aria-label="Strafe left">&#9664;</button><button type="button" data-drive="stop" aria-label="Stop">&#9632;</button><button type="button" data-drive="right" aria-label="Strafe right">&#9654;</button>
        <button type="button" data-drive="rot-left" aria-label="Rotate left">&#8634;</button><button type="button" data-drive="back" aria-label="Back">&#9660;</button><button type="button" data-drive="rot-right" aria-label="Rotate right">&#8635;</button>
        <button type="button" class="lvl" data-drive-level="0" title="Speed L1: 0.1 m/s; turns are capped at 20 deg/s so the camera doesn't blur" hidden>L1</button><button type="button" class="lvl" data-drive-level="1" title="Speed L2: 0.2 m/s; turns are capped at 20 deg/s so the camera doesn't blur" hidden>L2</button><button type="button" class="lvl" data-drive-level="2" title="Speed L3: 0.3 m/s; turns are capped at 20 deg/s so the camera doesn't blur" hidden>L3</button><button type="button" class="lvl wheelsbtn" data-wheels aria-pressed="false" title="Wheels: drive each wheel servo alone, and read its load, temperature and voltage" hidden>Wheels</button>
      </div>
      <div class="wheelspop" role="group" aria-label="Wheel servos one at a time" hidden></div>
      <div class="pickline" hidden><b></b><span></span><div class="pboxes" hidden></div><div class="pcargo" hidden></div></div>
      <div class="armpad" role="group" aria-label="Move the arm" hidden>
        <div class="tp hand" title="Drag to move the hand: up = away, down = toward, left / right; let go and it stops. Keys: arrows"><i class="ax t">away</i><i class="ax b">toward</i><i class="ax l">left</i><i class="ax r">right</i><b class="knob"></b></div>
        <div class="tp z" title="Drag up / down to raise / lower the hand. Keys: Page Up / Page Down"><i class="ax t">up</i><i class="ax b">down</i><b class="knob"></b></div>
        <div class="side">
          <button type="button" data-jog="wf" data-dir="1" title="Wrist up (hold, or the Z key)">wrist &#8593;</button><button type="button" data-jog="wf" data-dir="-1" title="Wrist down (hold, or the X key)">wrist &#8595;</button>
          <button type="button" data-jog="roll" data-dir="1" title="Wrist roll one way (hold, or the , key). The magnet sits off the roll axis, so it swings round the axis as it turns">roll &#8634;</button><button type="button" data-jog="roll" data-dir="-1" title="Wrist roll the other way (hold, or the . key)">roll &#8635;</button>
          <div class="lv" role="group" aria-label="Arm speed" title="Arm speed (keys 1-4); Space stops the arm"><button type="button" data-lv="0">L1</button><button type="button" data-lv="1">L2</button><button type="button" data-lv="2">L3</button><button type="button" data-lv="3">L4</button></div>
          <button type="button" data-arm-act="magnet" title="Magnet on / off">Magnet</button><button type="button" data-arm-act="pick" title="One-button pick and place">Pick</button><button type="button" data-arm-act="cancel" title="Stop the running pick, place, unload or rest: the arm holds where it is and the magnet stays as it is (holding a box, it keeps holding it)">Stop</button><span class="unl"><button type="button" data-arm-act="unload" aria-haspopup="menu" title="Take packages out of the body onto a free spot of the table the camera sees beside the robot, or the taught table pose if it sees none (the base stays put: drive up to the table first). Pick all, or one box">Unload&#9662;</button><div class="umenu menu" role="menu" hidden></div></span><div class="restrow"><button type="button" data-arm-act="rest" title="Back to the rest pose. With the magnet on it lets go first: whatever it holds drops where the hand is">Rest</button><details class="armmore"><summary title="Teach the place and table poses" aria-label="More arm actions">&#8943;</summary><div class="menu"><button type="button" data-arm-act="save_table" title="Save where the arm is now as the table pose Unload puts packages on (Unload with none saved picks and holds: drive it over the table, then this)">Save table</button><button type="button" data-arm-act="boxes" title="The boxes Pick knows: each one's marker id and where its marker sits from the magnet disc (configs/packages.yaml). Add, edit or delete one">Boxes&#8230;</button><button type="button" data-arm-act="pick_hold" title="Pick, then hand the arm back to the pad with the package held (no place): drive it to the new place spot">Pick &amp; hold</button><button type="button" data-arm-act="save_place" title="Save where the arm is now as the place pose the next Pick uses">Save place</button><div class="hesec"><small>Calibration samples</small><div class="herow"><button type="button" data-arm-act="sample_look" title="Hand-eye sample, step 1: the camera finds the package marker's circle">Look</button><button type="button" data-arm-act="sample_touch" disabled title="Hand-eye sample, step 2: the arm's pose with the magnet on the circle">Touch</button></div><p class="hehint">Look: arm clear of the marker, base, box and head still. Touch: magnet flat and centred on the disc, nothing else moved. Moving the base in between spoils the sample.</p><p class="heout" hidden></p></div></div></details></div>
        </div>
      </div>`;
    const perc = document.createElement("div");
    perc.className = "perc"; perc.hidden = true;
    perc.innerHTML = `<div class="ph">Plate detection<i><span data-p="state"></span> · <span data-p="n"></span> seen</i></div>
      <dl><dt>State</dt><dd data-p="mode"></dd><dt>Box</dt><dd data-p="box"></dd><dt>Marker</dt><dd data-p="marker"></dd><dt>Image</dt><dd data-p="img"></dd><dt>Depth</dt><dd data-p="depth"></dd><dt>Map</dt><dd data-p="map"></dd><dt>Facing</dt><dd data-p="face"></dd></dl>`;
    const head = document.createElement("div");
    head.className = "headctl"; head.hidden = true;
    head.innerHTML = HEAD_AXES.map(([key, label, lo, hi]) => `<label>${label}<input type="range" data-head="${key}" min="${lo}" max="${hi}" step="0.01" value="0" aria-label="Head ${key}"><output data-head-out="${key}"></output></label>`).join("");
    c = { el, head, perc, pics: { rgb: el.querySelector('[data-feed="rgb"]'), depth: el.querySelector('[data-feed="depth"]') },
          overlay: el.querySelector("canvas.obst"), feat: el.querySelector("canvas.feat"), featStat: el.querySelector(".featstat"),
          mode: camDefault, timers: {}, token: 0, headAt: -Infinity, headSent: 0, features: false, featSub: null, featData: null, featAt: -Infinity,
          // "dynseg", not "seg": .seg is the page's segmented-control class (opaque, flex), and
          // a canvas.seg covered the camera picture (2026-11-20)
          seg: el.querySelector("canvas.dynseg"), segStat: el.querySelector(".segstat"), segOn: false, segSub: null, segData: null, segAt: -Infinity,
          obstOn: obstDefault };
    cams.set(id, c);
    syncObstButton(c);
    wireHead(id, c);
    wireHeadKeys(id, c);
    wireArmPad(id, c, el.querySelector(".armpad"));
    wirePadMode(id, c, el);
    syncCamButtons(c);
    wireDrivePad(id, el.querySelector(".drive"));
    wireWheels(id, c, el.querySelector("[data-wheels]"), el.querySelector(".wheelspop"));
    return c;
  }

  // -- the head (the sliders under the camera tile) ----------------------------------------------
  // Tilt > 0 looks down. Limits are xlerobot.urdf's. The readout is where the head IS, from
  // /sim/ground_truth, so it can be read off and put in a world's `head:`; the camera's
  // TF follows it in Isaac (simtest/head.py), so moving it doesn't throw off the map.
  const HEAD_AXES = [["tilt", "Tilt", -0.76, 1.45], ["pan", "Pan", -1.57, 1.57]];
  const HEAD_HZ = 10, HEAD_HANDS_OFF_MS = 1000;
  const headText = (rad) => `${(rad * 180 / Math.PI).toFixed(1)}° · ${rad.toFixed(2)} rad`;
  function wireHead(id, c) {
    const send = () => {
      c.headSent = performance.now();
      const v = (key) => Number(c.head.querySelector(`[data-head="${key}"]`).value);
      publish(`/${id}/head_cmd`, "sensor_msgs/JointState", { name: ["head_pan_joint", "head_tilt_joint"], position: [v("pan"), v("tilt")] });
    };
    c.head.addEventListener("input", (e) => {
      c.headAt = performance.now();
      c.head.querySelector(`[data-head-out="${e.target.dataset.head}"]`).textContent = headText(Number(e.target.value));
      if (performance.now() - c.headSent >= 1000 / HEAD_HZ) send();
    });
    c.head.addEventListener("change", send); // the last position, whatever the rate limit dropped
    c.headSend = send;
  }
  // Head keys (2026-11-20, replacing the Head tab's pad), vim's: hold H/J/K/L to look left,
  // down, up, right; C centres. They move the sliders, which stay the one source of what is
  // sent, so a key and a drag can't disagree. Tilt > 0 looks down, pan > 0 left.
  const HEAD_KEY_RAD_S = 1.2, HEAD_KEYS = { h: ["pan", 1], j: ["tilt", -1], k: ["tilt", 1], l: ["pan", -1] };
  function wireHeadKeys(id, c) {
    const setAxis = (key, rad) => {
      const inp = c.head.querySelector(`[data-head="${key}"]`);
      inp.value = Math.max(Number(inp.min), Math.min(Number(inp.max), rad));
      c.head.querySelector(`[data-head-out="${key}"]`).textContent = headText(Number(inp.value));
    };
    const held = new Set();
    let timer = null, last = 0;
    const step = () => {
      const now = performance.now(), dt = (now - last) / 1000; last = now;
      c.headAt = now;
      for (const k of held) {
        const [key, sign] = HEAD_KEYS[k];
        setAxis(key, Number(c.head.querySelector(`[data-head="${key}"]`).value) + sign * HEAD_KEY_RAD_S * dt);
      }
      c.headSend();
    };
    const stop = () => { clearInterval(timer); timer = null; c.headSend(); };
    c.headKeys = {
      down(e) {
        const k = e.key.toLowerCase();
        if (k === "c") {
          // in Nav, back to the pose mapping assumes (arm_driver's head_state "nav"), which also
          // resumes mapping; otherwise straight ahead
          const r = robots.get(id), n = r && r.mode && r.mode.mode === "nav" && r.head && r.head.nav;
          c.headAt = performance.now(); setAxis("pan", n ? n.pan : 0); setAxis("tilt", n ? n.tilt : 0); c.headSend();
          return true;
        }
        if (!HEAD_KEYS[k]) return false;
        held.add(k);
        if (!timer) { last = performance.now(); timer = setInterval(step, 1000 / HEAD_HZ); }
        return true;
      },
      up(e) { if (held.delete(e.key.toLowerCase()) && !held.size && timer) stop(); },
      release() { if (held.size) { held.clear(); stop(); } },
      handles: (e) => e.key.toLowerCase() === "c" || !!HEAD_KEYS[e.key.toLowerCase()],
    };
  }
  // Nav holds the real head forward (arm_driver ignores head_cmd there): the sliders say so
  // instead of springing back. The sim has no robot_mode, so its head stays free.
  // Nav used to lock the head; since 2026-11-20 it can turn there and arm_driver pauses mapping
  // until it's back at the nav pose (C), so the sliders only say so.
  function syncHeadLock(c, r) {
    const nav = !!(r && r.mode && r.mode.mode === "nav");
    for (const s of c.head.querySelectorAll("[data-head]")) s.disabled = false;
    c.head.title = nav ? "Turning the head in Nav pauses mapping until it's back at the nav pose (C)." : "";
  }
  function syncHeads() {
    for (const [id, c] of cams) {
      // The sim's ground truth, or the real head's own report (arm_driver's head_state).
      const r = robots.get(id);
      const real = r && r.head && typeof r.head.pan === "number" && performance.now() - r.headAt < 3000 ? r.head : null;
      const h = (worldTruth && worldTruth.head && worldTruth.head[id]) || real;
      c.head.hidden = !h;
      c.hasHead = !!h;
      applyPadMode(c);
      if (!h || performance.now() - c.headAt < HEAD_HANDS_OFF_MS) continue; // not under the operator's hand
      for (const [key] of HEAD_AXES) {
        c.head.querySelector(`[data-head="${key}"]`).value = h[key];
        c.head.querySelector(`[data-head-out="${key}"]`).textContent = headText(h[key]);
      }
    }
  }

  // -- manual drive (the camera tile's pad) ------------------------------------------------------
  // Ported from the deleted per-robot dashboard (app.js): Twist on /<id>/cmd_vel while a
  // direction is held, republished at DRIVE_HZ so one dropped rosbridge message can't
  // leave the robot creeping, and a zero Twist the moment nothing is held. The base is
  // holonomic (spawn_warehouse.py), so strafe is real; held directions add up (fwd +
  // strafe = diagonal). 0.5 m/s is the base joints' URDF velocity limit, the sim's ceiling.
  // Taking the wheel stops the explorer and cancels the robot's goals first: Nav2 or the
  // explorer would otherwise fight the operator for cmd_vel (a running task fails, and a
  // fleet task goes back to the auction).
  const DRIVE_LINEAR_MPS = 0.5, DRIVE_ANGULAR_RADPS = 1.2, DRIVE_HZ = 10;
  const DRIVE_VECTORS = {
    fwd: [DRIVE_LINEAR_MPS, 0, 0], back: [-DRIVE_LINEAR_MPS, 0, 0], left: [0, DRIVE_LINEAR_MPS, 0], right: [0, -DRIVE_LINEAR_MPS, 0],
    "rot-left": [0, 0, DRIVE_ANGULAR_RADPS], "rot-right": [0, 0, -DRIVE_ANGULAR_RADPS],
  };
  const DRIVE_KEYS = { w: "fwd", s: "back", a: "left", d: "right", q: "rot-left", e: "rot-right" };
  const drives = new Map(); // id -> {held: Set, timer}
  const driveOf = (id) => drives.get(id) || drives.set(id, { held: new Set(), timer: null }).get(id);

  // The real base's speed levels: XLeRobot's three, the same as configs/drive_base.yaml's
  // speed_levels and the Robot view's gamepad. base_driver clamps to the top one whatever is sent.
  // Each page starts at L1, so a stray touch after a reload never starts fast. The sim keeps
  // DRIVE_LINEAR_MPS (its base's URDF limit): the levels are a real-robot thing.
  // Each robot's own levels win when its base reports them (base_status speed_levels,
  // 2026-12-06): the UGV support robot is faster than XLeRobot, and its L3 must mean its L3.
  // The turn rates here are asks: base_driver caps every turn at drive_base.yaml's
  // ros.max_turn_dps (20 deg/s, the head camera blurs faster), so the L buttons' titles say 20.
  const DRIVE_LEVELS = [[0.1, 30], [0.2, 60], [0.3, 90]];
  function levelsOf(id) {
    const r = robots.get(id), l = r && r.base && r.base.speed_levels;
    const ok = Array.isArray(l) && l.length >= 3 && l.slice(0, 3).every((p) => Array.isArray(p) && p.length === 2
      && p.every((v) => Number.isFinite(v) && v > 0 && v < 5 * 180));
    return ok ? l.slice(0, 3) : DRIVE_LEVELS;
  }
  function driveScale(id) {
    if (platform !== "real") return [1, 1];
    const [mps, dps] = levelsOf(id)[driveOf(id).level || 0];
    return [mps / DRIVE_LINEAR_MPS, (dps * Math.PI / 180) / DRIVE_ANGULAR_RADPS];
  }
  function drivePublish(id) {
    const d = driveOf(id);
    let x = 0, y = 0, z = 0;
    for (const cmd of d.held) { const v = DRIVE_VECTORS[cmd]; x += v[0]; y += v[1]; z += v[2]; }
    const [kl, ka] = driveScale(id);
    x *= kl; y *= kl; z *= ka;
    if (platform === "real") {
      // Stamped with the send time on its own topic: nodes/base_driver.py drops a command
      // that arrives backlogged (rosbridge behind under load) instead of replaying it late.
      const t = Date.now();
      publish(`/${id}/cmd_vel_pad`, "geometry_msgs/TwistStamped", {
        header: { stamp: { sec: Math.floor(t / 1000), nanosec: (t % 1000) * 1e6 }, frame_id: "teleop" },
        twist: { linear: { x, y, z: 0 }, angular: { x: 0, y: 0, z } } });
    } else {
      publish(`/${id}/cmd_vel`, "geometry_msgs/Twist", { linear: { x, y, z: 0 }, angular: { x: 0, y: 0, z } });
    }
    const c = cams.get(id);
    if (c) for (const b of c.el.querySelectorAll("[data-drive]")) b.classList.toggle("held", d.held.has(b.dataset.drive));
  }
  function driveStart(id, cmd) {
    const d = driveOf(id);
    if (cmd === "stop") return driveRelease(id);
    if (!DRIVE_VECTORS[cmd] || d.held.has(cmd)) return;
    if (!d.held.size) {
      const r = robots.get(id), st = r ? statusOf(r).tag : "idle";
      if (["on a task", "navigating", "exploring"].includes(st)) {
        stopRobot(id);
        toast(`${nameOf(id)}: manual control (its goal is cancelled)`);
      }
    }
    d.held.add(cmd);
    drivePublish(id);
    if (!d.timer) d.timer = setInterval(() => drivePublish(id), 1000 / DRIVE_HZ);
  }
  function driveStop(id, cmd) {
    const d = driveOf(id);
    if (!d.held.delete(cmd)) return;
    drivePublish(id); // stop now, not on the next tick
    if (!d.held.size && d.timer) { clearInterval(d.timer); d.timer = null; }
  }
  function driveRelease(id) {
    const d = driveOf(id);
    d.held.clear();
    if (d.timer) { clearInterval(d.timer); d.timer = null; }
    drivePublish(id);
  }
  function wireDrivePad(id, pad) {
    const levels = pad.querySelectorAll("[data-drive-level]");
    const wb = pad.querySelector("[data-wheels]");
    if (wb) wb.hidden = platform !== "real";
    const showLevel = () => levels.forEach((b) => {
      b.hidden = platform !== "real";
      b.classList.toggle("sel", Number(b.dataset.driveLevel) === (driveOf(id).level || 0));
      const [mps, dps] = levelsOf(id)[Number(b.dataset.driveLevel)] || [];
      if (mps) b.title = `Speed L${Number(b.dataset.driveLevel) + 1}: ${mps} m/s, ${dps} deg/s`;
    });
    for (const b of levels) b.addEventListener("click", (e) => {
      e.stopPropagation();
      driveOf(id).level = Number(b.dataset.driveLevel);
      showLevel();
      if (driveOf(id).held.size) drivePublish(id);   // a held arrow changes speed right away
    });
    pad.showLevel = showLevel;
    showLevel();
    for (const b of pad.querySelectorAll("[data-drive]")) {
      const cmd = b.dataset.drive;
      b.addEventListener("pointerdown", (e) => { e.preventDefault(); e.stopPropagation(); b.setPointerCapture(e.pointerId); driveStart(id, cmd); });
      const up = (e) => { if (cmd !== "stop") driveStop(id, cmd); };
      b.addEventListener("pointerup", up); b.addEventListener("pointercancel", up); b.addEventListener("lostpointercapture", up);
      b.addEventListener("click", (e) => e.stopPropagation()); // not a card click
    }
    // Faint until used: hover for a mouse; touch has none, so a touch lights it a while.
    let fade = null;
    pad.addEventListener("pointerdown", () => { pad.classList.add("on"); clearTimeout(fade); });
    pad.addEventListener("pointerup", () => { clearTimeout(fade); fade = setTimeout(() => pad.classList.remove("on"), 3000); });
  }
  // -- the wheel servos one at a time (nodes/base_driver.py /<id>/wheel_test) ---------------------
  // 2026-12-14: the drive went out mid-demo and the pad could only say "the base". Hold a
  // wheel's arrow and base_driver turns that servo alone (the others held at 0) at the slider's
  // share of the drive's top wheel speed; re-sent at DRIVE_HZ while held, the same deadman as the
  // pad, and a stop the moment it is let go. Each row reads back what that servo says: its
  // speed, load, temperature, current and voltage (a wheel that never answers shows "no reply").
  const WHEEL_LABELS = ["Left", "Back", "Right"];
  function wireWheels(id, c, btn, panel) {
    if (!btn || !panel) return;
    // A popover on the page, not inside the tile: the camera tile on a robot card is ~200 px
    // and clips what's in it (overflow: hidden), so the panel sits beside the button instead.
    document.body.appendChild(panel);
    const place = () => {
      const r = btn.getBoundingClientRect();
      if (!r.width) { if (!panel.hidden) close(); return; }   // the tile went away
      panel.style.left = `${Math.min(r.right + 8, innerWidth - panel.offsetWidth - 8)}px`;
      panel.style.top = `${Math.max(8, Math.min(r.bottom - panel.offsetHeight, innerHeight - panel.offsetHeight - 8))}px`;
    };
    let held = null, timer = null, pct = 30;
    panel.innerHTML = `<div class="wh"><b>Wheels · ${nameOf(id)}</b><label title="How fast a held wheel turns: a share of the drive's top wheel speed">speed <input type="range" min="5" max="100" step="5" value="${pct}" data-wheel-pct><output data-wheel-pct-out>${pct}%</output></label></div>`
      + WHEEL_LABELS.map((n, i) => `<div class="wr" data-wheel-row="${i}"><span class="wn">${n} <i data-wheel-id></i></span>`
        + `<button type="button" data-wheel="${i}" data-dir="-1" aria-label="${n} wheel backward">&#9664;</button>`
        + `<button type="button" data-wheel="${i}" data-dir="1" aria-label="${n} wheel forward">&#9654;</button>`
        + `<span class="wv" data-wheel-read></span></div>`).join("")
      + `<div class="wnote" data-wheel-note></div>`;
    const slider = panel.querySelector("[data-wheel-pct]"), out = panel.querySelector("[data-wheel-pct-out]");
    slider.addEventListener("input", () => { pct = Number(slider.value); out.textContent = `${pct}%`; if (held) send(); });
    const maxRaw = () => { const r = robots.get(id); return (r && r.base && r.base.wheels && r.base.wheels.max_raw) || 3000; };
    function send() {
      if (!held) return publish(`/${id}/wheel_test`, "std_msgs/String", { data: JSON.stringify({ stop: true }) });
      publish(`/${id}/wheel_test`, "std_msgs/String", { data: JSON.stringify({ wheel: held.i, raw: Math.round(held.dir * maxRaw() * pct / 100) }) });
    }
    function start(i, dir) {
      if (driveOf(id).held.size) driveRelease(id);
      held = { i, dir };
      send();
      if (!timer) timer = setInterval(send, 1000 / DRIVE_HZ);
      for (const b of panel.querySelectorAll("[data-wheel]")) b.classList.toggle("held", Number(b.dataset.wheel) === i && Number(b.dataset.dir) === dir);
    }
    function stop() {
      if (!held) return;
      held = null;
      if (timer) { clearInterval(timer); timer = null; }
      send();
      for (const b of panel.querySelectorAll("[data-wheel]")) b.classList.remove("held");
    }
    for (const b of panel.querySelectorAll("[data-wheel]")) {
      b.addEventListener("pointerdown", (e) => { e.preventDefault(); e.stopPropagation(); b.setPointerCapture(e.pointerId); start(Number(b.dataset.wheel), Number(b.dataset.dir)); });
      b.addEventListener("pointerup", stop); b.addEventListener("pointercancel", stop); b.addEventListener("lostpointercapture", stop);
      b.addEventListener("click", (e) => e.stopPropagation());
    }
    panel.addEventListener("click", (e) => e.stopPropagation());   // not a card click
    function close() {
      panel.hidden = true;
      btn.setAttribute("aria-pressed", "false");
      btn.classList.remove("sel");
      stop();
    }
    btn.addEventListener("click", (e) => {
      e.stopPropagation();
      if (!panel.hidden) return close();
      panel.hidden = false;
      btn.setAttribute("aria-pressed", "true");
      btn.classList.add("sel");
      place();
    });
    addEventListener("resize", () => { if (!panel.hidden) place(); });
    addEventListener("scroll", () => { if (!panel.hidden) place(); }, true);
    const num = (v, unit, d = 0) => (v === null || v === undefined ? "?" : `${Number(v).toFixed(d)}${unit}`);
    c.wheelsSync = (b) => {
      const w = b && b.wheels;
      const note = panel.querySelector("[data-wheel-note]");
      if (!panel.hidden) place();
      if (!w) { note.textContent = "This base doesn't report its wheels."; return; }
      const missing = new Set(b.missing || []);
      panel.querySelectorAll("[data-wheel-row]").forEach((row) => {
        const i = Number(row.dataset.wheelRow), sid = w.ids && w.ids[i];
        row.querySelector("[data-wheel-id]").textContent = sid !== undefined ? `#${sid}` : "";
        const d = w.diag && w.diag[i], sp = (w.present || [])[i] || 0;
        const read = row.querySelector("[data-wheel-read]");
        row.classList.toggle("bad", missing.has(sid) || !!(d && d.load === null && d.volts === null));
        if (missing.has(sid)) read.textContent = "no reply";
        else if (!d) read.textContent = "released";
        else if (d.load === null && d.volts === null) read.textContent = "no reply";
        else read.textContent = `spd ${sp} · load ${num(d.load, "%")} · ${num(d.current, " A", 2)} · ${num(d.temp_c, "°C")} · ${num(d.volts, " V", 1)}`;
      });
      note.textContent = b.estop ? "E-stop is latched: release it to turn a wheel."
        : b.state === "busy" || b.state === "error" ? `Board: ${b.message || b.state}` : "Hold an arrow: that wheel turns alone. Readings while the board is held.";
    };
    const r = robots.get(id);
    if (r && r.base) c.wheelsSync(r.base);
  }

  // -- the real arm (nodes/arm_driver.py on /<id>/arm_cmd) -------------------------------------
  // Hold a button to move the HAND that way (arm_driver solves the joints); the pad re-sends
  // at 10 Hz while held, the deadman, and a stop the moment nothing is held. Several held
  // buttons add up (out + up = diagonal), like the drive pad. Magnet toggles; Pick asks the
  // pick node for the one-button pick and place.
  // handeye.py's touchpad (its page, 2026-11-13): a 2D pad for the hand (up = away, right =
  // clockwise from above) and a tall one for height, proportional to how far the finger is from
  // the centre, re-sent every 80 ms while a finger is down and zeroed when it lifts.
  const ARM_SEND_MS = 80, ARM_DEAD = 0.08;
  const armCmd = (id, cmd) => publishString(`/${id}/arm_cmd`, JSON.stringify(cmd));
  function wireArmPad(id, c, pad) {
    c.armPad = pad;
    c.pickLine = pad.parentElement.querySelector(".pickline");
    const J = { out: 0, left: 0, up: 0, tilt: 0, wf: 0, roll: 0 };
    let timer = null, level = null;
    const live = () => Object.values(J).some((v) => v);
    const send = () => armCmd(id, level == null ? { jog: { ...J } } : { jog: { ...J }, level });
    // A stop goes out only when the pad WAS moving the arm: arm_driver aborts a running pick on
    // any stop or pad touch, and a stop sent on a mere focus change (window blur, a screenshot
    // tool) aborted a pick that had just locked on (2026-11-16).
    const update = () => {
      if (live()) { if (!timer) { send(); timer = setInterval(send, ARM_SEND_MS); } }
      else if (timer) { clearInterval(timer); timer = null; armCmd(id, { stop: true }); }
    };
    const dz = (v) => (Math.abs(v) < ARM_DEAD ? 0 : v);
    function dragger(el, f) {
      const knob = el.querySelector(".knob");
      const at = (e) => {
        const r = el.getBoundingClientRect();
        const dx = Math.max(-1, Math.min(1, (e.clientX - r.left) / r.width * 2 - 1));
        const dy = Math.max(-1, Math.min(1, (e.clientY - r.top) / r.height * 2 - 1));
        f(dx, dy);
        knob.style.left = `${(dx + 1) * 50}%`; knob.style.top = `${(dy + 1) * 50}%`;
        update();
      };
      const end = () => { f(0, 0); knob.style.left = "50%"; knob.style.top = "50%"; update(); };
      el.addEventListener("pointerdown", (e) => { e.preventDefault(); e.stopPropagation(); el.setPointerCapture(e.pointerId); el.classList.add("on"); at(e); });
      el.addEventListener("pointermove", (e) => { if (el.hasPointerCapture(e.pointerId)) at(e); });
      for (const n of ["pointerup", "pointercancel", "lostpointercapture"]) el.addEventListener(n, () => { el.classList.remove("on"); end(); });
      el.addEventListener("click", (e) => e.stopPropagation()); // not a card click
    }
    dragger(pad.querySelector(".tp.hand"), (dx, dy) => { J.out = dz(-dy); J.left = dz(-dx); });
    dragger(pad.querySelector(".tp.z"), (dx, dy) => { J.up = dz(-dy); });
    // Held joint buttons: wrist flex and wrist roll (roll is a plain joint jog in arm_driver; it
    // was never sent from here while the magnet sat on the roll axis, where turning it did nothing).
    for (const b of pad.querySelectorAll("[data-jog]")) {
      const ax = b.dataset.jog;
      b.addEventListener("pointerdown", (e) => { e.preventDefault(); e.stopPropagation(); b.setPointerCapture(e.pointerId); b.classList.add("held"); J[ax] = Number(b.dataset.dir); update(); });
      for (const n of ["pointerup", "pointercancel", "lostpointercapture"]) b.addEventListener(n, () => { b.classList.remove("held"); J[ax] = 0; update(); });
      b.addEventListener("click", (e) => e.stopPropagation());
    }
    for (const b of pad.querySelectorAll("[data-lv]")) b.addEventListener("click", (e) => {
      e.stopPropagation();
      level = Number(b.dataset.lv);
      armCmd(id, { jog: { ...J }, level }); // takes effect now, even with no finger down
      pad.querySelectorAll("[data-lv]").forEach((x) => x.classList.toggle("sel", x === b));
    });
    addEventListener("blur", () => { if (!live()) return; for (const k in J) J[k] = 0; update(); });
    // Keyboard teleop (2026-11-20): the page's keydown hands keys here while this robot is
    // selected with the Arm pad showing. Arrows move the hand, Page Up/Down raise and lower it,
    // Z/X tilt the wrist, comma/period roll it; WASDQE stay the base's. Held keys re-send like a held finger, so
    // letting go stops the arm through the same deadman. No magnet key: a stray press would
    // drop a package.
    const ARM_KEYS = { arrowup: ["out", 1], arrowdown: ["out", -1], arrowleft: ["left", 1], arrowright: ["left", -1],
                       pageup: ["up", 1], pagedown: ["up", -1], z: ["wf", 1], x: ["wf", -1],
                       ",": ["roll", 1], ".": ["roll", -1] };
    const heldKeys = new Set();
    const fromKeys = () => {
      for (const ax of ["out", "left", "up", "wf", "roll"]) {
        let v = 0;
        for (const k of heldKeys) if (ARM_KEYS[k][0] === ax) v += ARM_KEYS[k][1];
        J[ax] = Math.max(-1, Math.min(1, v));
      }
      update();
    };
    c.armKeys = {
      down(e) {
        const k = e.key.toLowerCase();
        if (ARM_KEYS[k]) { heldKeys.add(k); fromKeys(); return true; }
        if (/^[1-4]$/.test(k)) { pad.querySelector(`[data-lv="${Number(k) - 1}"]`).click(); return true; }
        return false;
      },
      up(e) { if (heldKeys.delete(e.key.toLowerCase())) fromKeys(); },
      stop() { heldKeys.clear(); for (const ax in J) J[ax] = 0; update(); },
      release() { if (heldKeys.size) { heldKeys.clear(); fromKeys(); } },
    };
    pad.querySelector('[data-arm-act="magnet"]').addEventListener("click", (e) => {
      e.stopPropagation();
      const r = robots.get(id), m = r && r.arm && r.arm.magnet;
      const on = !(m && (m.want === "on"));
      armCmd(id, { magnet: on ? "on" : "off" });
      toast(`${nameOf(id)}: magnet ${on ? "on" : "off"}`);
    });
    pad.querySelector('[data-arm-act="rest"]').addEventListener("click", (e) => {
      e.stopPropagation();
      const r = robots.get(id);
      if (!r || !r.pick) return toast(`${nameOf(id)}: the arm's pick node isn't running`);
      publishString(`/${id}/pick_request`, JSON.stringify({ cmd: "rest" }));
    });
    pad.querySelector('[data-arm-act="pick"]').addEventListener("click", (e) => {
      e.stopPropagation();
      // A pick node publishes a latched pick_status; without one nothing would answer.
      const r = robots.get(id);
      if (!r || !r.pick) return toast(`${nameOf(id)}: pick and place isn't running on this robot yet`);
      publishString(`/${id}/pick_request`, JSON.stringify({ cmd: "auto" }));
      toast(`${nameOf(id)}: pick and place started`);
    });
    // Stop (asked for 2026-12-12): the node's abort, the same as a pad touch mid-pick
    pad.querySelector('[data-arm-act="cancel"]').addEventListener("click", (e) => {
      e.stopPropagation();
      const r = robots.get(id);
      if (!r || !r.pick) return toast(`${nameOf(id)}: the arm's pick node isn't running`);
      publishString(`/${id}/pick_request`, JSON.stringify({ cmd: "abort" }));
      toast(`${nameOf(id)}: pick stopped, the arm holds where it is`);
    });
    // The ⋯ menu holds the teaching buttons: shut once one is used or the pointer goes elsewhere.
    const more = pad.querySelector(".armmore");
    more.querySelector(".menu").addEventListener("click", () => { more.open = false; });
    document.addEventListener("pointerdown", (e) => { if (more.open && !more.contains(e.target)) more.open = false; });
    // Boxes: the registry is the repo's (serve.py /api/packages), not this robot's, so one
    // page-level popover; needs no pick node (it only edits a file the next pick reads).
    pad.querySelector('[data-arm-act="boxes"]').addEventListener("click", (e) => {
      e.stopPropagation();
      more.open = false;
      openBoxes();
    });
    // Unload (asked for 2026-11-29): every box the robot carries, or one of them. The list is the
    // node's cargo (pick_status.cargo, kept on disk); "any box" is the old Unload, for a box put in
    // by hand. Forget clears the cargo when the basket was emptied without the robot.
    const unl = pad.querySelector(".unl"), umenu = unl.querySelector(".umenu");
    const unloadSend = (body, msg) => {
      umenu.hidden = true;
      const r = robots.get(id);
      if (!r || !r.pick) return toast(`${nameOf(id)}: pick and place isn't running on this robot yet`);
      publishString(`/${id}/pick_request`, JSON.stringify({ cmd: "unload", ...body }));
      toast(`${nameOf(id)}: ${msg}`);
    };
    unl.querySelector('[data-arm-act="unload"]').addEventListener("click", (e) => {
      e.stopPropagation();
      if (!umenu.hidden) { umenu.hidden = true; return; }
      const r = robots.get(id), cargo = (r && r.pick && Array.isArray(r.pick.cargo)) ? r.pick.cargo : [];
      const item = (label, title, fn) => {
        const b = document.createElement("button");
        b.type = "button"; b.setAttribute("role", "menuitem"); b.textContent = label; b.title = title;
        b.addEventListener("click", (ev) => { ev.stopPropagation(); fn(); });
        return b;
      };
      const items = [];
      if (cargo.length) items.push(item(`All ${cargo.length}`, "Every box the robot carries, the last one in first", () => unloadSend({ all: true }, "unloading every box")));
      for (const c of [...cargo].reverse()) {
        items.push(item(`Box ${c.id}${c.where ? ` · ${c.where}` : ""}`, `Just box ${c.id}`, () => unloadSend({ id: c.id }, `unloading box ${c.id}`)));
      }
      items.push(item(cargo.length ? "Any box" : "Any box (none listed)", "Whatever box it finds in the body: one put in by hand", () => unloadSend({}, "unloading onto the table")));
      if (cargo.length) {
        items.push(item("Forget basket", "The basket was emptied by hand: clear what the robot thinks it carries", () => {
          umenu.hidden = true;
          publishString(`/${id}/pick_request`, JSON.stringify({ cmd: "cargo_clear" }));
          toast(`${nameOf(id)}: forgetting the basket`);
        }));
      }
      umenu.replaceChildren(...items);
      umenu.hidden = false;
    });
    document.addEventListener("pointerdown", (e) => { if (!umenu.hidden && !unl.contains(e.target)) umenu.hidden = true; });
    // Teaching a new place spot: pick and keep holding, drive there with the pad, save it.
    // Hidden once the place pose was taught (2026-11-19), shown again for the off-axis effector
    // (2026-12-11): its taught poses go stale with a new end effector, and the pick refuses them
    // until re-taught. Unload and Save table (2026-11-20) are the reverse: the body out onto a
    // table pose taught the same way (Unload with none saved picks and holds).
    for (const [act, msg] of [["pick_hold", "pick, then hold for you to place"], ["save_place", "saving the place pose"],
                              ["save_table", "saving the table pose"]]) {
      pad.querySelector(`[data-arm-act="${act}"]`).addEventListener("click", (e) => {
        e.stopPropagation();
        const r = robots.get(id);
        if (!r || !r.pick) return toast(`${nameOf(id)}: pick and place isn't running on this robot yet`);
        publishString(`/${id}/pick_request`, JSON.stringify({ cmd: act }));
        toast(`${nameOf(id)}: ${msg}`);
      });
    }
    // Hand-eye touch samples (arm_driver sample_look / sample_touch, 2026-11-29): the same
    // pick_request, but the answer lands next to the buttons (and in a toast, should the menu
    // have shut). Touch is offered only after a look that worked: the node refuses a touch
    // without one, and a failed touch (head moved) keeps the look, so Touch stays up to retry.
    c.sample = { pending: null, look: false };
    c.sampleOut = pad.querySelector(".heout");
    c.sampleTouch = pad.querySelector('[data-arm-act="sample_touch"]');
    for (const [act, msg] of [["sample_look", "looking for the marker…"], ["sample_touch", "taking the sample…"]]) {
      pad.querySelector(`[data-arm-act="${act}"]`).addEventListener("click", (e) => {
        e.stopPropagation();
        const r = robots.get(id);
        if (!r || !r.pick) return toast(`${nameOf(id)}: pick and place isn't running on this robot yet`);
        if (act === "sample_look") c.sample.look = false;
        c.sample.pending = act;
        publishString(`/${id}/pick_request`, JSON.stringify({ cmd: act }));
        showSample(c, msg, "busy");
      });
    }
    let fade = null;
    pad.addEventListener("pointerdown", () => { pad.classList.add("on"); clearTimeout(fade); });
    pad.addEventListener("pointerup", () => { clearTimeout(fade); fade = setTimeout(() => pad.classList.remove("on"), 3000); });
  }
  function showSample(c, text, tone) {
    c.sampleOut.hidden = !text;
    c.sampleOut.textContent = text || "";
    c.sampleOut.dataset.tone = tone || "";
    c.sampleTouch.disabled = !c.sample.look || !!c.sample.pending;
  }
  // The pick thread's last status carries `result`; a request refused before the thread starts
  // (a pick running, no arm board) ends in BUSY or an idle FAILED instead. Statuses in between
  // (STARTING, the core's own says) are the sample still running.
  function syncSample(c, p) {
    if (!c.sample || !c.sample.pending || !p) return;
    const final = p.result !== undefined || p.phase === "BUSY" || (p.phase === "FAILED" && !p.busy);
    if (!final) return;
    const act = c.sample.pending, ok = p.result === "saved";
    c.sample.pending = null;
    if (act === "sample_look") c.sample.look = ok;
    else if (ok || /^no look to finish/.test(p.note || "")) c.sample.look = false;
    showSample(c, p.note || p.phase, ok ? "ok" : "bad");
    toast(`${nameOf(c.robotId)}: ${p.note || p.phase}`);
  }
  function syncArmPads() {
    for (const [id, c] of cams) {
      if (!c.armPad) continue;
      const r = robots.get(id), a = r && r.arm && performance.now() - r.armAt < 3000 ? r.arm : null;
      c.hasArm = !!a;
      applyPadMode(c);
      if (!a) continue;
      if (typeof a.level === "number") c.armPad.querySelectorAll("[data-lv]").forEach((x) => x.classList.toggle("sel", Number(x.dataset.lv) === a.level));
      const mag = c.armPad.querySelector('[data-arm-act="magnet"]');
      const on = a.magnet && a.magnet.board === "ON";
      mag.classList.toggle("on", !!on);
      mag.textContent = on ? "Magnet ON" : "Magnet";
    }
  }

  // -- one pad at a time over the camera: Nav (drive) / Manip (arm) (2026-11-16: all at once
  // covered the picture; the Head tab became keys, 2026-11-20). Manip is offered only when an
  // arm reports in (arm_state); the choice is remembered per browser.
  const PAD_MODE_KEY = "sortbots.padMode";
  function wirePadMode(id, c, el) {
    c.robotId = id;
    c.padModeEl = el.querySelector(".padmode");
    c.drivePad = el.querySelector(".drive");
    try { c.padMode = localStorage.getItem(PAD_MODE_KEY) || "drive"; } catch (e) { c.padMode = "drive"; }
    for (const b of c.padModeEl.querySelectorAll("[data-padmode]")) b.addEventListener("click", (e) => {
      e.stopPropagation();
      c.padMode = b.dataset.padmode;
      try { localStorage.setItem(PAD_MODE_KEY, c.padMode); } catch (err) { /* per-page only */ }
      // Nav and Manip are the ROBOT's mode (arm_driver pauses mapping in manipulation; nav
      // holds the camera at its mount pose and ignores head_cmd). Without an arm there is no
      // mode to set (the sim, a bare base).
      const robotMode = { drive: "nav", arm: "manip" }[c.padMode];
      if (robotMode && c.hasArm) publishString(`/${id}/robot_mode_cmd`, JSON.stringify({ mode: robotMode }));
      applyPadMode(c);
    });
    applyPadMode(c);
  }
  function applyPadMode(c) {
    if (!c.padModeEl) return;
    const can = { drive: true, arm: !!c.hasArm };
    const mode = can[c.padMode] ? c.padMode : "drive";
    for (const b of c.padModeEl.querySelectorAll("[data-padmode]")) {
      b.hidden = !can[b.dataset.padmode];
      b.classList.toggle("on", b.dataset.padmode === mode);
      b.setAttribute("aria-selected", String(b.dataset.padmode === mode));
    }
    c.padModeEl.hidden = !can.arm;   // drive alone: nothing to switch
    c.drivePad.hidden = mode !== "drive";
    if (c.armPad) c.armPad.hidden = mode !== "arm";
    syncPickLine(c);
  }
  // The pick's phase and its own words (pick_status from arm_driver), over the picture in Arm
  // mode: the page showed nothing while a pick searched, locked or failed (2026-11-16).
  const PICK_PHASE_TONE = { FAILED: "bad", ABORTED: "bad", BUSY: "warn", PLACED: "ok", PICKED: "ok", REST: "ok", SAVED: "ok", IDLE: "" };
  function syncPickLine(c) {
    if (!c.pickLine) return;
    const r = c.robotId && robots.get(c.robotId), p = r && r.pick, m = r && r.mode;
    const show = c.padMode === "arm" && c.hasArm && p && p.phase;
    c.pickLine.hidden = !show;
    if (!show) return;
    const mapping = m && m.mode === "manip" ? (m.mapping === "paused" ? " · mapping paused" : m.mapping === "unavailable" ? "" : " · pausing mapping…") : "";
    c.pickLine.querySelector("b").textContent = p.phase;
    c.pickLine.querySelector("span").textContent = (p.note || "") + mapping;
    c.pickLine.dataset.tone = PICK_PHASE_TONE[p.phase] ?? (p.busy ? "busy" : "");
    // The packages the pick has seen this run and what it's doing with each (pick_core.box):
    // two boxes in view looked like one when only the note named the marker (2026-11-28).
    const cargoEl = c.pickLine.querySelector(".pcargo"), ct = cargoText(p);
    cargoEl.hidden = !ct;
    cargoEl.textContent = ct;
    const boxes = Array.isArray(p.boxes) ? p.boxes : [];
    const row = c.pickLine.querySelector(".pboxes");
    row.hidden = !boxes.length;
    row.replaceChildren(...boxes.map((b) => {
      const chip = document.createElement("em");
      chip.dataset.st = b.state;
      chip.textContent = `box ${b.id} · ${PICK_BOX_LABEL[b.state] || b.state}`;
      return chip;
    }));
  }
  // What the robot carries (arm_driver's pick_status: held = the magnet's box, cargo = the
  // basket's, kept across restarts): on its row in the robot list and over the picture.
  function cargoText(p) {
    if (!p) return "";
    const parts = [], c = Array.isArray(p.cargo) ? p.cargo : [];
    if (p.held != null) parts.push(`holding box ${p.held}`);
    if (c.length) parts.push(`basket: ${c.map((e) => `box ${e.id}${e.where ? ` (${e.where})` : ""}`).join(", ")}`);
    return parts.join(" · ");
  }
  const PICK_BOX_LABEL = { seen: "seen", next: "next", picking: "picking", placed: "placed", picked: "holding", failed: "failed" };

  // Keys drive the robot in control (the open card clicked into last), from anywhere on
  // the page except a form field; losing focus mid-drive releases everything, since the
  // keyup would never arrive.
  addEventListener("keydown", (e) => {
    if (e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.target.closest && e.target.closest("input, select, textarea")) return;
    if (!selected || !open.has(selected)) return;
    // The Drive view owns WASD for the real base (operator_drive.js): a key must never
    // drive a ROS robot and the plugged-in one at once.
    if (stageView === "drive") return;
    // WASDQE drive the base whatever pad is up; the arm's keys (arrows, Page Up/Down, Z/X) only
    // with the Arm pad showing, so they never move an arm nobody is looking at. Numbers set the
    // speed of the pad that's up; Space stops both.
    const cam = cams.get(selected);
    const armUp = !!(cam && cam.padMode === "arm" && cam.armKeys && !cam.armPad.hidden);
    // M flips Nav / Manip: the same as clicking the other tab (it sets the robot's mode too).
    if (e.key.toLowerCase() === "m" && cam && cam.hasArm && cam.padModeEl) {
      e.preventDefault();
      cam.padModeEl.querySelector(`[data-padmode="${cam.padMode === "arm" ? "drive" : "arm"}"]`).click();
      return;
    }
    if (e.code === "Space") { e.preventDefault(); if (armUp) cam.armKeys.stop(); if (cam && cam.headKeys) cam.headKeys.release(); return driveRelease(selected); }
    if (armUp && cam.armKeys.down(e)) { e.preventDefault(); return; }
    // The head (vim's H/J/K/L, C centres or, in Nav, back to the nav pose): any pad. In Nav
    // arm_driver pauses mapping while it's turned (robot_mode's note says so).
    if (cam && cam.headKeys && cam.hasHead && cam.headKeys.handles(e)) {
      e.preventDefault();
      cam.headKeys.down(e);
      return;
    }
    if (/^[1-9]$/.test(e.key) && cam && cam.drivePad) {
      const b = cam.drivePad.querySelector(`[data-drive-level="${Number(e.key) - 1}"]`);
      if (b && !b.hidden) { e.preventDefault(); b.click(); }
      return;
    }
    const cmd = DRIVE_KEYS[e.key.toLowerCase()];
    if (cmd) { e.preventDefault(); driveStart(selected, cmd); }
  });
  addEventListener("keyup", (e) => {
    for (const c of cams.values()) { if (c.armKeys) c.armKeys.up(e); if (c.headKeys) c.headKeys.up(e); }
    const cmd = DRIVE_KEYS[e.key.toLowerCase()];
    if (cmd) for (const id of drives.keys()) driveStop(id, cmd);
  });
  const releaseAllDrives = () => {
    for (const [id, d] of drives) if (d.held.size) driveRelease(id);
    for (const c of cams.values()) { if (c.armKeys) c.armKeys.release(); if (c.headKeys) c.headKeys.release(); }
  };
  addEventListener("blur", releaseAllDrives);
  document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAllDrives(); });
  // -- SLAM feature overlay (nodes/feature_overlay.py, real platform) -------------------------
  // Toggle on a camera tile. /<id>/odom_features is subscribed ONLY while the toggle is on:
  // the node watches its subscriber count and holds the (large) odom_info subscription just
  // as long, so an untoggled tile costs the robot nothing. Sim publishes odom directly and
  // never runs rgbd_odometry, so there the node substitutes ORB on camera/rgb (--sim).
  const FEATURE_TTL_MS = 1500;
  const FEATURE_COLOR = ["#9aa4ae", "#f5a524", "#3ddc84"]; // detected, matched, inlier
  function setCamFeatures(id, on) {
    const c = camFor(id);
    if (c.features === on) return;
    c.features = on;
    c.el.querySelector("[data-cam-features]").classList.toggle("on", on);
    c.el.querySelector("[data-cam-features]").setAttribute("aria-pressed", String(on));
    if (c.featSub) { c.featSub.unsubscribe(); c.featSub = null; }
    c.featData = null;
    if (on) {
      c.featSub = topic(`/${id}/odom_features`, "std_msgs/String", { throttle_rate: 100, queue_length: 1 });
      c.featSub.subscribe((msg) => {
        try { c.featData = JSON.parse(msg.data); } catch (e) { return; }
        c.featAt = performance.now();
        drawCamFeatures(id);
      });
    }
    drawCamFeatures(id);
  }
  // Same cover-crop inversion as drawCamObstacles: the picture is `background-size: cover`.
  function drawCamFeatures(id) {
    const c = cams.get(id);
    if (!c) return;
    const cv = c.feat, w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    if (cv.width !== w) cv.width = w;
    if (cv.height !== h) cv.height = h;
    const g = cv.getContext("2d");
    g.clearRect(0, 0, w, h);
    if (!c.features) { c.featStat.textContent = ""; return; }
    const p = c.featData, fresh = p && performance.now() - c.featAt < FEATURE_TTL_MS;
    if (!fresh || !p.w || !p.h) {
      c.featStat.textContent = platform === "real" ? "Waiting for SLAM features…" : "Waiting for features (sim: ORB stand-in)";
      return;
    }
    c.featStat.textContent = p.lost ? "SLAM lost" : `${p.inliers} inliers · ${p.matches} matched · ${p.features} features`;
    // On the picture, not the whole tile: Split stacks two (the depth aligns to the colour).
    const pic = c.pics.rgb.offsetWidth ? c.pics.rgb : c.pics.depth;
    const pw = pic.offsetWidth, ph = pic.offsetHeight;
    const k = Math.max(pw / p.w, ph / p.h), ox = pic.offsetLeft + (pw - p.w * k) / 2, oy = pic.offsetTop + (ph - p.h * k) / 2;
    g.save(); g.beginPath(); g.rect(pic.offsetLeft, pic.offsetTop, pw, ph); g.clip();
    // Weakest first, so the inliers that drive the pose are never hidden under grey dots.
    // Plain fixed-size points: the keypoint's own scale only turned dense areas into blobs.
    const DOT = [2, 3, 3];
    for (const state of [0, 1, 2]) {
      g.fillStyle = FEATURE_COLOR[state];
      const d = DOT[state];
      for (const [x, y, , st] of p.pts) {
        if (st === state) g.fillRect(Math.round(ox + x * k - d / 2), Math.round(oy + y * k - d / 2), d, d);
      }
    }
    g.restore();
  }
  setInterval(() => { for (const [id, c] of cams) if (c.features && c.featData && performance.now() - c.featAt > FEATURE_TTL_MS) drawCamFeatures(id); }, 1000);

  // -- dynamic segmentation overlay (nodes/dynamic_segment.py, 2026-11-20) ---------------------
  // The Seg toggle, built like Features: /<id>/dynamic_seg/overlay is subscribed only while it
  // is on, and the node builds the payload only while someone subscribes. The mask comes as
  // run lengths over a 4x-pooled grid (a few KB, not a second image stream).
  const SEG_TTL_MS = 1500, SEG_FILL = [255, 79, 216, 110], SEG_LINE = "#ff4fd8";
  function setCamSeg(id, on) {
    const c = camFor(id);
    if (c.segOn === on) return;
    c.segOn = on;
    const b = c.el.querySelector("[data-cam-seg]");
    b.classList.toggle("on", on);
    b.setAttribute("aria-pressed", String(on));
    if (c.segSub) { c.segSub.unsubscribe(); c.segSub = null; }
    c.segData = null;
    if (on) {
      c.segSub = topic(`/${id}/dynamic_seg/overlay`, "std_msgs/String", { throttle_rate: 100, queue_length: 1 });
      c.segSub.subscribe((msg) => {
        try { c.segData = JSON.parse(msg.data); } catch (e) { return; }
        c.segAt = performance.now();
        drawCamSeg(id);
      });
    }
    drawCamSeg(id);
  }
  function segMaskCanvas(p) {
    const cv = document.createElement("canvas");
    cv.width = p.mw; cv.height = p.mh;
    const g = cv.getContext("2d"), img = g.createImageData(p.mw, p.mh), d = img.data;
    let i = 0, on = false;
    for (const run of p.runs) {
      if (on) for (let k = i; k < i + run; k++) { const o = k * 4; d[o] = SEG_FILL[0]; d[o + 1] = SEG_FILL[1]; d[o + 2] = SEG_FILL[2]; d[o + 3] = SEG_FILL[3]; }
      i += run; on = !on;
    }
    g.putImageData(img, 0, 0);
    return cv;
  }
  // Same cover-crop inversion as drawCamFeatures: the picture is `background-size: cover`.
  function drawCamSeg(id) {
    const c = cams.get(id);
    if (!c) return;
    const cv = c.seg, w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    if (cv.width !== w) cv.width = w;
    if (cv.height !== h) cv.height = h;
    const g = cv.getContext("2d");
    g.clearRect(0, 0, w, h);
    if (!c.segOn) { c.segStat.textContent = ""; return; }
    const p = c.segData, fresh = p && performance.now() - c.segAt < SEG_TTL_MS;
    if (!fresh || !p.w || !p.h) { c.segStat.textContent = "Waiting for segmentation (dynamic_seg on?)"; return; }
    const ms = typeof p.latency_ms === "number" ? ` · ${Math.round(p.latency_ms)} ms` : "";
    c.segStat.textContent = `${p.masked.length} masked · ${p.dets.length} detected · ${p.tracks} tracked${ms}`;
    const pic = c.pics.rgb.offsetWidth ? c.pics.rgb : c.pics.depth;
    const pw = pic.offsetWidth, ph = pic.offsetHeight;
    const k = Math.max(pw / p.w, ph / p.h), ox = pic.offsetLeft + (pw - p.w * k) / 2, oy = pic.offsetTop + (ph - p.h * k) / 2;
    g.save(); g.beginPath(); g.rect(pic.offsetLeft, pic.offsetTop, pw, ph); g.clip();
    // one grid cell is `stride` image pixels (the last row/column may hang past the frame: clipped)
    const cell = p.stride || 4;
    if (p.runs.length > 1) g.drawImage(segMaskCanvas(p), ox, oy, p.mw * cell * k, p.mh * cell * k);
    const label = (txt, x, y, col) => {
      g.font = "600 11px system-ui, sans-serif";
      const tw = g.measureText(txt).width;
      g.fillStyle = "rgba(10,12,16,.75)"; g.fillRect(x, y - 14, tw + 8, 15);
      g.fillStyle = col; g.fillText(txt, x + 4, y - 3);
    };
    // what the detector saw (dashed), then what was masked and why (solid, on top)
    g.setLineDash([5, 4]); g.lineWidth = 1.5; g.strokeStyle = "rgba(255,255,255,.8)";
    for (const d of p.dets) {
      const [x0, y0, x1, y1] = d.bbox;
      g.strokeRect(ox + x0 * k, oy + y0 * k, (x1 - x0) * k, (y1 - y0) * k);
    }
    g.setLineDash([]); g.lineWidth = 2; g.strokeStyle = SEG_LINE;
    for (const m of p.masked) {
      const [x0, y0, x1, y1] = m.bbox;
      g.strokeRect(ox + x0 * k, oy + y0 * k, (x1 - x0) * k, (y1 - y0) * k);
      label(`${m.cls || m.reason}${m.cls && m.reason !== "always" ? ` · ${m.reason}` : ""}`, ox + x0 * k, oy + y0 * k, "#fff");
    }
    for (const d of p.dets) if (!p.masked.some((m) => m.cls === d.cls && Math.abs(m.bbox[0] - d.bbox[0]) < 20)) {
      label(`${d.cls} ${d.score.toFixed(2)}`, ox + d.bbox[0] * k, oy + d.bbox[3] * k + 14, "#d7dde3");
    }
    g.restore();
  }
  setInterval(() => { for (const [id, c] of cams) if (c.segOn && c.segData && performance.now() - c.segAt > SEG_TTL_MS) drawCamSeg(id); }, 1000);

  function syncCamButtons(c) {
    for (const b of c.el.querySelectorAll("[data-cam-mode]")) b.classList.toggle("on", b.dataset.camMode === c.mode);
    c.el.dataset.view = c.mode;
  }
  function setCamMode(id, mode) {
    const c = camFor(id);
    if (c.mode === mode) return;
    c.mode = mode; camDefault = mode;
    try { localStorage.setItem("sortbots.camMode", mode); } catch (e) { /* this tab only */ }
    syncCamButtons(c);
    startCam(id);
  }
  // A real robot Nav2 is driving (a task leg, a direct goal, the explorer): the camera polls every
  // CAM_DRIVE_MS, not 400 ms, and the depth feed waits. Each snapshot is web_video_server encoding
  // a JPEG on the Orin (and depth_colorizer colouring a frame for depth), CPU that Nav2's
  // controller and localization were short of mid-drive (2026-12-14).
  const CAM_DRIVE_MS = 2000;
  const DRIVE_STATES = ["NAV_TO_PICKUP", "NAV_TO_DROPOFF", "NAV_TO_GOAL"];
  function camDriving(id) {
    const r = robots.get(id), now = performance.now();
    if (!r || platform !== "real") return false;
    return (!!r.task && DRIVE_STATES.includes(r.task.state) && now - r.taskAt < EXPLORE_TTL_MS * 4)
      || (!!r.nav && !r.nav.done)
      || (!!r.explore && r.explore.state === "exploring" && now - r.exploreAt < EXPLORE_TTL_MS);
  }
  function startCam(id) {
    stopCam(id);
    const c = camFor(id), token = c.token;
    for (const feed of feedsOf(c.mode)) {
      const pic = c.pics[feed], msg = pic.querySelector(".msg"), label = CAM_LABEL[feed];
      const tick = () => {
        if (token !== c.token) return;
        if (feed === "depth" && camDriving(id)) {
          pic.style.backgroundImage = "";
          msg.textContent = "Depth paused while driving";
          c.timers[feed] = setTimeout(tick, CAM_DRIVE_MS);
          return;
        }
        const probe = new Image();
        probe.onload = () => {
          if (token !== c.token) return;
          pic.style.backgroundImage = `url(${probe.src})`;
          msg.textContent = "";
          c.timers[feed] = setTimeout(tick, camDriving(id) ? CAM_DRIVE_MS : 400);
        };
        probe.onerror = () => {
          if (token !== c.token) return;
          pic.style.backgroundImage = "";
          msg.textContent = `No ${label} feed`;
          c.timers[feed] = setTimeout(tick, 3000);
        };
        probe.src = snapshotUrl(`/${id}/${CAM_TOPIC[feed]}`);
      };
      pic.style.backgroundImage = ""; msg.textContent = `Connecting to ${label}…`;
      tick();
    }
  }
  function stopCam(id) { const c = cams.get(id); if (c) { c.token++; Object.values(c.timers).forEach(clearTimeout); } }

  function refreshSelection() {
    lastFleetSig = "";
    renderFleet();
    setTool(tool);
    dirty = true;
  }
  function openRobot(id) {
    const fresh = !open.has(id);
    open.add(id); selected = id;
    if (fresh) startCam(id);
    refreshSelection();
  }
  // A robot's card opens by itself the first time it comes online in a run; closed after
  // that, it stays closed. Control stays with whichever robot already has it.
  const autoOpened = new Set();
  function autoOpenCards() {
    if (window.__noAutoOpen) return; // the operator tests drive the cards by hand
    for (const r of robots.values()) {
      if (!online(r) || autoOpened.has(r.id)) continue;
      autoOpened.add(r.id);
      const keep = selected;
      openRobot(r.id);
      if (keep !== null && keep !== r.id) { selected = keep; refreshSelection(); }
    }
  }
  function closeRobot(id) {
    open.delete(id); stopCam(id); setCamFeatures(id, false); setCamSeg(id, false);
    if (selected === id) selected = [...open].pop() ?? null; // control falls to the newest still open
    refreshSelection();
  }
  // select(id) opens id's card and gives it control; select(null) closes every card.
  function select(id) {
    if (id === null) { for (const x of [...open]) closeRobot(x); selected = null; refreshSelection(); }
    else openRobot(id);
  }

  // -- commands --------------------------------------------------------------------------------

  const mapPose = (x, y, yaw) => ({
    header: { frame_id: "map" },
    pose: { position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
  });
  let navSeq = 0;

  function sendNav(id, x, y, yaw, label) {
    const r = robots.get(id);
    if (!r) return;
    // navigate_to_pose is single-goal: an explorer still issuing its own goals would
    // preempt ours and score the abort as a failed frontier (app.js, 2026-08-02).
    if (r.explore && r.explore.state === "exploring" && performance.now() - r.exploreAt < EXPLORE_TTL_MS) {
      publishString(`/${id}/explore_cmd`, "stop");
    }
    const goalId = `sortbots_op_${Date.now()}_${navSeq++}`;
    const action = `/${id}/navigate_to_pose`;
    rosFor(action).callOnConnection({ op: "send_action_goal", id: goalId, action, action_type: "nav2_msgs/action/NavigateToPose", args: { pose: mapPose(x, y, yaw) } });
    r.nav = { id: goalId, action, label, state: "accepted", done: false, afterStamp: r.seenStamp.navigate_to_pose ?? -1, at: performance.now() };
    toast(`${nameOf(id)} is on its way to ${label}`);
    lastFleetSig = ""; renderFleet();
  }

  // Cancel EVERY goal on the action server (all-zero goal id + zero stamp is the ROS 2
  // "cancel all" request), so a task_manager goal stops too, not just ours.
  function cancelGoals(id) {
    for (const action of ["navigate_to_pose", "follow_waypoints"]) {
      new ROSLIB.Service({ ros: rosFor(`/${id}/`), name: `/${id}/${action}/_action/cancel_goal`, serviceType: "action_msgs/srv/CancelGoal" })
        .callService(new ROSLIB.ServiceRequest({ goal_info: { goal_id: { uuid: new Array(16).fill(0) }, stamp: { sec: 0, nanosec: 0 } } }), () => {}, () => {});
    }
    publish(`/${id}/cmd_vel`, "geometry_msgs/Twist", { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
    const r = robots.get(id);
    if (r && r.nav && !r.nav.done) { r.nav.done = true; r.nav.state = "cancelled"; }
  }
  function stopRobot(id) {
    publishString(`/${id}/explore_cmd`, "stop");
    cancelGoals(id);
    lastFleetSig = ""; renderFleet();
  }

  // -- teleport (sim only) ----------------------------------------------------------------------
  // For setting a scene up: Isaac moves the robot instantly (scripts/spawn_warehouse.py,
  // /sim/teleport). The target goes out in the map frame, which in the sim is Isaac's
  // world frame (map_merge anchors each robot's map at its spawn). Odometry there is
  // the base's true pose, so localization just follows.
  // The robot is stopped first: a goal or the explorer would otherwise drive it straight
  // back off the spot (and a fleet task it held fails and goes back to the auction).
  const TP_CLEAR_M = 0.25; // robot base radius-ish: no landing on a shelf
  function occupiedAt(x, y) {
    if (!lastMap || !lastMap.info) return false;
    const { width: w, height: h, resolution: res, origin } = lastMap.info;
    const c0 = Math.floor((x - origin.position.x) / res), r0 = Math.floor((y - origin.position.y) / res);
    const k = Math.ceil(TP_CLEAR_M / res);
    for (let dr = -k; dr <= k; dr++) for (let dc = -k; dc <= k; dc++) {
      if ((dr * dr + dc * dc) * res * res > TP_CLEAR_M * TP_CLEAR_M) continue;
      const r = r0 + dr, c = c0 + dc;
      if (r >= 0 && r < h && c >= 0 && c < w && lastMap.data[r * w + c] >= 65) return true;
    }
    return false;
  }
  function teleport(id, x, y, yaw, label) {
    const r = robots.get(id);
    if (!r || !r.pose) return;
    if (occupiedAt(x, y)) return toast("That spot is occupied on the map");
    stopRobot(id);
    publishString("/sim/teleport", JSON.stringify({ robot: id, x, y, yaw }));
    toast(`${nameOf(id)} teleported to ${label}`);
  }

  // Set pose: a lost real robot's starting guess, to RTAB-Map's own /<id>/initialpose (the same
  // topic RViz's 2D Pose Estimate uses). In localization mode it takes the guess as the robot's
  // map pose and looks for its next match among the keyframes near there, so it neither has
  // to be driven around until a view happens to match nor can it lock onto a look-alike table
  // across the room (seh3040, 2026-12-08: 20-inlier matches did, and every right one after was
  // rejected). loc_status counts the set pose as localized, flagged "(set)" until a real match
  // (nodes/loc_status.py): a set pose that only seeded the search left a task waiting for a
  // match that a changed scene never gave (2026-12-08).
  // The world `map` and <id>/map are the same frame on a single real robot (map_anchors gives
  // identity; checked live 2026-12-08), so the clicked point goes in as it is.
  let poseDrag = null; // {x, y, yaw} while a Set pose drag is out
  const POSE_SD_M = 0.5, POSE_SD_RAD = 15 * Math.PI / 180;
  function setPose(x, y, yaw, label) {
    const id = selected && robots.has(selected) ? selected : robots.size === 1 ? [...robots.keys()][0] : null;
    if (!id) return toast("Select the robot first (click it on the map)");
    const cov = new Array(36).fill(0);
    cov[0] = cov[7] = POSE_SD_M ** 2; cov[35] = POSE_SD_RAD ** 2;
    publish(`/${id}/initialpose`, "geometry_msgs/PoseWithCovarianceStamped", {
      header: { frame_id: `${id}/map` },
      pose: { pose: { position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } }, covariance: cov },
    });
    setTool("select");
    toast(`${nameOf(id)}: pose set at ${label}; localizing from there`);
  }

  // The Set pose being dragged: where the robot stands, and the way it faces.
  function drawPoseDrag() {
    if (!poseDrag) return;
    const [a, b] = toPx(poseDrag.x, poseDrag.y), yaw = -(poseDrag.yaw + view.rot);
    ctx.strokeStyle = palette.ink; ctx.fillStyle = palette.ink; ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(a, b, 12, 0, 7); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(a + Math.cos(yaw) * 30, b + Math.sin(yaw) * 30); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(a + Math.cos(yaw) * 36, b + Math.sin(yaw) * 36);
    ctx.lineTo(a + Math.cos(yaw) * 26 + Math.cos(yaw + Math.PI / 2) * 6, b + Math.sin(yaw) * 26 + Math.sin(yaw + Math.PI / 2) * 6);
    ctx.lineTo(a + Math.cos(yaw) * 26 - Math.cos(yaw + Math.PI / 2) * 6, b + Math.sin(yaw) * 26 - Math.sin(yaw + Math.PI / 2) * 6);
    ctx.fill();
    ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
    ctx.fillText("Robot is here", a, b + 26);
  }

  // Is an explorer there to hear explore_cmd? It heartbeats explore_status every ~3 s even idle
  // (nodes/explorer.py _tick). On the real robot it runs only with --nav (run_robot.sh
  // explore:=$NAV), and of those only real_explore maps (real_nav localizes): in real_map_lite Explore published "start" to no subscriber and nothing
  // happened, with nothing on the page to say why (2026-12-08). Disabled, it says why.
  const explorerUp = (r) => performance.now() - r.exploreAt < EXPLORE_TTL_MS;
  const NO_EXPLORER_TIP = "No explorer in this run. On the real robot it comes with navigation: "
    + "start \"Real robot \u2014 autonomous explore, fresh map\" (real_explore) from Session to explore.";
  function toggleExplore(id) {
    const r = robots.get(id);
    const exploring = r && r.explore && r.explore.state === "exploring" && performance.now() - r.exploreAt < EXPLORE_TTL_MS;
    if (!exploring && !(r && explorerUp(r))) return toast(NO_EXPLORER_TIP);
    publishString(`/${id}/explore_cmd`, exploring ? "stop" : "start");
  }

  // Guide exploring: the explorer's own steering hint (/<id>/explore_hint, nodes/explorer.py
  // _on_hint), not a Nav2 goal. A goal sent while exploring is preempted by the explorer's
  // next one a second later; the hint makes frontiers near the clicked area win, so the robot
  // goes that way and still picks reachable goals there itself. Asked for 2026-12-08: the robot
  // kept to the disc its first spin had mapped and never found the corridors beyond it.
  // A hint sent to an idle explorer is only queued (explorer.py), so sending "start" after it
  // is safe in either arrival order.
  const STEER_RADIUS_M = 4.0; // explorer.yaml steer_radius_m: the area counts as done when nothing within it is unknown
  function guideTarget() {
    return selected && robots.has(selected) ? selected : robots.size === 1 ? [...robots.keys()][0] : null;
  }
  function guideExplore(x, y, append) {
    const id = guideTarget();
    if (!id) return toast("Select the robot first (click it on the map)");
    const r = robots.get(id);
    if (!explorerUp(r)) return toast(NO_EXPLORER_TIP);
    publishString(`/${id}/explore_hint`, JSON.stringify(append ? { x, y, append: true } : { x, y }));
    const exploring = r.explore && r.explore.state === "exploring";
    if (!exploring) publishString(`/${id}/explore_cmd`, "start");
    toast(`${nameOf(id)}: ${append ? "queued" : "exploring toward"} (${x.toFixed(1)}, ${y.toFixed(1)})${exploring ? "" : "; exploring started"}`);
    if (!append) setTool("select");
  }
  function clearGuide(id) {
    publishString(`/${id}/explore_hint`, "{}");
    toast(`${nameOf(id)}: guidance cleared, exploring on its own`);
  }
  // The steering a fresh explore_status reports, head first: [{id, x, y, i}].
  function steerPoints() {
    const out = [];
    for (const r of robots.values()) {
      if (!explorerUp(r) || !r.explore || !Array.isArray(r.explore.steer_queue)) continue;
      r.explore.steer_queue.forEach((q, i) => out.push({ id: r.id, x: q.x, y: q.y, i }));
    }
    return out;
  }
  const steerAt = (px, py) => steerPoints().find((s) => {
    const [a, c] = toPx(s.x, s.y);
    return Math.hypot(a - px, c - py) < 14;
  });
  // Target rings in the robot's colour: the area being worked solid with its 4 m radius
  // faint, queued ones dashed and numbered.
  function drawSteer() {
    for (const s of steerPoints()) {
      const r = robots.get(s.id), [a, b] = toPx(s.x, s.y);
      const [ea, eb] = toPx(s.x + STEER_RADIUS_M, s.y), rad = Math.hypot(ea - a, eb - b);
      ctx.strokeStyle = r.color; ctx.fillStyle = r.color; ctx.lineWidth = 2;
      if (s.i === 0) {
        ctx.globalAlpha = 0.25; ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.arc(a, b, rad, 0, 7); ctx.stroke();
        ctx.globalAlpha = 1; ctx.setLineDash([]);
      } else ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.arc(a, b, 10, 0, 7); ctx.stroke();
      ctx.beginPath(); ctx.arc(a, b, 4, 0, 7); ctx.stroke();
      ctx.setLineDash([]);
      ctx.font = '600 11px "IBM Plex Sans", system-ui, sans-serif'; ctx.textAlign = "center";
      ctx.fillText(s.i === 0 ? "Explore here" : `then ${s.i + 1}`, a, b - 15);
    }
  }

  // -- which branch is served (serve.py /api/version) --------------------------------------------
  // The site is whatever is checked out on the host (scripts/console_service.sh keeps it up),
  // so a teammate switching branches there changes what everyone sees. Show it. Amber when
  // the console's server code predates the checkout: page files are live, Python isn't.
  async function loadVersion() {
    let v;
    try { const r = await fetch("/api/version"); if (!r.ok) return; v = await r.json(); } catch (e) { return; }
    const el = $("#build");
    if (!v.branch) { el.hidden = true; return; }
    el.hidden = false;
    // Last path part only (andre/sim-view -> sim-view): the header has no room for more,
    // and the tooltip carries the full name.
    el.textContent = `\u2387 ${v.branch.split("/").pop()}${v.dirty ? " *" : ""}`;
    el.classList.toggle("stale", !!v.restart_needed);
    const lines = [`Branch ${v.branch} @ ${v.commit}${v.dirty ? ", with uncommitted changes" : ""}`];
    if (v.restart_needed) {
      lines.push(`The console was started on ${v.started.branch} @ ${v.started.commit}: the page is current, the server code isn't.`,
                 "Restart it to catch up: systemctl --user restart sortbots-console");
    } else lines.push("This is what the site is running.");
    el.title = lines.join("\n");
  }

  // -- sim or real, and the other consoles (serve.py /api/consoles) ---------------------------------
  // One console per backend: the Jetson's serves the real robot, a desktop's the Isaac sim.
  // The chip says which this page is driving, so a drive pad press is never a surprise, and
  // its menu jumps to the other consoles (configs/consoles.yaml).
  let consoles = [];
  async function loadConsoles() {
    let body;
    try { const r = await fetch("/api/consoles"); if (!r.ok) return; body = await r.json(); } catch (e) { return; }
    const chip = $("#platform-chip"), plat = body.platform;
    if (plat !== "sim" && plat !== "real") { chip.hidden = true; return; }
    consoles = body.consoles || [];
    chip.hidden = false;
    chip.dataset.platform = plat;
    $("#estop-latch").hidden = plat !== "real";
    $("#power-box").hidden = plat !== "real";
    $("#platform-label").textContent = plat === "real" ? "REAL" : "SIM";
    chip.title = plat === "real" ? "Driving the real robot (this console runs on the robot)" : "Driving the Isaac simulation";
    const here = location.host;
    const list = $("#platform-list");
    list.replaceChildren();
    // Grouped since there are two real robots (2026-12-03): Workers (map, navigate, pick) and
    // Support (configs/robots.yaml role), then the sims. A real console with no role is a worker.
    const section = (c) => c.platform === "sim" ? "sim" : (c.role === "support" ? "support" : "worker");
    const GROUPS = [["worker", "Workers"], ["support", "Support"], ["sim", "Simulation"]];
    const ordered = GROUPS.flatMap(([key]) => consoles.filter((c) => section(c) === key));
    let lastGroup = null;
    for (const c of ordered) {
      if (section(c) !== lastGroup) {
        lastGroup = section(c);
        const head = document.createElement("li");
        head.className = "group";
        head.dataset.group = lastGroup;
        head.textContent = GROUPS.find(([key]) => key === lastGroup)[1];
        list.appendChild(head);
      }
      const li = document.createElement("li");
      let cur = false;
      try { cur = new URL(c.url, location.href).host === here; } catch (e) { /* bad url: listed, not marked */ }
      const a = document.createElement(cur ? "span" : "a");
      if (!cur) a.href = c.url;
      a.className = "console" + (cur ? " here" : "");
      a.dataset.platform = c.platform;
      if (c.platform === "real") a.dataset.role = section(c);
      a.innerHTML = `<b></b><span class="name"></span><span class="url"></span>`;
      a.querySelector("b").textContent = c.platform === "real" ? "REAL" : "SIM";
      a.querySelector(".name").textContent = c.name + (cur ? " (this page)" : "");
      a.querySelector(".url").textContent = c.url;
      li.appendChild(a);
      list.appendChild(li);
    }
    $("#platform-none").hidden = consoles.some((c) => { try { return new URL(c.url, location.href).host !== here; } catch (e) { return false; } });
  }
  // Power off (REAL): serve.py drops a request the host acts on (jetson_host_setup.sh step 10).
  function powerMsg(text, bad) { const m = $("#power-msg"); m.textContent = text; m.hidden = !text; m.classList.toggle("bad", !!bad); }
  $("#power-off").addEventListener("click", async (e) => {
    e.stopPropagation();
    const b = e.currentTarget;
    if (!armConfirm(b, "Power off the Jetson", "Power off? Click again")) return powerMsg("The robot stack stops and the Jetson shuts down. Click again to power off.");
    b.disabled = true;
    try {
      const res = await fetch("/api/robot/poweroff", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" });
      const out = await res.json().catch(() => ({}));
      if (!res.ok) throw new Error(out.error || res.statusText);
      powerMsg("Shutting down. Switch the battery off once the fan stops (about 20 s).");
      pollSession();
    } catch (err) {
      b.disabled = false;
      powerMsg(`Couldn't power off: ${err.message}`, true);
    }
  });
  $("#platform-chip").addEventListener("click", (e) => {
    e.stopPropagation();
    const pop = $("#platform-pop");
    pop.hidden = !pop.hidden;
    $("#platform-chip").setAttribute("aria-expanded", String(!pop.hidden));
  });
  document.addEventListener("click", (e) => {
    const pop = $("#platform-pop");
    if (!pop.hidden && !pop.contains(e.target)) { pop.hidden = true; $("#platform-chip").setAttribute("aria-expanded", "false"); }
  });

  // -- the live map: save / load / clear without a restart ------------------------------------------
  // serve.py's /api/map/{save,load,clear}: RTAB-Map's backup, load_database (on a COPY of the
  // library file) and reset + reset_odom. Load and Clear throw away whatever wasn't saved, so
  // both take a second click within CONFIRM_MS.
  const MAPS_CONFIRM_MS = 4000;
  const mapsRobot = () => (selected && robots.has(selected) ? selected : "robot_0");
  const mapsLive = () => !!(session && session.state === "running" && !session.read_only);
  function mapsMsg(text, bad) { const m = $("#maps-msg"); m.textContent = text || ""; m.hidden = !text; m.classList.toggle("bad", !!bad); }
  function syncMapsBtn() { $("#maps-btn").hidden = !mapsLive(); if (!mapsLive()) $("#maps-pop").hidden = true; }
  function armConfirm(btn, label, armedLabel) {
    // First click arms (the label asks), a second within MAPS_CONFIRM_MS returns true.
    if (btn.dataset.armed) { clearTimeout(btn._t); delete btn.dataset.armed; btn.textContent = label; return true; }
    btn.dataset.armed = "1"; btn.textContent = armedLabel;
    btn._t = setTimeout(() => { delete btn.dataset.armed; btn.textContent = label; }, MAPS_CONFIRM_MS);
    return false;
  }
  async function mapsCall(url, body, busyText) {
    mapsMsg(busyText);
    for (const b of $("#maps-pop").querySelectorAll("button")) b.disabled = true;
    try {
      const res = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
      const out = await res.json().catch(() => ({}));
      if (!res.ok) throw new Error(out.error || res.statusText);
      return out;
    } catch (e) {
      mapsMsg(`Failed: ${e.message}`, true);
      return null;
    } finally {
      for (const b of $("#maps-pop").querySelectorAll("button")) b.disabled = false;
    }
  }
  // Extend (mapping) or Localize only, live (serve.py /api/map/mode -> RTAB-Map's set_mode_*).
  // Never switched in this session: whatever the scenario started it in.
  let mapsMode = "mapping";
  function showMapsMode() {
    for (const b of $("#maps-mode").querySelectorAll("[data-mode]")) b.classList.toggle("active", b.dataset.mode === mapsMode);
  }
  async function fetchMapsMode() {
    let m = null;
    try { m = (await (await fetch(`/api/map/mode?robot_id=${encodeURIComponent(mapsRobot())}`)).json()).mode; } catch (e) { /* fall back */ }
    mapsMode = m || (session && session.run && session.run.localize ? "localize" : "mapping");
    showMapsMode();
  }
  for (const b of document.querySelectorAll("#maps-mode [data-mode]")) b.addEventListener("click", async (e) => {
    e.stopPropagation();
    if (b.dataset.mode === mapsMode) return;
    const out = await mapsCall("/api/map/mode", { mode: b.dataset.mode, robot_id: mapsRobot() },
      b.dataset.mode === "localize" ? "Switching to localize only…" : "Switching to mapping…");
    if (!out) return;
    mapsMode = out.mode; showMapsMode();
    mapsMsg(mapsMode === "localize" ? "Localize only: the map is used as it is and never changes." : "Mapping: the map grows as the robot drives.");
    toast(mapsMode === "localize" ? "Map: localize only" : "Map: extending");
  });
  async function refreshMaps() {
    fetchMapsMode();
    const loaded = session && session.map_name;
    $("#maps-current").textContent = loaded ? `· loaded from ${loaded}` : "· not saved yet";
    const name = $("#maps-name");
    if (!name.value) {
      const d = new Date(), p2 = (n) => String(n).padStart(2, "0");
      name.value = loaded || `map-${d.getFullYear()}${p2(d.getMonth() + 1)}${p2(d.getDate())}-${p2(d.getHours())}${p2(d.getMinutes())}`;
    }
    let maps = [];
    try { maps = (await (await fetch("/api/maps")).json()).maps || []; } catch (e) { /* list stays empty */ }
    const list = $("#maps-list");
    list.innerHTML = maps.map((m) => {
      const area = m.coverage && m.coverage.known_m2 != null ? `${Math.round(m.coverage.known_m2)} m²` : "";
      const when = (m.updated || m.created || "").slice(0, 10);
      return `<li><span class="nm" title="${esc(m.description || m.title || m.name)}">${esc(m.name)}</span><span class="sub">${esc([area, when].filter(Boolean).join(" · "))}</span><button class="btn small" type="button" data-load="${esc(m.name)}">Load</button></li>`;
    }).join("");
    $("#maps-empty").hidden = maps.length > 0;
    for (const b of list.querySelectorAll("[data-load]")) b.addEventListener("click", async (e) => {
      e.stopPropagation();
      if (!armConfirm(b, "Load", "Replace live map?")) return mapsMsg("Loading replaces the live map: anything not saved is lost. Click again to load.");
      // Loaded in whichever mode the toggle shows: Extend keeps adding to it, Localize only uses it as is.
      const out = await mapsCall("/api/map/load", { name: b.dataset.load, robot_id: mapsRobot(), mode: mapsMode }, `Loading ${b.dataset.load}…`);
      if (out) {
        mapsMsg(`Loaded ${b.dataset.load} (${mapsMode === "localize" ? "localize only" : "extending it"}). Point the camera at somewhere it has seen and the robot snaps into the map.`);
        toast(`Map ${b.dataset.load} loaded`); pollSession();
      }
    });
  }
  $("#maps-btn").addEventListener("click", (e) => {
    e.stopPropagation();
    const pop = $("#maps-pop");
    pop.hidden = !pop.hidden;
    $("#maps-btn").setAttribute("aria-expanded", String(!pop.hidden));
    if (!pop.hidden) { mapsMsg(""); $("#maps-name").value = ""; refreshMaps(); }
  });
  document.addEventListener("click", (e) => {
    const pop = $("#maps-pop");
    if (!pop.hidden && !pop.contains(e.target) && e.target.id !== "maps-btn") { pop.hidden = true; $("#maps-btn").setAttribute("aria-expanded", "false"); }
  });

  // -- Boxes: the packages Pick knows (serve.py /api/packages -> configs/packages.yaml) ----------
  // Before 2026-11-29 a new box meant editing head_cam.py. The operator measures with a ruler on
  // the top face: the marker's top-edge midpoint is R mm right and A mm above the magnet disc's
  // centre, so the form takes exactly those two numbers and box_registry converts. One box per
  // POST (serve.py validates the whole registry and refuses an id used twice); the pick re-reads
  // the file at the start of every pick (head_cam.refresh_packages), so no restart.
  const boxesPop = $("#boxes-pop"), boxesForm = $("#boxes-form");
  let boxesList = [], boxesEditing = null;   // null: the form adds; an id: it edits that box
  function boxesMsg(text, bad) { const m = $("#boxes-msg"); m.textContent = text || ""; m.hidden = !text; m.classList.toggle("bad", !!bad); }
  const fmtMm = (v) => String(Math.round(v * 100) / 100);
  function renderBoxes() {
    const ul = $("#boxes-list");
    ul.replaceChildren(...boxesList.map((b) => {
      const li = document.createElement("li");
      li.dataset.box = b.id;
      li.classList.toggle("editing", boxesEditing === b.id);
      li.innerHTML = `<span class="nm"><b></b><span></span></span><span class="sub"></span><button class="btn small" type="button" data-box-edit>Edit</button><button class="btn small stop" type="button" data-box-del>Delete</button>`;
      li.querySelector(".nm b").textContent = `box ${b.id}`;
      li.querySelector(".nm span").textContent = b.label || "";
      li.querySelector(".sub").textContent = `${fmtMm(b.right_mm)} R · ${fmtMm(b.above_mm)} up` + (b.height_mm != null ? ` · ${fmtMm(b.height_mm)} tall` : "") + (b.locators.length ? ` · loc ${b.locators.join(", ")}` : "");
      li.querySelector(".sub").title = `marker ${fmtMm(b.right_mm)} mm right of and ${fmtMm(b.above_mm)} mm above the magnet centre` + (b.locators.length ? `; locator markers ${b.locators.join(", ")}` : "");
      return li;
    }));
    if (!boxesList.length) { const li = document.createElement("li"); li.className = "sub"; li.textContent = "No boxes: Pick finds nothing until one is added."; ul.append(li); }
  }
  function boxesFill(b) {
    boxesEditing = b ? b.id : null;
    const f = boxesForm.elements;
    f.id.value = b ? b.id : ""; f.label.value = b ? b.label : "";
    f.right_mm.value = b ? fmtMm(b.right_mm) : ""; f.above_mm.value = b ? fmtMm(b.above_mm) : "";
    f.locators.value = b ? b.locators.join(", ") : "";
    f.height_mm.value = b && b.height_mm != null ? fmtMm(b.height_mm) : "";
    for (const i of boxesForm.querySelectorAll("input")) i.removeAttribute("aria-invalid");
    $("#boxes-save").textContent = b ? `Save box ${b.id}` : "Add box";
    $("#boxes-cancel").hidden = !b;
    renderBoxes();
  }
  function boxesShow(out) {
    boxesList = Array.isArray(out.boxes) ? out.boxes : [];
    const p = $("#boxes-problem");
    // a missing or hand-broken file: the pick runs on the built-in boxes, which is what is listed
    p.textContent = out.problem ? `${out.problem}. Pick uses these built-in boxes.` : "";
    p.hidden = !out.problem;
    renderBoxes();
  }
  async function boxesCall(body) {
    const opts = body ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : undefined;
    const res = await fetch("/api/packages", opts);
    const out = await res.json().catch(() => ({}));
    if (!res.ok) throw new Error(out.error || res.statusText);
    return out;
  }
  async function openBoxes() {
    boxesPop.hidden = false;
    boxesMsg("");
    boxesFill(null);
    try { boxesShow(await boxesCall()); } catch (err) { boxesMsg(`Couldn't read the boxes: ${err.message}`, true); }
  }
  // The checks a ruler reading can fail, before a round trip; serve.py (box_registry.validate)
  // still decides, and its words (an id used twice, by which box) land in the same line.
  function boxesRead() {
    const f = boxesForm.elements, bad = (el, msg) => { el.setAttribute("aria-invalid", "true"); el.focus(); throw new Error(msg); };
    for (const i of boxesForm.querySelectorAll("input")) i.removeAttribute("aria-invalid");
    const id = f.id.value.trim();
    if (!/^\d+$/.test(id) || Number(id) > 49) bad(f.id, "Marker id: a whole number 0-49");
    const mm = (el, what) => {
      const v = el.value.trim(), n = Number(v);
      if (v === "" || !Number.isFinite(n)) bad(el, `${what}: a number of mm (negative = ${what === "mm right" ? "left" : "below"})`);
      if (Math.abs(n) > 150) bad(el, `${what}: within ±150 mm`);
      return n;
    };
    const right_mm = mm(f.right_mm, "mm right"), above_mm = mm(f.above_mm, "mm above");
    const locs = f.locators.value.split(/[\s,]+/).filter(Boolean);
    if (locs.some((x) => !/^\d+$/.test(x) || Number(x) > 49)) bad(f.locators, "Locator ids: whole numbers 0-49, comma separated");
    const hv = f.height_mm.value.trim();
    if (hv !== "" && (!Number.isFinite(Number(hv)) || Number(hv) < 10 || Number(hv) > 150)) bad(f.height_mm, "Height: 10-150 mm, or empty");
    return { id: Number(id), label: f.label.value.trim(), right_mm, above_mm, locators: locs.map(Number), ...(hv !== "" ? { height_mm: Number(hv) } : {}) };
  }
  boxesForm.addEventListener("submit", async (e) => {
    e.preventDefault();
    let box;
    try { box = boxesRead(); } catch (err) { return boxesMsg(err.message, true); }
    const was = boxesEditing;
    $("#boxes-save").disabled = true;
    try {
      boxesShow(await boxesCall({ op: "upsert", box, ...(was !== null ? { was } : {}) }));
      boxesFill(null);
      boxesMsg(was !== null ? `Box ${box.id} saved: it counts from the next Pick.` : `Box ${box.id} added: it counts from the next Pick.`);
    } catch (err) {
      boxesMsg(err.message, true);
    } finally {
      $("#boxes-save").disabled = false;
    }
  });
  $("#boxes-list").addEventListener("click", async (e) => {
    const li = e.target.closest("li[data-box]");
    if (!li) return;
    const b = boxesList.find((x) => String(x.id) === li.dataset.box);
    if (!b) return;
    if (e.target.closest("[data-box-edit]")) { boxesMsg(""); return boxesFill(b); }
    const del = e.target.closest("[data-box-del]");
    if (!del) return;
    if (!armConfirm(del, "Delete", "Delete?")) return boxesMsg(`Click Delete again to remove box ${b.id}: Pick stops looking for it.`);
    try {
      boxesShow(await boxesCall({ op: "delete", id: b.id }));
      if (boxesEditing === b.id) boxesFill(null);
      boxesMsg(`Box ${b.id} deleted.`);
    } catch (err) {
      boxesMsg(err.message, true);
    }
  });
  $("#boxes-cancel").addEventListener("click", () => { boxesFill(null); boxesMsg(""); });
  $("#boxes-close").addEventListener("click", () => { boxesPop.hidden = true; });
  // composedPath, not contains(e.target): Edit re-renders the list, so by the time the click
  // reaches the document its button is detached and would read as a click outside
  document.addEventListener("click", (e) => { if (!boxesPop.hidden && !e.composedPath().includes(boxesPop)) boxesPop.hidden = true; });
  boxesPop.addEventListener("keydown", (e) => { if (e.key === "Escape") { e.stopPropagation(); boxesPop.hidden = true; } });
  $("#maps-save").addEventListener("submit", async (e) => {
    e.preventDefault();
    const name = $("#maps-name").value.trim();
    if (!/^[a-z0-9][a-z0-9_-]{0,63}$/.test(name)) return mapsMsg("Name: lowercase letters, digits, - and _", true);
    // Blocking on the server: the grid off /map plus RTAB-Map's own backup of its database.
    const out = await mapsCall("/api/map/save", { name, robot_id: mapsRobot() }, `Saving ${name}… (tens of seconds)`);
    if (!out) return;
    const pending = out.db_state && out.db_state !== "complete";
    mapsMsg(pending ? `Saved ${name}: the grid is in, the pose graph is still pending (it completes on the next stop).` : `Saved ${name}.`);
    toast(`Map saved as ${name}`);
    refreshMaps();
  });
  $("#maps-clear").addEventListener("click", async (e) => {
    e.stopPropagation();
    const b = e.currentTarget;
    if (!armConfirm(b, "Clear map", "Wipe it? Click again")) return mapsMsg("Clearing wipes the live map and restarts at the origin: anything not saved is lost.");
    const out = await mapsCall("/api/map/clear", { robot_id: mapsRobot() }, "Clearing…");
    if (out) { mapsMsg("Cleared: mapping starts over from here."); toast("Map cleared"); }
  });

  // -- gateway pin (comms overlay) -------------------------------------------------------------------
  // Where the fleet's gateway / access point stands, per platform (serve.py:
  // data/comms_gateway.json). Not a waypoint: nothing drives there.
  // -- Drop tool (2026-11-28) ------------------------------------------------------------------
  // Set the package the selected robot carries down on a table the operator points at: no
  // marker at a drop station, the robot finds a free spot on that surface class in depth.
  // The classes are the segmenter's surface_classes; ["table"] whenever serve.py can't say.
  async function loadSurfaceClasses() {
    try {
      const body = await (await fetch("/api/surface_classes")).json();
      const c = Array.isArray(body.classes) ? body.classes.filter((x) => typeof x === "string" && x) : [];
      surfaceClasses = c.length ? c : ["table"];
    } catch (e) { surfaceClasses = ["table"]; }
    const keep = $("#drop-cls").value;
    $("#drop-cls").innerHTML = surfaceClasses.map((c) => `<option>${esc(c)}</option>`).join("");
    if (surfaceClasses.includes(keep)) $("#drop-cls").value = keep;
    // One class is no choice: keep the select (its value goes in the task), hide the row.
    $("#drop-cls").closest("label").hidden = surfaceClasses.length < 2;
  }
  function openDropPop(x, y, px, py) {
    if (!selected) return toast("Select the robot carrying the package first, then click where to drop it");
    dropAt = { x, y }; dirty = true;
    const pop = $("#drop-pop"), st = $("#stage").getBoundingClientRect(), cr = canvas.getBoundingClientRect();
    $("#drop-at").textContent = `(${x.toFixed(1)}, ${y.toFixed(1)})`;
    $("#drop-who").textContent = `${nameOf(selected)} drives there and sets its package down on a free spot.`;
    pop.hidden = false;
    // Beside the pin, kept inside the stage so a click near an edge doesn't push it off.
    const ox = cr.left - st.left, oy = cr.top - st.top;
    pop.style.left = `${Math.max(8, Math.min(st.width - pop.offsetWidth - 8, ox + px + 14))}px`;
    pop.style.top = `${Math.max(8, Math.min(st.height - pop.offsetHeight - 8, oy + py + 14))}px`;
    $("#drop-cls").focus();
  }
  function closeDropPop() {
    if (!dropAt && $("#drop-pop").hidden) return;
    dropAt = null; $("#drop-pop").hidden = true; dirty = true;
  }
  $("#drop-cancel").addEventListener("click", closeDropPop);
  $("#drop-go").addEventListener("click", () => {
    if (!dropAt) return;
    if (!selected) { closeDropPop(); return toast("Select the robot carrying the package first"); }
    const drop = { x: +dropAt.x.toFixed(3), y: +dropAt.y.toFixed(3), cls: $("#drop-cls").value || surfaceClasses[0] };
    const who = queueTask({ drop }, selected);
    // Back to Drive: a robot carries one package, so a second click is never another drop.
    setTool("select"); renderTasks();
    toast(`Drop on ${drop.cls} queued for ${nameOf(who)}`);
  });
  // The 3D view's Reconstruction mode (operator_droppoint.js) sends the same drop task from a
  // clicked surface; this is all of the operator view it needs.
  const dropOps = {
    selected: () => selected,
    nameOf,
    colorOf: (id) => (robots.get(id) || {}).color,
    surfaceClasses: () => surfaceClasses,
    // Waypoints in 3D: the same list as the map's chips (serve.py /api/nav_waypoints).
    waypoints: () => waypoints,
    nextWaypointName,
    setPose: (x, y, yaw, label) => setPose(x, y, yaw, label),
    toast,
    saveWaypoint(wp, prev) {
      const rest = waypoints.filter((w) => w.name !== (prev || wp.name));
      saveWaypoints(prev ? waypoints.map((w) => (w.name === prev ? wp : w)) : rest.concat([wp]));
      toast(prev ? `Saved ${wp.name}` : `Added waypoint ${wp.name}${wp.place ? ", with a place" : ""}`);
    },
    // park: a waypoint's pose {name, x, y, yaw} to drive to first (task_manager `park`).
    queueDrop(drop, park) {
      const who = queueTask(park ? { drop, park } : { drop }, selected);
      renderTasks();
      toast(`Drop on ${drop.cls}${park ? ` from ${park.name}` : ""} queued for ${nameOf(who)}`);
      return who;
    },
  };
  $("#drop-pop").addEventListener("keydown", (e) => {
    if (e.key === "Enter" && e.target.id !== "drop-cancel") { e.preventDefault(); $("#drop-go").click(); }
  });

  async function loadGateway() {
    try {
      const body = await (await fetch("/api/comms_gateway")).json();
      const next = body.gateway || null;
      if (JSON.stringify(next) !== JSON.stringify(gateway)) { gateway = next; dirty = true; if (window.sortbotsComms) window.sortbotsComms.gatewayMoved(); }
    } catch (e) { /* older serve.py, or offline: no pin */ }
  }
  async function saveGateway(g) {
    try {
      const res = await fetch("/api/comms_gateway", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ gateway: g }) });
      if (!res.ok) throw new Error((await res.json()).error || res.status);
      gateway = (await res.json()).gateway; dirty = true;
      if (window.sortbotsComms) window.sortbotsComms.gatewayMoved();
      toast("Gateway placed");
    } catch (e) { toast(`Couldn't save the gateway: ${e.message || e}`); }
  }

  // -- waypoints ------------------------------------------------------------------------------------

  async function loadWaypoints() {
    try {
      const body = await (await fetch("/api/nav_waypoints")).json();
      waypoints = body.waypoints || [];
      if (body.platform && body.platform !== platform) {
        platform = body.platform;
        $('#tools [data-t="tp"]').hidden = platform !== "sim";
        if (platform !== "sim" && tool === "tp") setTool("select");
        $('#tools [data-t="pose"]').hidden = platform !== "real";
        $("#drop3d-pose").hidden = platform !== "real";
        if (platform !== "real" && tool === "pose") setTool("select");
        $('#view [data-v="sim"]').hidden = platform !== "sim";
        for (const c of cams.values()) { const pad = c.el.querySelector(".drive"); if (pad && pad.showLevel) pad.showLevel(); }
        if (platform !== "sim" && stageView === "sim") setView("2d");
        try { if (platform === "sim" && stageView === "2d" && localStorage.getItem("sortbots.mapView") === "sim") setView("sim"); } catch (e) { /* stay on the map */ }
      }
      renderWaypoints(); dirty = true;
    } catch (e) { console.error("failed to load waypoints", e); }
  }
  async function saveWaypoints(next) {
    try {
      const res = await fetch("/api/nav_waypoints", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ waypoints: next }) });
      const body = await res.json().catch(() => ({}));
      if (!res.ok) throw new Error(body.error || res.statusText);
      waypoints = body.waypoints || next;
    } catch (e) { toast(`Couldn't save the waypoint: ${e.message || e}`); }
    renderWaypoints(); dirty = true;
  }
  // A..Z, then A2..Z2 …: the first name not taken (same scheme as the engineering view).
  function nextWaypointName() {
    const taken = new Set(waypoints.map((w) => w.name));
    for (let round = 1; ; round++) {
      for (let c = 65; c <= 90; c++) { const n = String.fromCharCode(c) + (round > 1 ? round : ""); if (!taken.has(n)) return n; }
    }
  }
  let renaming = null; // name of the chip being edited; refreshes leave #wps alone meanwhile
  function renderWaypoints() {
    renderTaskOptions();
    const cloud = window.sortbotsCloud;
    if (cloud && cloud.drop) cloud.drop.setWaypoints(waypoints); // the 3D view draws them too
    if (renaming) return; // the 10 s poll would otherwise wipe the input mid-word
    $("#wps").innerHTML = waypoints.length ? waypoints.map((w) =>
      `<span class="wp" data-wp="${esc(w.name)}"><button class="go" data-go="${esc(w.name)}" title="Send the selected robot here">${esc(w.name)}</button><button class="hd" data-hd="${esc(w.name)}" title="${w.heading === "any" ? "Arrives facing the way it drove in (no turn at the end)" : `Arrives facing ${headingDeg(w)}° (map frame)`}: click to change" aria-label="Arrival heading of ${esc(w.name)}">${w.heading === "any" ? "any" : `${headingDeg(w)}°`}</button><button class="ren" data-ren="${esc(w.name)}" title="Rename ${esc(w.name)}" aria-label="Rename ${esc(w.name)}">&#9998;</button><button class="del" data-del="${esc(w.name)}" title="Delete ${esc(w.name)}" aria-label="Delete ${esc(w.name)}">&times;</button></span>`
    ).join("") : `<div class="none" style="padding:0">None yet. Click Add, then the map.</div>`;
  }

  // Inline rename, from the pencil (not a double-click on the label: its two clicks would
  // each send the selected robot there first). The chip's label becomes a text field. Enter or leaving the field
  // saves, Escape cancels. Same limits serve.py enforces (maps_lib.validate_waypoints),
  // checked here first so a typo gets a message instead of a 400.
  // Arrival heading (2026-11-30): the angle the robot faces at the waypoint, map frame, ccw from
  // +x (drag on the map while placing, or type it here), or "any": task_manager aims the goal
  // along the robot's way in, so Nav2 doesn't turn on the spot at the end (it dithered at a
  // pickup to face a 0 deg nobody chose, the default of a click without a drag).
  const headingDeg = (w) => Math.round((((w.yaw || 0) * 180) / Math.PI + 360) % 360);
  function startHeading(name) {
    const chip = [...document.querySelectorAll("#wps .wp")].find((c) => c.dataset.wp === name);
    const w = waypoints.find((x) => x.name === name);
    if (!chip || !w) return;
    renaming = name;   // the same guard as a rename: refreshes leave the chip alone meanwhile
    const box = document.createElement("span");
    box.className = "hdedit";
    box.innerHTML = `<input type="number" min="0" max="359" step="5" aria-label="Arrival heading of ${esc(name)} in degrees"><span>°</span><button type="button" class="any" title="Arrive facing the way it drove in">Any</button>`;
    const input = box.querySelector("input");
    input.value = headingDeg(w);
    chip.querySelector(".hd").replaceWith(box);
    input.focus(); input.select();
    let finished = false;
    const finish = (how) => {
      if (finished) return;
      finished = true; renaming = null;
      if (how === "any") return saveWaypoints(waypoints.map((x) => (x.name === name ? { ...x, heading: "any" } : x)));
      const deg = Number(input.value);
      if (how !== "save" || !Number.isFinite(deg)) return renderWaypoints();
      const yaw = Math.atan2(Math.sin((deg * Math.PI) / 180), Math.cos((deg * Math.PI) / 180));
      saveWaypoints(waypoints.map((x) => { if (x.name !== name) return x; const { heading, ...rest } = x; return { ...rest, yaw }; }));
    };
    box.querySelector(".any").addEventListener("mousedown", (e) => e.preventDefault());   // keep the input's blur from saving first
    box.querySelector(".any").addEventListener("click", () => finish("any"));
    input.addEventListener("keydown", (e) => {
      if (e.key === "Enter") { e.preventDefault(); finish("save"); }
      if (e.key === "Escape") { e.preventDefault(); e.stopPropagation(); finish("cancel"); }
    });
    input.addEventListener("blur", () => finish("save"));
  }
  function startRename(name) {
    const chip = [...document.querySelectorAll("#wps .wp")].find((c) => c.dataset.wp === name);
    if (!chip) return;
    renaming = name;
    const input = document.createElement("input");
    input.value = name; input.maxLength = 32; input.ariaLabel = `New name for ${name}`;
    chip.querySelector(".go").replaceWith(input);
    chip.querySelector(".ren").hidden = true;
    input.focus(); input.select();
    let finished = false;
    const finish = (save) => {
      if (finished) return;
      finished = true; renaming = null;
      const next = input.value.trim();
      if (save && next !== name) renameWaypoint(name, next); else renderWaypoints();
    };
    input.addEventListener("keydown", (e) => {
      if (e.key === "Enter") { e.preventDefault(); finish(true); }
      if (e.key === "Escape") { e.preventDefault(); e.stopPropagation(); finish(false); }
    });
    input.addEventListener("blur", () => finish(true));
  }
  function renameWaypoint(from, to) {
    if (!to) { toast("A waypoint needs a name."); return renderWaypoints(); }
    if (to.length > 32) { toast("Waypoint names are at most 32 characters."); return renderWaypoints(); }
    if (waypoints.some((w) => w.name === to)) { toast(`There is already a waypoint called ${to}.`); return renderWaypoints(); }
    // Queued tasks are unaffected: task_manager resolves names to poses at dispatch.
    // The draft route isn't sent yet, so it follows the rename.
    moveStops = moveStops.map((n) => (n === from ? to : n));
    saveWaypoints(waypoints.map((w) => (w.name === from ? { ...w, name: to } : w)));
    toast(`Renamed ${from} to ${to}`);
  }

  // -- queue menu -----------------------------------------------------------------------------------------
  // Two kinds of task, one robot picker:
  //   Moves:       an ordered list of stops. Queued as one "goto" task per stop, so
  //                each stop shows (and cancels) on its own in the task list, and
  //                task_manager's FIFO runs them in order.
  //   Pick & drop: pick-up and drop-off are just waypoints (merged from the old
  //                `stations` concept 2026-10-15), so both menus list the same set.
  // Kept in sync with the map by renderWaypoints().

  let moveStops = []; // waypoint names, in order; the route being built
const FROM_BASKET = "__basket__";

  function renderTaskOptions() {
    const keepFrom = $("#nt-from").value, keepTo = $("#nt-to").value;
    const opts = waypoints.map((w) => `<option>${esc(w.name)}</option>`).join("");
    // "From the basket" (2026-12-07): a box already aboard goes straight to the drop-off and is
    // unloaded there, no pick (task_manager's `carrying`, pickup null).
    $("#nt-from").innerHTML = opts ? `<option value="${FROM_BASKET}">From the basket (already aboard)</option>` + opts
      : "<option value=''>(no waypoints — place some on the map)</option>";
    $("#nt-to").innerHTML = opts || "<option value=''>(no waypoints — place some on the map)</option>";
    // Keep the operator's current selections across a refresh where possible.
    if (keepFrom === FROM_BASKET || waypoints.some((w) => w.name === keepFrom)) $("#nt-from").value = keepFrom;
    else if (waypoints.length) $("#nt-from").value = waypoints[0].name;
    if (waypoints.some((w) => w.name === keepTo)) $("#nt-to").value = keepTo;
    // A pick-up -> drop-off needs two waypoints; a drop-off from the basket needs one.
    $("#nt-add").disabled = waypoints.length < 1;
    renderMoves();
  }

  // The Box menu: the packages Pick knows (/api/packages), by top marker. Read when the queue
  // menu opens, so a box added in the arm pad's Boxes editor shows up without a reload.
  async function renderBoxOptions() {
    const sel = $("#nt-box"), keep = sel.value;
    let boxes = [];
    try { boxes = ((await (await fetch("/api/packages")).json()) || {}).boxes || []; } catch (e) { return; }
    sel.innerHTML = `<option value="">None: pause only</option>` +
      boxes.map((b) => `<option value="${esc(b.id)}">Box ${esc(b.id)}${b.label ? ` · ${esc(b.label)}` : ""}</option>`).join("");
    if ([...sel.options].some((o) => o.value === keep)) sel.value = keep;
  }
  $("#newtask").addEventListener("toggle", () => { if ($("#newtask").open) renderBoxOptions(); });

  function renderMoves() {
    // A deleted waypoint leaves the draft too, rather than queueing a move task_manager rejects.
    const known = new Set(waypoints.map((w) => w.name));
    moveStops = moveStops.filter((n) => known.has(n));
    const n = moveStops.length;
    $("#mv-stops").innerHTML = n ? moveStops.map((name, i) => `<li><span>${esc(name)}</span>
        <button type="button" data-up="${i}" ${i ? "" : "disabled"} title="Earlier" aria-label="Move ${esc(name)} earlier">&uarr;</button>
        <button type="button" data-down="${i}" ${i < n - 1 ? "" : "disabled"} title="Later" aria-label="Move ${esc(name)} later">&darr;</button>
        <button type="button" data-rm="${i}" title="Remove" aria-label="Remove ${esc(name)}">&times;</button></li>`).join("")
      : `<li class="empty">No stops yet. Add waypoints in the order to visit them.</li>`;
    $("#mv-add").innerHTML = `<option value="">${waypoints.length ? "Choose a waypoint…" : "(no waypoints — place some on the map)"}</option>` +
      waypoints.map((w) => `<option>${esc(w.name)}</option>`).join("");
    $("#mv-go").disabled = !n;
    $("#mv-go").textContent = n > 1 ? `Queue ${n} moves` : "Queue move";
  }

  function renderTargets() {
    const keep = $("#nt-who").value;
    // With the fleet gateway up, "auto" for a pick & drop goes to the auction; a move
    // still goes to the first free robot (the allocator only models pickup -> dropoff).
    $("#nt-who").innerHTML = `<option value="auto">${fleetUp() ? "Any robot (fleet auction)" : "Any free robot"}</option>` +
      [...robots.values()].map((r) => `<option value="${esc(r.id)}">${esc(nameOf(r.id))}</option>`).join("");
    if ([...$("#nt-who").options].some((o) => o.value === keep)) $("#nt-who").value = keep;
  }
  // "auto" -> the first free robot, or null; the caller decides whether that's a hard stop.
  const resolveRobot = (who) => (who === "auto" ? ([...robots.values()].find(isFree) || {}).id || null : who);

  // One dispatch path for the forms and the demo loader, so a demo task is
  // byte-identical to a hand-added one once queued (same topic, same optimistic
  // row). `spec` is {goto}, {pickup, dropoff} or {drop: {x, y, cls}}; `who` is a robot id.
  // Each waypoint goes out as its pose, not only its name: task_manager reads names from the
  // robot's own data/nav_waypoints.json, and a page served by the fleet hub used to save its
  // waypoints on the hub, so the robot rejected them as "unknown waypoint 'B' (known: none)"
  // (2026-12-07). The hub now passes waypoints through to the robot's console (webui/hub.py);
  // the pose still goes out, so a task never depends on the two files agreeing.
  const legOf = (name) => {
    const w = waypoints.find((x) => x.name === name);
    return w ? { name: w.name, x: w.x, y: w.y, yaw: w.yaw || 0, ...(w.heading ? { heading: w.heading } : {}),
      ...(w.place && Number.isFinite(w.place.x) && Number.isFinite(w.place.y) ? { place: { x: w.place.x, y: w.place.y } } : {}) } : name;
  };
  function queueTask(spec, who) {
    const id = Math.random().toString(16).slice(2, 10);
    const sent = { ...spec };
    for (const k of ["goto", "pickup", "dropoff"]) if (typeof sent[k] === "string") sent[k] = legOf(sent[k]);
    publishString(`/${who}/dispatch_task`, JSON.stringify({ ...sent, task_id: id }));
    tasks.push({ id, kind: spec.goto ? "goto" : spec.drop ? "drop" : "pickup", ...spec, robot: who, state: "QUEUED", at: Date.now() });
    return who;
  }

  $("#task-form").addEventListener("submit", (ev) => {
    ev.preventDefault();
    const pickup = $("#nt-from").value, dropoff = $("#nt-to").value;
    if (!pickup || !dropoff) return;
    if (pickup === FROM_BASKET) {
      const box = $("#nt-box").value, who = resolveRobot($("#nt-who").value);
      if (box === "") return toast("Pick the box to drop off: from the basket needs a box.");
      if (!who) return toast("No robot is free. Pick the robot carrying the box.");
      const aboard = ((robots.get(who) || {}).pick || {}).cargo;
      const listed = Array.isArray(aboard) && aboard.some((c) => Number(c.id) === Number(box));
      queueTask({ pickup: null, dropoff, marker: Number(box), carrying: true }, who);
      renderTasks();
      return toast(`Box ${box}: from ${nameOf(who)}'s basket to ${dropoff}${listed ? "" : " (its basket record doesn't list it: it will unload whatever box it finds)"}`);
    }
    if (pickup === dropoff) return toast("Pick-up and drop-off can't be the same waypoint.");
    // a box: a package task, straight to a robot (the fleet auction prices nav-only tasks)
    const box = $("#nt-box").value;
    if (box !== "") {
      const who = resolveRobot($("#nt-who").value);
      if (!who) return toast("No robot is free. Pick one to queue the task on it.");
      // A box the robot's cargo record says is aboard (arm_driver's pick_status): picking it
      // "again" searched the robot's own basket, or stopped with a stale record taking spot 1
      // (2026-12-07). Say so before anything moves.
      const aboard = ((robots.get(who) || {}).pick || {}).cargo;
      if (Array.isArray(aboard) && aboard.some((c) => Number(c.id) === Number(box))) {
        return toast(`${nameOf(who)} thinks box ${box} is already in its basket. If it's back on the table, use the arm pad's Unload ▾ → Forget basket first.`);
      }
      queueTask({ pickup, dropoff, marker: Number(box) }, who);
      renderTasks();
      return toast(`Box ${box}: ${pickup} to ${dropoff} queued for ${nameOf(who)}`);
    }
    if ($("#nt-who").value === "auto" && fleetUp()) {
      requestFleet(pickup, dropoff);
      renderTasks();
      return toast("Task sent to the fleet");
    }
    const who = resolveRobot($("#nt-who").value);
    if (!who) return toast("No robot is free. Pick one to queue the task on it.");
    queueTask({ pickup, dropoff }, who);
    renderTasks();
    toast(`Task queued for ${nameOf(who)}`);
  });

  $("#move-form").addEventListener("submit", (ev) => {
    ev.preventDefault();
    if (!moveStops.length) return;
    // The whole route goes to ONE robot, picked once: per-stop "auto" would scatter it.
    const who = resolveRobot($("#nt-who").value);
    if (!who) return toast("No robot is free. Pick one to queue the moves on it.");
    for (const name of moveStops) queueTask({ goto: name }, who);
    toast(`${moveStops.length > 1 ? `${moveStops.length} moves` : "Move"} queued for ${nameOf(who)}`);
    moveStops = [];
    renderMoves(); renderTasks();
  });
  $("#mv-add").addEventListener("change", (e) => {
    if (e.target.value) moveStops.push(e.target.value);
    renderMoves(); // also resets the picker, so the same stop can be added again later
  });
  $("#mv-stops").addEventListener("click", (e) => {
    const b = e.target.closest("button");
    if (!b) return;
    const swap = (i, j) => { [moveStops[i], moveStops[j]] = [moveStops[j], moveStops[i]]; };
    if (b.dataset.rm !== undefined) moveStops.splice(+b.dataset.rm, 1);
    else if (b.dataset.up !== undefined) swap(+b.dataset.up, +b.dataset.up - 1);
    else if (b.dataset.down !== undefined) swap(+b.dataset.down, +b.dataset.down + 1);
    renderMoves();
  });
  $("#nt-kind").addEventListener("click", (e) => {
    const k = e.target.dataset.k;
    if (!k) return;
    for (const b of document.querySelectorAll("#nt-kind button")) b.classList.toggle("active", b.dataset.k === k);
    $("#move-form").hidden = k !== "moves";
    $("#task-form").hidden = k !== "pick";
  });

  // -- demo -----------------------------------------------------------------------------------------------
  // Runs configs/demo_tasks.yaml (served at /api/demo_tasks) in one click: every task
  // is queued at once, so each robot works through its own list (task_manager's
  // per-robot FIFO) while the others do the same. Entries are checked against the
  // live waypoints and roster first, so a stale name in the YAML is skipped with a
  // warning rather than queued to fail. "Stop demo" cancels what it queued.
  let demo = null; // {ids, robots}

  function demoStatus(text) {
    $("#demo-status").hidden = !text;
    $("#demo-status").textContent = text || "";
    $("#tk-demo").textContent = demo ? "Stop demo" : "Run demo";
  }

  // Called on every status update: the banner counts down, and clears when all are done.
  function demoTick() {
    if (!demo) return;
    const left = demo.ids.filter((id) => { const t = tasks.find((x) => x.id === id); return t && !FINISHED.includes(t.state); }).length;
    if (left) return demoStatus(`Demo running: ${left} of ${demo.ids.length} tasks left`);
    demo = null;
    demoStatus("");
    toast("Demo finished");
  }

  async function runDemo() {
    if (demo) { // Stop: cancel everything the demo put on the robots
      for (const id of demo.robots) publishString(`/${id}/cancel_task`, "all");
      demo = null;
      demoStatus("");
      return toast("Demo stopped");
    }
    let list = [];
    try { list = ((await (await fetch("/api/demo_tasks")).json()) || {}).tasks || []; } catch (e) { console.error("failed to load the demo", e); return toast("Couldn't load the demo."); }
    if (!list.length) return toast("No demo configured (configs/demo_tasks.yaml).");
    const roster = [...robots.values()].map((r) => r.id), known = new Set(waypoints.map((w) => w.name));
    const next = { ids: [], robots: new Set() };
    let rr = 0, skipped = 0;
    for (const t of list) {
      const spec = t.goto ? { goto: t.goto } : { pickup: t.pickup, dropoff: t.dropoff };
      const names = spec.goto ? [spec.goto] : [spec.pickup, spec.dropoff];
      if (!names.every((n) => n && known.has(n)) || (!spec.goto && spec.pickup === spec.dropoff)) { skipped++; continue; }
      const who = t.robot && t.robot !== "auto" ? (roster.includes(t.robot) ? t.robot : null) : roster[rr++ % roster.length];
      if (!who) { skipped++; continue; }
      queueTask(spec, who);
      next.ids.push(tasks[tasks.length - 1].id);
      next.robots.add(who);
    }
    if (!next.ids.length) return toast(`Nothing to run: all ${skipped} demo task(s) name a missing waypoint or robot`);
    demo = next;
    renderTasks(); demoTick();
    toast(`Demo: ${next.ids.length} tasks on ${next.robots.size} robot(s)${skipped ? `, skipped ${skipped}` : ""}`);
  }
  $("#tk-demo").addEventListener("click", runDemo);

  // -- session / header ----------------------------------------------------------------------------------------

  const ACTIVE = ["starting", "running", "stopping"];
  const sessionActive = () => !!session && ACTIVE.includes(session.state);

  function renderHeader() {
    const s = session, cfg = s && sessionActive() ? s.config : null;
    const premapped = !!cfg && cfg.map && cfg.map !== "new" && cfg.mode === "readonly";
    // How the session was started, on hover: Mapping (building/extending a map) or
    // Premapped on a saved, read-only map. Changing it means a restart, from Session.
    const mapName = cfg && cfg.map && cfg.map !== "new" ? (cfg.map === "working" ? "last map" : cfg.map) : "";
    const mode = cfg ? (premapped ? "Premapped" : "Mapping") + (mapName ? ` · ${mapName}` : "") : "";
    // What the operator is actually starting and stopping: "session" meant nothing to anyone
    // looking at an empty page.
    const stack = platform === "real" ? "Robots" : "Sim";
    const label = (s && { starting: `Starting: ${s.phase_label || "…"}`, running: `${stack} running`, stopping: "Stopping…", failed: `${stack} failed` }[s.state]) || `${stack} not running`;
    $("#s-label").textContent = controlAvailable ? label : "Session";
    $("#session-chip").dataset.mode = mode;
    $("#session-chip").title = mode ? `${mode}. Start, stop or save the session` : "Start, stop or save the session";
    $("#s-dot").className = "dot " + (s && s.state === "running" ? "" : s && ["starting", "stopping"].includes(s.state) ? "busy" : "idle");
    const card = $("#session .card");
    card.classList.toggle("live", sessionActive());
    // The console keeps reporting the LAST session after it ends ("stopped"), which
    // read as a live one ("fleet_demo · stopped · running"). Show the strip only
    // while a run is live, or when one failed and its reason is worth reading.
    card.classList.toggle("has-session", !!s && (sessionActive() || s.state === "failed"));
    card.classList.toggle("failed", !!s && s.state === "failed");
    // A failed run's log is the only place its reason is; open it for that case.
    if (s && s.state === "failed") $("#sp-log").open = true;
    renderEmpty();
  }

  // Startup progress, from session.py's phase (its PHASE_ORDER, in run_demo.sh's
  // order) and then the robots themselves: "running" means the launcher is done, not
  // that every robot is publishing, so the last stretch waits on their poses.
  const PHASE_ORDER = ["idle", "sim_starting", "sim_loading", "sim_ready", "ros_starting", "ros_ready", "running"];
  const PHASE_TEXT = {
    idle: "Preparing", sim_starting: "Starting Isaac Sim", sim_loading: "Loading the warehouse",
    sim_ready: "Simulation up", ros_starting: "Starting navigation and mapping", ros_ready: "Navigation up",
  };
  function bootProgress() {
    // A start was just asked for and the session hasn't said so yet (a test takes a few
    // seconds to get to launching one): the bar shows now, not at the next poll.
    if (startAskedAt !== null) {
      if (session && session.state === "starting") startAskedAt = null;
      else if (performance.now() - startAskedAt > START_WAIT_MS) startAskedAt = null;
      else return { p: 0.02, text: "Starting…" };
    }
    if (!session || !["starting", "running"].includes(session.state)) return null;
    const list = [...robots.values()], up = list.filter(online).length;
    if (session.state === "running") {
      if (list.length && up === list.length) return null; // done: no bar
      return { p: 0.92 + 0.08 * (list.length ? up / list.length : 0), text: list.length ? `Waiting for the robots (${up} of ${list.length})` : "Waiting for the robots" };
    }
    const i = Math.max(0, PHASE_ORDER.indexOf(session.phase));
    return { p: (i + 0.5) / PHASE_ORDER.length * 0.92, text: PHASE_TEXT[session.phase] || session.phase_label || "Starting" };
  }
  function renderBoot() {
    const b = bootProgress();
    for (const el of [$("#empty-boot"), $("#sp-boot")]) {
      el.hidden = !b;
      if (b) el.querySelector("i").style.setProperty("--p", `${Math.round(b.p * 100)}%`);
    }
    if (b) $("#sp-boot .boot-label").textContent = b.text;
    const st = $("#sp-status"), live = !b && session && ["running", "stopping"].includes(session.state);
    st.hidden = !live;
    if (live) {
      const min = Math.floor((session.elapsed_s || 0) / 60);
      st.textContent = session.state === "stopping" ? "Stopping…" : `Running · ${min < 1 ? "under a minute" : min < 60 ? `${min} min` : `${Math.floor(min / 60)} h ${min % 60} min`}`;
    }
    return b;
  }

  function renderEmpty() {
    const boot = renderBoot();
    const anyOnline = [...robots.values()].some(online);
    // Booting beats a map: a map on screen during a boot can only be the last run's.
    const show = !anyOnline && (!mapInfo || !!boot);
    $("#empty").hidden = !show;
    if (!show) return;
    const starting = !!boot || (session && session.state === "stopping");
    const real = platform === "real", what = real ? "robot stack" : "simulation";
    // Searching: the stack is up (or this console can't start one) and no robot is reporting.
    // Before it's up, the start-up phases keep their progress bar.
    const list = [...robots.values()];
    const searching = (session && session.state === "running") || !controlAvailable;
    $("#empty-radar").hidden = !searching;
    $("#empty-boot").hidden = searching || !boot;
    if (searching) {
      $("#empty-title").textContent = "No robots found";
      $("#empty-sub").textContent = list.length ? `Searching… (${list.filter(online).length} of ${list.length} online)` : "Searching for robots…";
    } else {
      $("#empty-title").textContent = boot ? "Starting up" : session && session.state === "stopping" ? "Stopping"
        : `${real ? "Robot stack" : "Simulation"} not running`;
      $("#empty-sub").textContent = boot ? boot.text : starting ? "" : `Start the ${what} to see your robots and give them tasks.`;
    }
    $("#empty-go").textContent = `Start ${what}`;
    $("#empty-go").hidden = starting || searching || !controlAvailable;
    $("#empty-test").hidden = starting || searching || !controlAvailable || real; // tests drive Isaac
  }

  // A session started with demo: true (the Fleet demo preset) runs the task demo by
  // itself, once, as soon as every robot reports and the waypoints are in. Remembered
  // per session id so a reload mid-demo doesn't start it over.
  function maybeAutoDemo() {
    if (!session || session.state !== "running" || !(session.config && session.config.demo) || demo) return;
    const key = `sortbots.autoDemo.${session.session_id}`;
    try { if (localStorage.getItem(key)) return; } catch (e) { /* no storage: may rerun after a reload */ }
    const list = [...robots.values()];
    if (!list.length || !list.every(online) || !waypoints.length) return;
    try { localStorage.setItem(key, "1"); } catch (e) { /* see above */ }
    toast("Starting the task demo");
    runDemo();
  }

  // Everything a run leaves on screen, gone: nothing of it says anything about the next one.
  function clearRun() {
    tasks = []; renderTasks();
    mapInfo = null; mapCanvas = null; lastMap = null; knownBox = null; mappedM2 = 0;
    view.moved = false;
    tfTree.clear();
    worldLayout = null; worldTruth = null; worldTruthAt = -Infinity;
    for (const r of robots.values()) {
      Object.assign(r, { pose: null, linkAt: -Infinity, plan: [], explore: null, exploreAt: -Infinity, task: null, taskAt: -Infinity,
                         queueDepth: 0, nav: null, seenStamp: {}, odom: null, odomAt: -Infinity, obstacles: null, obstaclesAt: -Infinity,
                         obstaclesMap: [], movers: [], costmaps: {}, plates: null, platesAt: -Infinity, pick: null, boxes: null, boxesAt: -Infinity });
    }
    for (const [id, c] of cams) {
      c.head.hidden = true; c.perc.hidden = true; c.featData = null; drawCamFeatures(id); c.segData = null; drawCamSeg(id);
      c.overlay.getContext("2d").clearRect(0, 0, c.overlay.width, c.overlay.height);
      if (open.has(id)) startCam(id); else for (const pic of Object.values(c.pics)) pic.style.backgroundImage = "";
    }
    autoOpened.clear();
    lastFleetSig = ""; dirty = true;
    renderFleet(); renderEmpty();
  }
  // Called the moment a session or test is asked for, from whichever panel started it.
  window.sortbotsRunStarting = () => {
    startAskedAt = performance.now();
    clearRun();
    clearTimeout(sessionTimer); pollSession();
  };

  // A test is over and has stopped its sim: back to the empty screen, its score on top.
  window.sortbotsRunEnded = () => {
    startAskedAt = null;
    clearRun();
    clearTimeout(sessionTimer); pollSession();
  };

  let sessionTimer = null, lastSessionId = null;
  async function pollSession() {
    try {
      const res = await fetch("/api/session", { cache: "no-store" });
      if (res.status === 503) { controlAvailable = false; session = null; } else {
        controlAvailable = true;
        session = await res.json();
        if (session.session_id !== lastSessionId) { // a new run: last run's tasks mean nothing
          if (lastSessionId !== null) clearRun();
          lastSessionId = session.session_id;
          refreshRoster();
        }
      }
      outage.server(true);
    } catch (e) { outage.server(false); /* the console is down; keep the last known state */ }
    renderHeader();
    syncMapsBtn();
    sessionTimer = setTimeout(pollSession, outage.downAt !== null || (sessionActive() && session.state !== "running") ? 1000 : 3000);
  }

  function openSession() {
    $("#session").hidden = false;
    if (window.sortbotsScenarios) window.sortbotsScenarios.setView("scenarios");
  }
  function closeSession() {
    $("#session").hidden = true;
    if (window.sortbotsScenarios) window.sortbotsScenarios.setView("live");
  }

  async function refreshRoster() {
    let ids = [];
    try { ids = (await (await fetch("/api/robots")).json()).robots || []; } catch (e) { console.error("failed to load robots", e); }
    // Only an answer that names robots replaces the list: a console that is down
    // keeps the last known fleet on screen.
    if (ids.length) for (const id of [...robots.keys()]) if (!ids.includes(id)) removeRobot(id);
    if (!ids.length && !robots.size) ids = ["robot_0"];
    ids.forEach(addRobot);
  }

  // -- tools / map input -------------------------------------------------------------------------------------------

  // Sending is not a tool: drag a robot to where it should go, from any tool but the
  // waypoint one. The old "send" tool needed select-robot, pick-tool, click; three
  // steps and a mode to forget you were in.
  const ROBOT_HIT_PX = 16;
  const robotAt = (px, py) => [...robots.values()].find((b) => {
    if (!b.pose) return false;
    const [a, c] = toPx(b.pose.x, b.pose.y);
    return Math.hypot(a - px, c - py) < ROBOT_HIT_PX;
  });
  const waypointAt = (px, py) => waypoints.find((w) => {
    const [a, c] = toPx(w.x, w.y);
    return Math.hypot(a - px, c - py) < 12;
  });
  let drag = null; // a robot being dragged to a destination: {id, wx, wy, wp}
  function setTool(t) {
    tool = t;
    for (const b of document.querySelectorAll("#tools button")) b.classList.toggle("active", b.dataset.t === t);
    // the waypoint tool's button is in the task bar's Waypoints section (2026-11-20)
    // ... and the gateway's in its Comms section
    for (const [id, tt] of [["#wp-add", "wp"], ["#gw-add", "gw"]]) {
      const b = $(id);
      b.classList.toggle("active", t === tt); b.setAttribute("aria-pressed", String(t === tt));
    }
    canvas.style.cursor = t === "wp" || t === "gw" || t === "drop" || t === "pose" || t === "guide" ? "crosshair" : "grab";
    if (t !== "drop") closeDropPop();
    else loadSurfaceClasses(); // the YAML may have changed since the page loaded
    dirty = true; // the gateway pin shows with its tool
  }
  // Drop toggles like the task bar's tools: clicking it again cancels the mode.
  for (const b of document.querySelectorAll("#tools button")) b.addEventListener("click", () => setTool(b.dataset.t === "drop" && tool === "drop" ? "select" : b.dataset.t));
  $("#wp-add").addEventListener("click", () => setTool(tool === "wp" ? "select" : "wp"));
  $("#gw-add").addEventListener("click", () => setTool(tool === "gw" ? "select" : "gw"));

  let press = null; // {px, py, wx, wy, moved, panStart}
  // Pinch to zoom (phones have no wheel): two fingers down drop whatever one finger
  // started (pan, send, teleport) and zoom about their midpoint instead.
  const touches = new Map(); // pointerId -> [px, py]
  let pinch = null;          // {d0, scale0, wx, wy}
  const pinchGeom = () => {
    const [[ax, ay], [bx, by]] = [...touches.values()];
    return { d: Math.hypot(ax - bx, ay - by), mx: (ax + bx) / 2, my: (ay + by) / 2 };
  };
  const touchAt = (e) => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  canvas.addEventListener("pointerdown", (e) => {
    if (e.pointerType === "touch") touches.set(e.pointerId, touchAt(e));
    if (touches.size === 2) {
      const g = pinchGeom(), [wx, wy] = toWorld(g.mx, g.my);
      pinch = { d0: Math.max(g.d, 1), scale0: view.scale, wx, wy };
      press = null; if (drag) { drag = null; dirty = true; }
      return;
    }
    if (touches.size > 2) return;
    const r = canvas.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const [wx, wy] = toWorld(px, py);
    // Pressing on a robot starts a send, not a pan, whatever the tool but waypoints.
    // Nor in Drop: a table can stand right next to the robot that is to use it.
    // Nor in Set pose: the robot's icon is where it is LOST, which is the one place it isn't.
    // Nor in Guide: the area to explore can be right where the robot stands.
    const robot = tool === "wp" || tool === "drop" || tool === "pose" || tool === "guide" ? null : robotAt(px, py);
    press = { px, py, wx, wy, moved: false, cx: view.cx, cy: view.cy, robot: robot ? robot.id : null };
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener("pointermove", (e) => {
    if (touches.has(e.pointerId)) touches.set(e.pointerId, touchAt(e));
    if (pinch && touches.size === 2) {
      const g = pinchGeom();
      view.scale = Math.min(200, Math.max(2, pinch.scale0 * g.d / pinch.d0));
      const [ox, oy] = screenToWorldDelta(g.mx - cssW / 2, g.my - cssH / 2);
      view.cx = pinch.wx - ox; view.cy = pinch.wy - oy;
      view.moved = true; dirty = true;
      return;
    }
    const r = canvas.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    if (!press) { // hover: say what a press here would do
      if (tool !== "wp" && tool !== "drop" && tool !== "pose" && tool !== "guide") canvas.style.cursor = robotAt(px, py) ? "pointer" : "grab";
      return;
    }
    if (Math.hypot(px - press.px, py - press.py) > 6) press.moved = true;
    if (press.moved && press.robot) {
      const [wx, wy] = toWorld(px, py), wp = waypointAt(px, py);
      drag = { id: press.robot, wx: wp ? wp.x : wx, wy: wp ? wp.y : wy, wp: wp || null, tp: tool === "tp" };
      if (drag.tp) drag.blocked = occupiedAt(drag.wx, drag.wy);
      canvas.style.cursor = "grabbing";
      dirty = true;
      return;
    }
    if (press.moved && tool === "pose") { // the heading being dragged out (drawPoseDrag)
      const [wx, wy] = toWorld(px, py);
      poseDrag = { x: press.wx, y: press.wy, yaw: Math.atan2(wy - press.wy, wx - press.wx) };
      dirty = true;
      return;
    }
    if (press.moved && (tool === "select" || tool === "tp" || tool === "drop" || tool === "guide")) { // drag pans
      view.moved = true;
      const [ox, oy] = screenToWorldDelta(px - press.px, py - press.py);   // turned with the view
      view.cx = press.cx - ox;
      view.cy = press.cy - oy;
      dirty = true;
    }
  });
  const untouch = (e) => { touches.delete(e.pointerId); if (touches.size < 2) pinch = null; };
  canvas.addEventListener("pointerup", (e) => {
    untouch(e);
    if (!press) return;
    const r = canvas.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const p = press, d = drag; press = null; drag = null;
    if (d) {
      dirty = true;
      canvas.style.cursor = "grab";
      // Dropped back on the robot: changed its mind.
      if (robotAt(px, py) && robotAt(px, py).id === d.id) return;
      const r0 = robots.get(d.id);
      if (d.tp) return teleport(d.id, d.wx, d.wy, d.wp ? d.wp.yaw || 0 : r0.pose.yaw, d.wp ? d.wp.name : `(${d.wx.toFixed(1)}, ${d.wy.toFixed(1)})`);
      // A pin keeps its own heading; anywhere else, arrive facing the way it travelled.
      const yaw = d.wp ? d.wp.yaw || 0 : Math.atan2(d.wy - r0.pose.y, d.wx - r0.pose.x);
      return sendNav(d.id, d.wx, d.wy, yaw, d.wp ? d.wp.name : `(${d.wx.toFixed(1)}, ${d.wy.toFixed(1)})`);
    }
    if (tool === "tp" && !p.moved && !robotAt(px, py)) return toast("Drag a robot to where it should be");
    if (tool === "select" || tool === "tp") {
      if (p.moved) return;
      const hit = robotAt(px, py);
      // Closed -> open it; open -> give it control; already in control -> close it.
      if (hit) {
        if (!open.has(hit.id) || selected !== hit.id) { openRobot(hit.id); if (narrow()) setPane("robots"); } else closeRobot(hit.id);
      }
      return;
    }
    if (tool === "drop") { if (!p.moved) openDropPop(p.wx, p.wy, p.px, p.py); return; } // a drag only panned
    if (tool === "guide") {
      if (p.moved) return; // a drag only panned
      const s = steerAt(px, py);
      if (s) return clearGuide(s.id);
      return guideExplore(p.wx, p.wy, e.shiftKey);
    }
    if (tool === "pose") {
      const pd = poseDrag; poseDrag = null; dirty = true;
      if (pd) return setPose(pd.x, pd.y, pd.yaw, `(${pd.x.toFixed(1)}, ${pd.y.toFixed(1)})`);
      const wp = waypointAt(px, py);
      if (wp) return setPose(wp.x, wp.y, wp.yaw || 0, wp.name);
      return toast("Press where the robot really is and drag the way it faces, or click the pin it is on");
    }
    const [wx, wy] = toWorld(px, py);
    const yaw = p.moved ? Math.atan2(wy - p.wy, wx - p.wx) : 0; // heading from the drag
    if (tool === "wp") {
      const name = nextWaypointName();
      saveWaypoints([...waypoints, { name, x: p.wx, y: p.wy, yaw }]);
      toast(`Waypoint ${name} added`);
    } else if (tool === "gw") {
      saveGateway({ x: p.wx, y: p.wy });
    }
  });
  canvas.addEventListener("pointercancel", (e) => { untouch(e); press = null; poseDrag = null; if (drag) { drag = null; dirty = true; } });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const [wx, wy] = toWorld(px, py), k = Math.exp(-e.deltaY * 0.0015);
    view.scale = Math.min(200, Math.max(2, view.scale * k));
    const [ox, oy] = screenToWorldDelta(px - cssW / 2, py - cssH / 2);
    view.cx = wx - ox; view.cy = wy - oy; // keep the point under the cursor
    view.moved = true; dirty = true;
  }, { passive: false });

  // -- DOM events ---------------------------------------------------------------------------------------------------

  $("#fleet").addEventListener("click", (e) => {
    const row = e.target.closest(".robot");
    if (!row) return;
    const id = row.dataset.id;
    const act = e.target.closest("[data-act]"), cam = e.target.closest("[data-cam-mode]");
    if (cam) return setCamMode(id, cam.dataset.camMode);
    if (e.target.closest("[data-cam-features]")) return setCamFeatures(id, !camFor(id).features);
    if (e.target.closest("[data-cam-seg]")) return setCamSeg(id, !camFor(id).segOn);
    if (e.target.closest("[data-cam-obst]")) return setCamObst(!camFor(id).obstOn);
    if (act) {
      if (act.dataset.act === "stop") { stopRobot(id); toast(`${nameOf(id)} stopped`); }
      if (act.dataset.act === "explore") toggleExplore(id);
      if (act.dataset.act === "clear") { publishString(`/${id}/cancel_task`, "all"); toast(`Cleared ${nameOf(id)}'s tasks`); }
      return;
    }
    if (e.target.closest("a")) return;
    // Inside an open card: take control without collapsing it. The header toggles.
    if (e.target.closest(".more")) { if (selected !== id) { selected = id; refreshSelection(); } return; }
    if (open.has(id)) closeRobot(id); else openRobot(id);
  });
  $("#fleet").addEventListener("keydown", (e) => {
    if ((e.key === "Enter" || e.key === " ") && e.target.classList.contains("l1")) { e.preventDefault(); e.target.click(); }
  });
  $("#tasks").addEventListener("click", (e) => {
    const id = e.target.dataset.cancel;
    if (id) cancelTask(id);
  });
  $("#wps").addEventListener("click", (e) => {
    const go = e.target.dataset.go, del = e.target.dataset.del, ren = e.target.dataset.ren, hd = e.target.dataset.hd;
    if (ren) return startRename(ren);
    if (hd) return startHeading(hd);
    if (go) {
      const w = waypoints.find((x) => x.name === go);
      if (!selected) return toast("Select a robot first, then pick a waypoint");
      const r = robots.get(selected);
      // "any": aimed along the way in from where the robot is (task_manager's arrival_yaw)
      const yaw = w && w.heading === "any" && r && r.pose
        ? (Math.hypot(w.x - r.pose.x, w.y - r.pose.y) < 0.3 ? r.pose.yaw : Math.atan2(w.y - r.pose.y, w.x - r.pose.x))
        : (w && w.yaw) || 0;
      if (w) sendNav(selected, w.x, w.y, yaw, w.name);
    } else if (del && confirm(`Delete waypoint ${del}?`)) {
      saveWaypoints(waypoints.filter((w) => w.name !== del));
    }
  });
  // E-STOP (real robot): latch /<id>/estop on every robot (nodes/base_driver.py brakes and then
  // ignores all driving; arm_driver aborts a pick; the explorer stops), and cancel goals here
  // too. Sent three times: a Bool lost on a flaky link must not leave the robot moving. The
  // button reads the latch back from base_status, so every open page shows it, and release
  // takes a second click within 4 s.
  function sendEstop(on) {
    for (const id of robots.keys()) {
      for (let i = 0; i < 3; i++) setTimeout(() => publish(`/${id}/estop`, "std_msgs/Bool", { data: on }), i * 150);
      if (on) stopRobot(id);
    }
  }
  const estopLatched = () => [...robots.values()].some((r) => r.base && r.base.estop && performance.now() - (r.baseAt || 0) < 5000);
  function syncEstop() {
    const b = $("#estop-latch");
    const on = estopLatched();
    b.classList.toggle("latched", on);
    if (!b.dataset.armed) b.textContent = on ? "E-STOPPED · Release" : "E-STOP";
    b.title = on ? "E-stop is latched on the robot: wheels braked, all driving refused. Click twice to release"
                 : "Emergency stop: brake every robot's wheels NOW and refuse all driving (pad, Nav2, explore) until released";
  }
  $("#estop-latch").addEventListener("click", () => {
    const b = $("#estop-latch");
    if (!estopLatched()) { sendEstop(true); b.classList.add("latched"); b.textContent = "E-STOPPED · Release"; toast("E-STOP: every robot braked"); return; }
    if (!b.dataset.armed) {
      b.dataset.armed = "1"; b.textContent = "Release? Click again";
      setTimeout(() => { delete b.dataset.armed; syncEstop(); }, 4000);
      return;
    }
    delete b.dataset.armed;
    sendEstop(false);
    toast("E-stop released: driving allowed again");
  });
  setInterval(syncEstop, 500);

  // Stop all: halt every robot NOW (it is still the emergency button), then end the
  // sim, asking only what can't be undone: whether this run's map is kept. Same server
  // calls as the session panel's Stop and Save & finish, so nobody has to go through
  // the panel to shut down. A running test is stopped through the test runner
  // instead, so what it saw is still scored (operator_tests.js has why).
  let stopMode = null; // "test" | "save" | "plain" while the dialog is open
  $("#estop").addEventListener("click", () => {
    for (const id of robots.keys()) stopRobot(id);
    const test = window.sortbotsTests && window.sortbotsTests.run;
    if (test && test.running) return openStopDialog("test", test.name);
    if (!sessionActive() || session.state === "stopping") return toast("Stopped every robot");
    // Only a running, mapping session has a map worth asking about: a read-only run
    // can't have changed its map, and one still starting has nothing to save yet.
    openStopDialog(session.state === "running" && !session.read_only ? "save" : "plain");
  });
  function openStopDialog(mode, testName) {
    stopMode = mode;
    const name = $("#sd-name"), loaded = session && session.map_name;
    $("#sd-title").textContent = mode === "test" ? "Stop the test?" : mode === "save" ? "Keep what this run mapped?" : "Stop the sim?";
    $("#sd-body").textContent = mode === "test"
      ? `The robots are halted. Stopping ends ${testName.replace(/_/g, " ")} and shuts the sim down; what it saw so far is still scored.`
      : mode === "save"
        ? `The robots are halted. Save the map ${loaded ? `back into ${loaded}` : "into the map library"} before the sim shuts down, or throw this run's changes away.`
        : `The robots are halted. This shuts the sim down${session && session.read_only && loaded ? `; ${loaded} was loaded read-only, so it is unchanged` : ""}.`;
    $("#sd-name-row").hidden = mode !== "save";
    $("#sd-save").hidden = mode !== "save";
    $("#sd-discard").textContent = mode === "test" ? "Stop test" : mode === "save" ? "Discard & stop" : "Stop sim";
    $("#sd-err").hidden = true;
    if (mode === "save") {
      const d = new Date(), p2 = (n) => String(n).padStart(2, "0");
      name.value = loaded || `map-${d.getFullYear()}${p2(d.getMonth() + 1)}${p2(d.getDate())}-${p2(d.getHours())}${p2(d.getMinutes())}`;
    }
    $("#stop-dlg").hidden = false;
    (mode === "save" ? name : $("#sd-discard")).focus();
  }
  const closeStopDialog = () => { $("#stop-dlg").hidden = true; stopMode = null; };
  async function stopCall(url, body, label) {
    $("#sd-err").hidden = true;
    for (const b of document.querySelectorAll(".sd-actions button")) b.disabled = true;
    try {
      const res = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
      const out = await res.json().catch(() => ({}));
      if (!res.ok) throw new Error(out.error || res.statusText);
      closeStopDialog();
      toast(label);
      pollSession();
    } catch (e) {
      $("#sd-err").textContent = `Couldn't stop: ${e.message}`; $("#sd-err").hidden = false;
    } finally {
      for (const b of document.querySelectorAll(".sd-actions button")) b.disabled = false;
    }
  }
  $("#sd-cancel").addEventListener("click", closeStopDialog);
  $("#stop-dlg").addEventListener("click", (e) => { if (e.target.id === "stop-dlg") closeStopDialog(); });
  $("#sd-discard").addEventListener("click", () => {
    if (stopMode === "test") stopCall("/api/tests/cancel", {}, "Stopping the test…");
    else stopCall("/api/session/stop", {}, "Shutting the sim down…");
  });
  $("#stop-dlg form").addEventListener("submit", (e) => {
    e.preventDefault();
    if (stopMode !== "save") return;
    const name = $("#sd-name").value.trim();
    if (!/^[a-z0-9][a-z0-9_-]{0,63}$/.test(name)) {
      $("#sd-err").textContent = "Use lowercase letters, digits, - and _ (start with a letter or digit)."; $("#sd-err").hidden = false;
      return;
    }
    stopCall("/api/session/finish", { name }, `Saving ${name}, then shutting the sim down…`);
  });
  $("#session-chip").addEventListener("click", openSession);
  $("#outage-start").addEventListener("click", () => { $("#outage").hidden = true; openSession(); });
  $("#outage-close").addEventListener("click", () => { outage.dismissed = true; $("#outage").hidden = true; });
  $("#empty-go").addEventListener("click", openSession);
  $("#sp-x").addEventListener("click", closeSession);
  // Keyboard shortcuts: the ? button or key (not while typing); Esc, × or a click outside closes.
  const keysDlg = $("#keys-dlg");
  $("#keys-btn").addEventListener("click", () => { keysDlg.hidden = !keysDlg.hidden; });
  $("#kd-x").addEventListener("click", () => { keysDlg.hidden = true; });
  keysDlg.addEventListener("click", (e) => { if (e.target === keysDlg) keysDlg.hidden = true; });
  addEventListener("keydown", (e) => {
    if (e.key !== "?" || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.target.closest && e.target.closest("input, select, textarea")) return;
    e.preventDefault();
    keysDlg.hidden = !keysDlg.hidden;
  });
  $("#session").addEventListener("click", (e) => { if (e.target.id === "session") closeSession(); });
  addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !$("#keys-dlg").hidden) { $("#keys-dlg").hidden = true; return; }
    if (e.key === "Escape" && !$("#stop-dlg").hidden) { closeStopDialog(); return; }
    if (e.key === "Escape") {
      if (drag) { drag = null; press = null; dirty = true; canvas.style.cursor = "grab"; return; } // abandon a send mid-drag
      if (tool === "drop") { if (dropAt) closeDropPop(); else setTool("select"); return; } // the confirm first, then the mode
      if (tool === "guide") { setTool("select"); return; }
      if (!$("#session").hidden) closeSession(); else if (selected) select(null);
      return;
    }
    if (e.target.closest && e.target.closest("input, select, textarea") || e.metaKey || e.ctrlKey || e.altKey) return;
    // [ / ] collapse or reopen the robot list / task list, in any view
    if (e.key === "[" || e.key === "]") { e.preventDefault(); return sideToggles[e.key === "[" ? "left" : "right"](); }
    if (stageView === "drive") return; // map tools have no map to act on
    // { / } (Shift+[ / ]) turn the 2D map 15 deg left / right (the view only; the dial does it by hand)
    if (e.key === "{" || e.key === "}") { e.preventDefault(); return setMapRot(view.rot + (e.key === "{" ? 1 : -1) * Math.PI / 12); }
    const t = { v: "select", f: "wp", r: "gw", t: "tp", p: "drop", o: "pose", g: "guide" }[e.key.toLowerCase()];
    if (t && !(t === "tp" && platform !== "sim") && !(t === "pose" && platform !== "real")) setTool(t);
  });
  // The orientation dial: drag around its centre and the map turns by as much as the pointer
  // has (relative, so grabbing it never jumps); Shift snaps to 15 deg; double-click resets.
  {
    const dial = $("#map-dial");
    let grab = null;
    const angleAt = (e) => {
      const r = dial.getBoundingClientRect();
      return Math.atan2(-(e.clientY - (r.top + r.height / 2)), e.clientX - (r.left + r.width / 2));   // CCW, y up
    };
    dial.addEventListener("pointerdown", (e) => {
      e.preventDefault(); e.stopPropagation();
      dial.setPointerCapture(e.pointerId); dial.classList.add("on");
      grab = { a0: angleAt(e), rot0: view.rot };
    });
    dial.addEventListener("pointermove", (e) => {
      if (!grab || !dial.hasPointerCapture(e.pointerId)) return;
      let rot = grab.rot0 + (angleAt(e) - grab.a0);
      if (e.shiftKey) rot = Math.round(rot / (Math.PI / 12)) * (Math.PI / 12);
      setMapRot(rot);
    });
    for (const n of ["pointerup", "pointercancel", "lostpointercapture"]) dial.addEventListener(n, () => { grab = null; dial.classList.remove("on"); });
    dial.addEventListener("dblclick", (e) => { e.stopPropagation(); setMapRot(0); });
    syncMapDial();
  }
  addEventListener("resize", resize);
  // The window resize event isn't enough: on iPhone it fires on rotation BEFORE the new
  // layout settles, so the map kept its portrait pixel size and CSS stretched it across
  // the landscape stage (robots drawn as ellipses, 2026-10-24). Watch the stage itself.
  new ResizeObserver(() => resize()).observe(canvas.parentElement);

  // -- 2D map / 3D cloud --------------------------------------------------------------------------------------------
  // The 3D view is look-only: the tools (waypoints, sends) work on the 2D map, so they
  // hide with it. operator_cloud.js subscribes to the cloud only while it is showing.
  let cloudMounted = false;
  function setView(v) {
    if (v === true) v = "3d"; else if (v === false) v = "2d";
    if (v === "3d" && !window.sortbotsCloud) v = "2d";
    if (v === "sim" && platform !== "sim") v = "2d";
    if (v === "drive" && !(window.sortbotsDrive && window.sortbotsDrive.available)) v = "2d";
    stageView = v; view3d = v === "3d";
    const onMap = v === "2d";
    for (const b of document.querySelectorAll("#view button")) b.classList.toggle("active", b.dataset.v === v);
    // style.display, not [hidden]: #map / #tools set their own display, which beats the attribute.
    canvas.style.display = $("#tools").style.display = $("#map-dial").style.display = $("#map-layers").style.display = onMap ? "" : "none";
    $("#cloud").hidden = !view3d;
    $("#comms-sec").hidden = !onMap; // the overlay draws on the 2D map only
    setComms(onMap && commsWanted);
    if (view3d) {
      if (!cloudMounted) { window.sortbotsCloud.mount($("#cloud"), ros, dropOps); cloudMounted = true; }
      window.sortbotsCloud.show(); syncCloudRobots();
    } else if (cloudMounted) window.sortbotsCloud.hide();
    setSimView(v === "sim");
    $("#driveview").hidden = v !== "drive";
    $("#stage").classList.toggle("driving", v === "drive");
    // operator_drive.js starts and stops its camera polls and gamepad loop on this.
    dispatchEvent(new CustomEvent("sortbots:view", { detail: v }));
    if (onMap) { setTool(tool); dirty = true; } else closeDropPop(); // its pin is on the 2D map
    try { localStorage.setItem("sortbots.mapView", v); } catch (e) { /* this tab only */ }
  }

  // -- the Sim view: Isaac's own render (scripts/spawn_warehouse.py, configs/sim_view.yaml) ----------
  // Every rendered camera slows the sim (bench_sim.sh: a third one took 2 robots from 0.47x
  // to 0.33x), so Isaac builds this one disabled and renders it only while a heartbeat
  // arrives on /sim/view_cmd. The page beats every SIM_BEAT_MS while the view is open AND
  // the tab is visible, and says "off" on the way out; a closed tab or a phone gone to
  // sleep just stops beating, and Isaac switches the camera off a few seconds later.
  const SIM_BEAT_MS = 2000;
  const simView = { on: false, beat: null, timer: null, token: 0 };
  function setSimView(on) {
    const want = on && !document.hidden;
    $("#simview").hidden = !on;
    if (want === simView.on) return;
    simView.on = want;
    clearInterval(simView.beat); clearTimeout(simView.timer); simView.token++;
    if (!want) { simView.beat = null; publishString("/sim/view_cmd", JSON.stringify({ on: false })); return; }
    const beat = () => publishString("/sim/view_cmd", JSON.stringify({ on: true }));
    beat(); simView.beat = setInterval(beat, SIM_BEAT_MS);
    const token = simView.token, pic = $("#simview .pic"), msg = $("#simview .msg");
    const tick = () => {
      if (token !== simView.token) return;
      const probe = new Image();
      probe.onload = () => { if (token !== simView.token) return; pic.style.backgroundImage = `url(${probe.src})`; msg.textContent = ""; simView.timer = setTimeout(tick, 250); };
      // The first frames take a moment: the render product is created on the first beat.
      probe.onerror = () => { if (token !== simView.token) return; if (!pic.style.backgroundImage) msg.textContent = "Starting the sim camera…"; simView.timer = setTimeout(tick, 1500); };
      probe.src = snapshotUrl("/sim/view/rgb");
    };
    tick();
  }
  document.addEventListener("visibilitychange", () => setSimView(stageView === "sim"));

  // Steering the Sim camera: the same gestures as the 3D cloud (drag orbits, right-drag
  // or Shift pans, wheel / pinch zoom), but the picture is Isaac's, so every move goes
  // to the sim (/sim/view_cmd {eye, target}) and comes back as the next frame. Moves
  // are sent at most every SIM_MOVE_MS; the camera state lives here while dragging and
  // re-syncs from /sim/ground_truth's "view" (where Isaac says the camera is) otherwise.
  const SIM_MOVE_MS = 100;
  const simCam = { yaw: 0, pitch: 0.6, dist: 12, tx: 0, ty: 0, tz: 0, synced: false, lastSend: 0, pending: false, follow: "" };
  function simCamFromTruth() {
    const v = worldTruth && worldTruth.view;
    if (!v || !v.eye || !v.target) return;
    const [ex, ey, ez] = v.eye, [tx, ty, tz] = v.target, dx = ex - tx, dy = ey - ty, dz = ez - tz;
    const dist = Math.hypot(dx, dy, dz);
    Object.assign(simCam, { tx, ty, tz, dist, yaw: Math.atan2(dy, dx), pitch: Math.asin(Math.max(-1, Math.min(1, dz / dist))), synced: true });
    const f = v.follow || "";
    if (f !== simCam.follow) { simCam.follow = f; $("#sv-follow").value = f; }
  }
  const simEye = () => [simCam.tx + simCam.dist * Math.cos(simCam.pitch) * Math.cos(simCam.yaw),
                        simCam.ty + simCam.dist * Math.cos(simCam.pitch) * Math.sin(simCam.yaw),
                        simCam.tz + simCam.dist * Math.sin(simCam.pitch)];
  function simSend(force) {
    const now = performance.now();
    if (!force && now - simCam.lastSend < SIM_MOVE_MS) {
      if (!simCam.pending) { simCam.pending = true; setTimeout(() => { simCam.pending = false; simSend(true); }, SIM_MOVE_MS); }
      return;
    }
    simCam.lastSend = now;
    publishString("/sim/view_cmd", JSON.stringify({ on: true, eye: simEye().map((v) => +v.toFixed(3)), target: [simCam.tx, simCam.ty, simCam.tz].map((v) => +v.toFixed(3)) }));
  }
  function simMoved() {
    if (simCam.follow) { simCam.follow = ""; $("#sv-follow").value = ""; } // a manual move takes the camera back
    simSend(false);
  }
  {
    const sv = $("#simview"), pts = new Map();
    let drag = null, pinchD = 0;
    sv.addEventListener("pointerdown", (e) => {
      if (e.target.closest(".sv-bar")) return;
      if (!simCam.synced) simCamFromTruth();
      sv.setPointerCapture(e.pointerId);
      pts.set(e.pointerId, [e.clientX, e.clientY]);
      if (pts.size === 2) { const [a, b] = [...pts.values()]; pinchD = Math.hypot(a[0] - b[0], a[1] - b[1]); drag = { pan: true, x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2 }; return; }
      drag = { pan: e.button === 2 || e.shiftKey, x: e.clientX, y: e.clientY };
      sv.classList.add("dragging");
    });
    sv.addEventListener("pointermove", (e) => {
      if (!drag || !pts.has(e.pointerId)) return;
      pts.set(e.pointerId, [e.clientX, e.clientY]);
      let x = e.clientX, y = e.clientY;
      if (pts.size === 2) {
        const [a, b] = [...pts.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]);
        if (pinchD) simCam.dist = Math.min(60, Math.max(1.5, simCam.dist * pinchD / Math.max(d, 1)));
        pinchD = d; x = (a[0] + b[0]) / 2; y = (a[1] + b[1]) / 2;
      }
      const dx = x - drag.x, dy = y - drag.y; drag.x = x; drag.y = y;
      if (drag.pan) { // grab the floor: it follows the pointer. forward = (-c, -s), right = (-s, c)
        const k = simCam.dist * 0.0018, c = Math.cos(simCam.yaw), s = Math.sin(simCam.yaw);
        simCam.tx += (s * dx - c * dy) * k; simCam.ty += (-c * dx - s * dy) * k;
      } else {
        simCam.yaw -= dx * 0.006;
        simCam.pitch = Math.min(1.5, Math.max(0.08, simCam.pitch + dy * 0.005));
      }
      simMoved();
    });
    const up = (e) => { pts.delete(e.pointerId); if (pts.size < 2) pinchD = 0; if (!pts.size) { drag = null; sv.classList.remove("dragging"); } };
    sv.addEventListener("pointerup", up); sv.addEventListener("pointercancel", up);
    sv.addEventListener("contextmenu", (e) => e.preventDefault()); // right-drag pans
    sv.addEventListener("wheel", (e) => {
      e.preventDefault();
      if (!simCam.synced) simCamFromTruth();
      simCam.dist = Math.min(60, Math.max(1.5, simCam.dist * Math.exp(e.deltaY * 0.0012)));
      simMoved();
    }, { passive: false });
  }
  $("#sv-reset").addEventListener("click", () => { simCam.synced = false; simCam.follow = ""; $("#sv-follow").value = ""; publishString("/sim/view_cmd", JSON.stringify({ on: true, reset: true })); });
  $("#sv-follow").addEventListener("change", (e) => {
    simCam.follow = e.target.value; simCam.synced = false;
    publishString("/sim/view_cmd", JSON.stringify({ on: true, follow: e.target.value || null }));
  });
  function renderSimFollow() { // robot list for the Follow picker
    const sel = $("#sv-follow"), want = [...robots.keys()].join(",");
    if (sel.dataset.ids === want) return;
    sel.dataset.ids = want;
    sel.innerHTML = `<option value="">Free camera</option>` + [...robots.keys()].map((id) => `<option value="${esc(id)}">Follow ${esc(nameOf(id))}</option>`).join("");
    sel.value = simCam.follow;
  }

  // -- comms overlay (operator_comms.js) ----------------------------------------------------------
  let commsWanted = false;
  function setComms(v) {
    if (!window.sortbotsComms) return;
    window.sortbotsComms.set(v);
    $("#comms-toggle").setAttribute("aria-checked", String(v));
    dirty = true;
  }
  if (window.sortbotsComms) {
    window.sortbotsComms.mount({
      canvas: $("#comms"), toPx, scale: () => view.scale, getMap: () => lastMap,
      getRobots: () => [...robots.values()].filter(online), getGateway: () => gateway,
      hint: (t) => { $("#cm-hint").textContent = t || ""; },
    });
  }
  $("#comms-toggle").addEventListener("click", () => {
    commsWanted = !commsWanted;
    setComms(commsWanted && stageView === "2d");
    try { localStorage.setItem("sortbots.comms", commsWanted ? "on" : "off"); } catch (e) { /* this tab only */ }
  });

  // The plan goes along only while the robot is moving somewhere (factsOf's rule): once the goal
  // is done Nav2's last plan lingers, and a stale line read as where it was still going.
  const syncCloudRobots = () => window.sortbotsCloud.setRobots([...robots.values()].map((r) => ({
    id: r.id, color: r.color, pose: r.pose,
    plan: ["on a task", "navigating", "exploring"].includes(statusOf(r).tag) ? r.plan : null,
  })));
  $("#view").addEventListener("click", (e) => { if (e.target.dataset.v) setView(e.target.dataset.v); });

  // -- phone panes ----------------------------------------------------------------------------------
  // Below 760 px (operator.html's media query) one pane shows at a time. The map keeps
  // running hidden (visibility, not display) so its canvas keeps its size, and a resize
  // re-fits it when it comes back.
  // Same query as operator.html's phone block: narrow, or a phone held sideways.
  const narrow = () => matchMedia("(max-width: 760px), (max-height: 520px) and (orientation: landscape)").matches;
  function setPane(p) {
    document.body.dataset.pane = p;
    for (const b of document.querySelectorAll("#mnav button")) b.classList.toggle("active", b.dataset.pane === p);
    if (p === "map") dispatchEvent(new Event("resize"));
    try { localStorage.setItem("sortbots.pane", p); } catch (e) { /* this tab only */ }
  }
  $("#mnav").addEventListener("click", (e) => { const b = e.target.closest("button[data-pane]"); if (b) setPane(b.dataset.pane); });
  try { setPane(localStorage.getItem("sortbots.pane") || "map"); } catch (e) { setPane("map"); }
  // Full screen where the browser allows it (Android, iPad, desktop; NOT iPhone Safari,
  // where Add to Home Screen does the job: see the manifest in operator.html). On a
  // touch device it also asks for landscape, how an operator holds a phone to drive.
  const fsOn = () => !!(document.fullscreenElement || document.webkitFullscreenElement);
  if (document.fullscreenEnabled || document.webkitFullscreenEnabled) {
    const btn = $("#fullscreen");
    btn.hidden = false;
    btn.addEventListener("click", async () => {
      try {
        if (fsOn()) await (document.exitFullscreen || document.webkitExitFullscreen).call(document);
        else {
          const el = document.documentElement;
          await (el.requestFullscreen || el.webkitRequestFullscreen).call(el);
          if (matchMedia("(pointer: coarse)").matches && screen.orientation && screen.orientation.lock) {
            screen.orientation.lock("landscape").catch(() => { /* not allowed here: the user rotates */ });
          }
        }
      } catch (e) { toast("Full screen isn't available here"); }
    });
    const sync = () => { btn.title = btn.ariaLabel = fsOn() ? "Exit full screen" : "Full screen"; btn.classList.toggle("on", fsOn()); dispatchEvent(new Event("resize")); };
    document.addEventListener("fullscreenchange", sync); document.addEventListener("webkitfullscreenchange", sync);
  }

  function renderPaneBadges() {
    const list = [...robots.values()], up = list.filter(online).length;
    const t = $("#mn-robots"); if (t) t.textContent = list.length ? `${up}/${list.length}` : "";
    const busy = tasks.filter((x) => !FINISHED.includes(x.state)).length;
    const k = $("#mn-tasks"); if (k) k.textContent = busy ? String(busy) : "";
  }

  // -- resizable side bars -----------------------------------------------------------------------
  // The grid's outer columns are --left-w / --right-w on <body>. Each handle drags its
  // bar's inner edge; widths persist per browser, double-click resets. The stage
  // canvases size from their parent, so a resize event re-fits the map and overlay.
  // The left bar has no ceiling but the window, for watching the cameras big: it eats
  // the map, then pushes the task list off the edge, and snaps to full width near the end.
  const SIDES = { left: { min: 200, max: Infinity, dflt: 260 }, right: { min: 240, max: 560, dflt: 296 } };
  const LEFT_SNAP_PX = 24;
  const RAIL_PX = 24;   // a collapsed side bar's rail (operator.html --rail-w)
  function syncMapGone() {
    const px = (side) => (document.body.classList.contains(`hide-${side}`) ? RAIL_PX
      : parseFloat(document.body.style.getPropertyValue(`--${side}-w`)) || SIDES[side].dflt);
    // The phone layouts stack the panes and have no handles: there the widths mean nothing.
    const sideBySide = getComputedStyle($("#rz-left")).display !== "none";
    document.body.classList.toggle("map-gone", sideBySide && px("left") + px("right") >= innerWidth);
    document.body.classList.toggle("left-full", sideBySide && px("left") >= innerWidth);
  }
  function setSide(side, w, save = true) {
    const { min, max, dflt } = SIDES[side];
    let v = w == null ? dflt : Math.round(Math.min(max, innerWidth, Math.max(min, w)));
    if (side === "left" && w != null && v >= innerWidth - LEFT_SNAP_PX) v = innerWidth;
    document.body.style.setProperty(`--${side}-w`, `${v}px`);
    syncMapGone();
    if (save) { try { if (w == null) localStorage.removeItem(`sortbots.${side}W`); else localStorage.setItem(`sortbots.${side}W`, String(v)); } catch (e) { /* this tab only */ } }
    dispatchEvent(new Event("resize"));
  }
  for (const side of ["left", "right"]) {
    try { const w = Number(localStorage.getItem(`sortbots.${side}W`)); if (w) setSide(side, w, false); } catch (e) { /* defaults */ }
    const h = $(`#rz-${side}`);
    h.addEventListener("pointerdown", (e) => {
      e.preventDefault(); h.setPointerCapture(e.pointerId);
      h.classList.add("drag"); document.body.classList.add("resizing");
    });
    h.addEventListener("pointermove", (e) => {
      if (!h.hasPointerCapture(e.pointerId)) return;
      setSide(side, side === "left" ? e.clientX : innerWidth - e.clientX);
    });
    const end = (e) => { if (h.hasPointerCapture(e.pointerId)) h.releasePointerCapture(e.pointerId); h.classList.remove("drag"); document.body.classList.remove("resizing"); };
    h.addEventListener("pointerup", end); h.addEventListener("pointercancel", end);
    h.addEventListener("dblclick", () => setSide(side, null));
  }
  addEventListener("resize", syncMapGone);
  // Either side bar collapses to a slim rail: the button in its header, a click on the rail, or
  // [ / ] (2026-11-20; the hide buttons used to be in the view menu). Kept per browser.
  const sideToggles = {};
  for (const side of ["left", "right"]) {
    const key = `sortbots.hide.${side}`;
    const apply = (hide) => {
      document.body.classList.toggle(`hide-${side}`, hide);
      syncMapGone();
      dispatchEvent(new Event("resize"));
    };
    const toggle = () => {
      const hide = !document.body.classList.contains(`hide-${side}`);
      try { localStorage.setItem(key, hide ? "1" : "0"); } catch (e) { /* this tab only */ }
      apply(hide);
    };
    let hidden = false;
    try { hidden = localStorage.getItem(key) === "1"; } catch (e) { /* no storage: shown */ }
    apply(hidden);
    $(`#collapse-${side}`).addEventListener("click", toggle);
    $(`#rail-${side}`).addEventListener("click", toggle);
    sideToggles[side] = toggle;
  }

  let toastTimer = null;
  function toast(msg) {
    const t = $("#toast");
    t.textContent = msg; t.classList.add("on");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => t.classList.remove("on"), 2200);
  }

  function render() {
    // The mapped area rides in the Maps button when it shows (2026-11-20: the top bar was full);
    // the separate figure only stands in where there is no Maps button.
    const m2 = mapInfo ? `${Math.round(mappedM2).toLocaleString()} m²` : "";
    const mapsBtn = $("#maps-btn");
    mapsBtn.textContent = m2 ? `Maps · ${m2}` : "Maps";
    $("#coverage").hidden = !mapInfo || !mapsBtn.hidden;
    if (mapInfo) $("#cov-n").textContent = m2;
    dirty = true;
    renderEmpty();
  }

  // -- tick: poses, statuses, redraw -----------------------------------------------------------------------------------------
  setInterval(() => {
    let moved = false;
    for (const r of robots.values()) {
      const p = lookupPose(`${r.id}/base_link`);
      if (p && (!r.pose || Math.hypot(p.x - r.pose.x, p.y - r.pose.y) > 0.01 || Math.abs(p.yaw - r.pose.yaw) > 0.02)) { r.pose = p; moved = true; }
    }
    if (moved) { dirty = true; if (!view.moved) fitView(); if (view3d) syncCloudRobots(); }
    if (worldTruth && !worldLive() && performance.now() - worldTruthAt < WORLD_TRUTH_TTL_MS + 500) dirty = true; // erase stale walkers
    for (const r of robots.values()) {
      if (!r.obstacles || performance.now() - r.obstaclesAt <= OBSTACLE_TTL_MS) continue;
      if (r.obstaclesMap.some((o) => o.moving)) dirty = true;
      r.obstacles = null; r.obstaclesMap = [];
      drawCamObstacles(r.id); // clears it
    }
    autoOpenCards(); renderFleet(); renderEmpty(); maybeAutoDemo(); renderAlarms(); expirePending(); renderPaneBadges(); renderSimFollow();
    if (window.sortbotsComms) window.sortbotsComms.sync();
  }, 250);

  // -- boot ----------------------------------------------------------------------------------------------------------------------
  applyTheme(); resize(); setTool("select"); renderTasks(); renderWaypoints();
  refreshRoster(); loadWaypoints(); loadGateway(); loadSurfaceClasses(); pollSession(); loadVersion(); loadConsoles();
  if (HUB) pollConsoles();
  // "sim" waits for loadWaypoints to learn the platform (it's sim-only), see there.
  // ?recon=drop is a link to the Reconstruction (docs/real-robot.md; ?recon=splat, the mode
  // removed 2026-12-12, still lands there), so it
  // opens the 3D cloud tab whatever tab was last used; operator_cloud.js then picks the mode
  // inside it. Without this a remembered "sim" tab won and the link landed on "Simulation not
  // running" (2026-12-03). setView("3d") also keeps loadWaypoints' "sim" restore off: that one
  // only leaves the 2D map.
  const reconSplat = ["splat", "drop"].includes(new URLSearchParams(location.search).get("recon"));
  if (reconSplat) setView("3d");
  else try { const v = localStorage.getItem("sortbots.mapView"); if (v === "3d") setView("3d"); } catch (e) { /* default: 2D */ }
  setInterval(loadWaypoints, 10000); // another operator may have added pins
  // The People layer's last report is held MOVER_HOLD_MS, then erased: a person who left the
  // camera's view is not an obstacle on the map any more.
  setInterval(() => {
    if (!moversShown()) return;
    const now = performance.now();
    for (const r of robots.values()) if (r.movers.length && now - r.movers[0].t >= MOVER_HOLD_MS) { r.movers = []; dirty = true; }
  }, 100);
  for (const b of document.querySelectorAll("#map-layers [data-layer]")) {
    setLayer(b.dataset.layer, !!layers[b.dataset.layer]);
    b.addEventListener("click", () => setLayer(b.dataset.layer, !layers[b.dataset.layer]));
  }
  setInterval(loadGateway, 10000);
  setInterval(loadVersion, 30000); // someone may switch branches on the host
  try { if (localStorage.getItem("sortbots.comms") === "on") $("#comms-toggle").click(); } catch (e) { /* default: off */ }
  setInterval(refreshRoster, 15000);

  // Test hook: the offline test (tests/operator_test.mjs) drives state through here.
  window.__operator = { robots, tfTree, lookupPose, onTf, addRobot, statusOf, noteStatus, get tasks() { return tasks; }, get waypoints() { return waypoints; }, select, open, get selected() { return selected; }, cams, loadWaypoints, loadGateway, get gateway() { return gateway; }, get surfaceClasses() { return surfaceClasses; }, get dropAt() { return dropAt; }, get tool() { return tool; }, view, toPx, toWorld, onBoard, get board() { return board; }, obstaclesInMap, onObstacles, get drag() { return drag; }, get platform() { return platform; }, setPane, setView, get stageView() { return stageView; }, simCam, loadVersion, loadConsoles, get lastMap() { return lastMap; }, get hub() { return HUB; } };
})();
