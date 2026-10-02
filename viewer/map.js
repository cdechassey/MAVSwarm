/** Carte Leaflet — ordres et dessin. */
(() => {
  const API = "";
  let map, droneLayer, trailLayer, objectiveLayer, drawLayer, meshLayer;
  const markers = new Map();
  const trails = new Map();
  const motion = new Map();
  let displayDrones = [];
  let state = { drones: [], objectives: [], home: {}, target_sysid: 100, target_sysids: [100], mesh: { links: [] } };
  let pendingMission = null;
  let pendingTarget = "patrol";
  let pendingGround = null;
  let selectedGroundId = null;
  let groundLayer = null;
  let pendingFormation = "square";
  const formationSpacingM = 35;
  let orbitCenter = null;
  let orbitRadius = 200;
  let selectedSysids = new Set();
  let showMesh = true;

  function initMap() {
    map = L.map("map", { preferCanvas: true }).setView([49.2139, 2.7851], 15);
    L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
      maxZoom: 19,
      attribution: "© OSM",
    }).addTo(map);
    meshLayer = L.layerGroup().addTo(map);
    trailLayer = L.layerGroup().addTo(map);
    droneLayer = L.layerGroup().addTo(map);
    objectiveLayer = L.layerGroup().addTo(map);
    drawLayer = L.layerGroup().addTo(map);
    groundLayer = L.layerGroup().addTo(map);
    map.on("click", (e) => {
      if (pendingGround) {
        const kind = pendingGround;
        pendingGround = null;
        document.querySelectorAll("[data-ground]").forEach((b) => b.classList.remove("active"));
        const hint = document.getElementById("ground-hint");
        if (hint) hint.textContent = "Type, puis clic carte. Sélection = cible du « Traitement autonome des cibles ».";
        post("/api/ground", { kind, lat: e.latlng.lat, lon: e.latlng.lng }).catch((err) => {
          const box = document.getElementById("ai-error");
          if (box) box.textContent = err.message;
        });
        return;
      }
      if (pendingMission === "orbit" || pendingTarget === "loiter" || pendingTarget === "goto") {
        orbitCenter = { lat: e.latlng.lat, lon: e.latlng.lng };
        redrawDraw();
      }
    });
  }

  function redrawDraw() {
    drawLayer.clearLayers();
    if (orbitCenter && (pendingMission === "orbit" || pendingTarget)) {
      L.circle([orbitCenter.lat, orbitCenter.lon], { radius: orbitRadius, color: "#6eb5ff" }).addTo(drawLayer);
      L.marker([orbitCenter.lat, orbitCenter.lon]).addTo(drawLayer);
    }
  }

  function colorForState(s) {
    return { draft: "#888", assigned: "#6eb5ff", active: "#c9b458", reached: "#6bcf7f", interrupted: "#a08080" }[s] || "#fff";
  }

  function hasPos(d) {
    if (d.lat != null && d.lon != null && (Math.abs(d.lat) > 1e-4 || Math.abs(d.lon) > 1e-4)) return true;
    if (state.home?.lat) return true;
    return d.linked;
  }

  function displayPos(d) {
    if (d.lat != null && d.lon != null && (Math.abs(d.lat) > 1e-4 || Math.abs(d.lon) > 1e-4))
      return { lat: d.lat, lon: d.lon };
    if (state.home) return { lat: state.home.lat, lon: state.home.lon };
    return { lat: d.lat, lon: d.lon };
  }

  function droneMarkerHtml(d, hdg) {
    const tids = state.target_sysids || [state.target_sysid];
    const isTarget = d.role === "target" || tids.includes(d.sysid);
    const selected = selectedSysids.has(d.sysid);
    const fill = d.crashed ? "#8b9384" : isTarget ? "#ff5555" : d.vehicle === "plane" ? "#5eb8ff" : "#5ecf7a";
    const ring = isTarget
      ? `<circle cx="16" cy="16" r="14" fill="none" stroke="#ffcc00" stroke-width="2"/>`
      : selected
        ? `<circle cx="16" cy="16" r="15" fill="none" stroke="#6eb5ff" stroke-width="2.5"/>`
        : "";
    const rot = typeof hdg === "number" ? `transform:rotate(${hdg}deg)` : "";
    const cls = "drone-svg-wrap" + (selected ? " selected" : "") + (d.crashed ? " crashed" : "");
    const inner =
      d.vehicle === "plane"
        ? `<path d="M16 3 L19 13 L29 15 L19 17 L21 27 L16 23 L11 27 L13 17 L3 15 L13 13 Z" fill="${fill}" stroke="#fff" stroke-width="1.2"/>`
        : `<circle cx="16" cy="16" r="4" fill="${fill}" stroke="#fff" stroke-width="1"/>
      <line x1="16" y1="16" x2="6" y2="6" stroke="${fill}" stroke-width="2.5" stroke-linecap="round"/>
      <line x1="16" y1="16" x2="26" y2="6" stroke="${fill}" stroke-width="2.5" stroke-linecap="round"/>
      <line x1="16" y1="16" x2="6" y2="26" stroke="${fill}" stroke-width="2.5" stroke-linecap="round"/>
      <line x1="16" y1="16" x2="26" y2="26" stroke="${fill}" stroke-width="2.5" stroke-linecap="round"/>
      <circle cx="6" cy="6" r="2.8" fill="${fill}" stroke="#fff" stroke-width="0.8"/>
      <circle cx="26" cy="6" r="2.8" fill="${fill}" stroke="#fff" stroke-width="0.8"/>
      <circle cx="6" cy="26" r="2.8" fill="${fill}" stroke="#fff" stroke-width="0.8"/>
      <circle cx="26" cy="26" r="2.8" fill="${fill}" stroke="#fff" stroke-width="0.8"/>`;
    return `<div class="${cls}" style="${rot}"><svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32" width="28" height="28">${ring}${inner}</svg></div>`;
  }

  function tooltipText(d) {
    const kind = d.vehicle === "plane" ? "Avion" : "Copter";
    const spd = d.groundspeed_m_s != null ? ` · ${d.groundspeed_m_s.toFixed(1)} m/s` : "";
    const alt = d.alt_m != null ? ` · ${d.alt_m.toFixed(0)} m` : "";
    const ph = d.crashed ? " · crash" : d.phase ? ` · ${d.phase}` : "";
    const mesh = StatusPanel.meshLabel(d);
    const miss = StatusPanel.missionLabel(d.mission);
    const batt = Number.isFinite(Number(d.batt_pct))
      ? ` · ${d.batt_rtl ? "RTL " : ""}${Math.round(d.batt_pct)}%`
      : "";
    return `${kind} #${d.sysid} · ${miss}${alt}${ph}${spd}${batt}${mesh}`;
  }

  function ensureMarker(d) {
    let m = markers.get(d.sysid);
    if (!m) {
      const icon = L.divIcon({
        className: "drone-marker-icon",
        html: droneMarkerHtml(d, d.hdg),
        iconSize: [28, 28],
        iconAnchor: [14, 14],
      });
      m = L.marker([d.lat, d.lon], { icon, zIndexOffset: d.role === "target" ? 500 : 100 });
      m.addTo(droneLayer);
      m.bindTooltip(tooltipText(d), { permanent: false });
      m.on("click", (ev) => {
        L.DomEvent.stopPropagation(ev);
        const oe = ev.originalEvent || {};
        window.dispatchEvent(
          new CustomEvent("drone-marker-click", {
            detail: { sysid: d.sysid, shift: !!oe.shiftKey, meta: !!(oe.metaKey || oe.ctrlKey) },
          })
        );
      });
      markers.set(d.sysid, m);
      trails.set(
        d.sysid,
        L.polyline([], { color: d.vehicle === "plane" ? "#5eb8ff" : "#5ecf7a", weight: 2, opacity: 0.55 }).addTo(trailLayer)
      );
    }
    return m;
  }

  function pushTrail(sysid, lat, lon, vehicle) {
    const line = trails.get(sysid);
    if (!line) return;
    const pts = line.getLatLngs();
    const last = pts[pts.length - 1];
    if (last && last.lat === lat && last.lng === lon) return;
    pts.push([lat, lon]);
    if (pts.length > 80) pts.shift();
    line.setLatLngs(pts);
  }

  function ingestTelemetry(drones) {
    const now = performance.now();
    const seen = new Set();
    drones.forEach((d) => {
      if (!hasPos(d)) return;
      seen.add(d.sysid);
      const p = displayPos(d);
      const prev = motion.get(d.sysid);
      motion.set(d.sysid, {
        from: d.crashed ? p : prev ? prev.to : p,
        to: p,
        t0: now,
        dur: d.crashed ? 1 : 120,
        meta: d,
      });
    });
    markers.forEach((m, sid) => {
      if (!seen.has(sid)) {
        droneLayer.removeLayer(m);
        markers.delete(sid);
        const t = trails.get(sid);
        if (t) trailLayer.removeLayer(t);
        trails.delete(sid);
        motion.delete(sid);
      }
    });
  }

  function updateObjectives() {
    objectiveLayer.clearLayers();
    state.objectives.forEach((o) => {
      const g = o.geometry;
      if (o.kind === "orbit" && g.center) {
        L.circle([g.center.lat, g.center.lon], {
          radius: g.radius_m || 200,
          color: colorForState(o.state),
          fillOpacity: 0.05,
        }).addTo(objectiveLayer);
      }
      if (o.kind === "patrol" && g.points?.length && !g.view) {
        L.polyline(g.points.map((p) => [p.lat, p.lon]), { color: colorForState(o.state), dashArray: "4 4" }).addTo(
          objectiveLayer
        );
      }
    });
  }

  function posBySysid() {
    const m = new Map();
    (displayDrones.length ? displayDrones : state.drones || []).forEach((d) => {
      if (d.lat != null && d.lon != null) m.set(d.sysid, [d.lat, d.lon]);
    });
    return m;
  }

  function updateMeshLinks() {
    if (!meshLayer) return;
    meshLayer.clearLayers();
    if (!showMesh) return;
    const mesh = state.mesh || {};
    const links = mesh.links || [];
    const pos = posBySysid();
    let drawn = 0;
    const maxEdges = 120;
    const scored = links
      .slice()
      .sort((a, b) => (a.age_ms || 0) - (b.age_ms || 0) || (b.pkts || 0) - (a.pkts || 0));
    for (const link of scored) {
      if (drawn >= maxEdges) break;
      const a = Number(link.a);
      const b = Number(link.b);
      const pa = pos.get(a) || pos.get(link.a);
      const pb = pos.get(b) || pos.get(link.b);
      if (!pa || !pb) continue;
      if (pa[0] === pb[0] && pa[1] === pb[1]) continue;
      const age = link.age_ms ?? 3000;
      const fresh = Math.max(0.35, 1 - age / 5000);
      const kind = link.kind || "mesh";
      const color =
        kind === "relay" ? "#c9b458" : kind === "submesh" ? "#9b8cff" : kind === "direct" ? "#ff8c5a" : "#6eb5ff";
      const weight = (kind === "mesh" || kind === "submesh" ? 2.5 : 3) + fresh;
      const opacity = 0.55 + fresh * 0.4;
      window.L.polyline([pa, pb], {
        color,
        weight,
        opacity,
        dashArray: kind === "submesh" ? "4 5" : kind === "mesh" ? "6 8" : kind === "relay" ? "2 4" : null,
        interactive: false,
        renderer: map._renderer || undefined,
      }).addTo(meshLayer);
      drawn++;
    }
    if (meshLayer.bringToFront) meshLayer.bringToFront();
  }

  function animateMarkers() {
    const now = performance.now();
    displayDrones = [];
    motion.forEach((m, sysid) => {
      const t = Math.min(1, (now - m.t0) / m.dur);
      const lat = m.from.lat + (m.to.lat - m.from.lat) * t;
      const lon = m.from.lon + (m.to.lon - m.from.lon) * t;
      const d = { ...m.meta, lat, lon };
      displayDrones.push(d);
      const marker = ensureMarker(d);
      marker.setLatLng([lat, lon]);
      const sel = selectedSysids.has(sysid);
      const look = `${sel ? 1 : 0}|${d.crashed ? 1 : 0}|${d.vehicle}|${d.role || ""}`;
      if (marker._look !== look) {
        marker._look = look;
        marker.setIcon(
          L.divIcon({
            className: "drone-marker-icon",
            html: droneMarkerHtml(d, d.hdg),
            iconSize: [28, 28],
            iconAnchor: [14, 14],
          })
        );
      }
      const el = marker.getElement();
      if (el) {
        const wrap = el.querySelector(".drone-svg-wrap");
        if (wrap && d.hdg != null) wrap.style.transform = `rotate(${d.hdg}deg)`;
      }
      marker.setTooltipContent(tooltipText(d));
      marker.setZIndexOffset((d.crashed ? 40 : d.role === "target" ? 500 : 100) + (sel ? 200 : 0));
      if (!d.crashed) pushTrail(sysid, lat, lon, d.vehicle);
    });
    updateMeshLinks();
    View3D.update({ ...state, drones: displayDrones.length ? displayDrones : state.drones });
    requestAnimationFrame(animateMarkers);
  }

  function updateMarkers() {
    ingestTelemetry(state.drones);
    updateObjectives();
    updateMeshLinks();
  }

  let pendingState = null;
  let rafScheduled = false;

  function flushState() {
    rafScheduled = false;
    if (!pendingState) return;
    const s = pendingState;
    pendingState = null;
    state = s;
    View3D.update(s);
    if (typeof s.swarm_launched === "boolean") {
      document.getElementById("btn-takeoff")?.classList.toggle("active", s.swarm_launched);
      document.getElementById("btn-land")?.classList.toggle("active", !s.swarm_launched);
    }
    if (typeof s.target_launched === "boolean") {
      document.getElementById("btn-target-takeoff")?.classList.toggle("active", s.target_launched);
      document.getElementById("btn-target-land")?.classList.toggle("active", !s.target_launched);
    }
    updateMarkers();
    renderGround(s.ground || []);
    StatusPanel.update(s);
  }

  function groundIcon(site) {
    const color = site.destroyed ? "#666" : site.kind === "factory" ? "#d07040" : "#e0b15a";
    const mark = site.kind === "factory"
      ? `<rect x="7" y="14" width="14" height="10" fill="${color}"/><rect x="17" y="6" width="3" height="8" fill="${color}"/>`
      : `<circle cx="16" cy="16" r="4" fill="${color}"/><path d="M16 6 A10 10 0 0 1 26 16" fill="none" stroke="${color}" stroke-width="2"/><path d="M16 10 A6 6 0 0 1 22 16" fill="none" stroke="${color}" stroke-width="2"/>`;
    return L.divIcon({
      className: "ground-marker",
      html: `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32" width="26" height="26">${mark}</svg>`,
      iconSize: [26, 26],
      iconAnchor: [13, 13],
    });
  }

  let groundKey = "";

  function renderGround(sites) {
    if (!groundLayer) return;
    const key = sites
      .map((s) => `${s.id}:${s.destroyed ? 1 : 0}:${s.lat}:${s.lon}:${s.id === selectedGroundId ? 1 : 0}`)
      .join("|");
    if (key === groundKey) return;
    groundKey = key;
    groundLayer.clearLayers();
    const list = document.getElementById("ground-list");
    if (list) list.innerHTML = "";
    if (selectedGroundId && !sites.some((s) => s.id === selectedGroundId && !s.destroyed)) {
      selectedGroundId = null;
    }
    sites.forEach((site) => {
      const marker = L.marker([site.lat, site.lon], { icon: groundIcon(site), zIndexOffset: 400 });
      marker.bindTooltip(`${site.name}${site.destroyed ? " · détruit" : ""}`, { permanent: false });
      marker.on("click", (ev) => {
        L.DomEvent.stopPropagation(ev);
        if (!site.destroyed) selectedGroundId = site.id;
        renderGround(state.ground || []);
      });
      marker.addTo(groundLayer);
      if (!list) return;
      const row = document.createElement("div");
      row.className = `ground-row ${site.kind}${site.destroyed ? " destroyed" : ""}${site.id === selectedGroundId ? " selected" : ""}`;
      row.innerHTML = `<span class="grow">${site.name}</span><span>${site.destroyed ? "détruit" : site.kind === "radar" ? "radar" : "usine"}</span>`;
      const rm = document.createElement("button");
      rm.type = "button";
      rm.className = "tiny";
      rm.textContent = "retirer";
      rm.addEventListener("click", (ev) => {
        ev.stopPropagation();
        post("/api/ground/remove", { id: site.id }).catch((err) => {
          const box = document.getElementById("ai-error");
          if (box) box.textContent = err.message;
        });
      });
      row.appendChild(rm);
      row.addEventListener("click", () => {
        if (site.destroyed) return;
        selectedGroundId = selectedGroundId === site.id ? null : site.id;
        renderGround(state.ground || []);
      });
      list.appendChild(row);
    });
  }

  function onState(s) {
    pendingState = s;
    if (!rafScheduled) {
      rafScheduled = true;
      requestAnimationFrame(flushState);
    }
  }

  async function post(path, body) {
    const r = await fetch(API + path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const text = await r.text();
    let j = {};
    try {
      j = text ? JSON.parse(text) : {};
    } catch {
      if (!r.ok) throw new Error(r.status === 404 ? "API absente — relancer ./scripts/dev.sh" : text.slice(0, 120) || r.statusText);
    }
    if (!r.ok) throw new Error(j.error || r.statusText);
    return j;
  }

  function mapHome() {
    const h = state.home;
    if (h && Number.isFinite(h.lat) && Number.isFinite(h.lon)) return { lat: h.lat, lon: h.lon };
    return { lat: 49.2139, lon: 2.7851 };
  }

  function mapCenter() {
    const c = orbitCenter;
    if (c && Number.isFinite(c.lat) && Number.isFinite(c.lon)) return { lat: c.lat, lon: c.lon };
    return mapHome();
  }

  function buildAssignBody(mission) {
    const sel = StatusPanel.getSelection();
    const tid = state.target_sysid;
    const swarmIds = (sel.sysids || []).filter((id) => id !== tid);
    let selection;
    if (swarmIds.length) selection = { kind: "ids", ids: swarmIds };
    else selection = { kind: "all" };
    const geometry = {};
    if (mission === "orbit" || mission === "hold") {
      geometry.center = mapCenter();
      geometry.radius_m = orbitRadius;
    }
    if (mission === "converge") {
      const site = (state.ground || []).find((g) => g.id === selectedGroundId && !g.destroyed);
      geometry.center = site ? { lat: site.lat, lon: site.lon } : mapCenter();
      geometry.radius_m = orbitRadius;
      if (site) geometry.ground_id = site.id;
    }
    geometry.formation = pendingFormation;
    geometry.spacing_m = formationSpacingM;
    const who = selection.kind === "ids" ? `#${selection.ids.join(",")}` : "all";
    const label = StatusPanel.missionLabel(mission);
    return { selection, mission, geometry, name: `${label} ${pendingFormation} ${who}` };
  }

  function selectionIsOnlyTarget() {
    const sel = StatusPanel.getSelection();
    const tid = state.target_sysid;
    return sel.sysids.length === 1 && sel.sysids[0] === tid;
  }

  function selectionIncludesTarget() {
    return StatusPanel.getSelection().sysids.includes(state.target_sysid);
  }

  function mapView() {
    const b = map.getBounds();
    return { south: b.getSouth(), west: b.getWest(), north: b.getNorth(), east: b.getEast() };
  }

  let viewT = 0;
  function pushView() {
    if (!map) return;
    clearTimeout(viewT);
    viewT = setTimeout(() => {
      post("/api/view", mapView()).catch(() => {});
    }, 200);
  }

  function buildTargetBody(mission) {
    const geometry = { radius_m: 100 };
    if (mission === "patrol") {
      geometry.view = mapView();
    } else {
      geometry.center = mapCenter();
    }
    return { target: true, mission, geometry, name: "Cible " + mission };
  }

  async function applyNow() {
    try {
      if (pendingTarget) {
        await post("/api/mission", buildTargetBody(pendingTarget));
      } else if (selectionIsOnlyTarget()) {
        // sélection cible seule → guider (goto / loiter selon mission essaim)
        const m = pendingMission === "hold" ? "loiter" : "goto";
        await post("/api/mission", buildTargetBody(m));
      } else {
        await post("/api/mission", buildAssignBody(pendingMission || "orbit"));
        // si cible aussi cochée + ordre essaim → goto centre en parallèle
        if (selectionIncludesTarget() && pendingMission) {
          const m = pendingMission === "hold" ? "loiter" : "goto";
          await post("/api/mission", buildTargetBody(m));
        }
      }
      document.getElementById("ai-error").textContent = "";
    } catch (e) {
      document.getElementById("ai-error").textContent = e.message;
    }
  }

  document.querySelectorAll("[data-formation]").forEach((btn) => {
    btn.addEventListener("click", () => {
      pendingFormation = btn.dataset.formation;
      pendingTarget = null;
      document.querySelectorAll("[data-formation]").forEach((b) => b.classList.toggle("active", b === btn));
      applyNow();
    });
  });

  document.querySelectorAll("[data-mission]").forEach((btn) => {
    btn.addEventListener("click", () => {
      pendingMission = btn.dataset.mission;
      pendingTarget = null;
      document.querySelectorAll("[data-mission]").forEach((b) => b.classList.toggle("active", b === btn));
      document.querySelectorAll("[data-target]").forEach((b) => b.classList.remove("active"));
      applyNow();
    });
  });
  document.querySelectorAll("[data-target]").forEach((btn) => {
    btn.addEventListener("click", () => {
      pendingTarget = btn.dataset.target;
      pendingMission = null;
      document.querySelectorAll("[data-target]").forEach((b) => b.classList.toggle("active", b === btn));
      document.querySelectorAll("[data-mission]").forEach((b) => b.classList.remove("active"));
      if (pendingTarget === "patrol") applyNow();
    });
  });

  function targetIds() {
    return state.target_sysids || (state.target_sysid != null ? [state.target_sysid] : []);
  }

  async function swarmFlight(action) {
    // essaim uniquement — jamais les cibles ★
    const tids = new Set(targetIds());
    const sel = StatusPanel.getSelection();
    const byId = new Map((state.drones || []).map((d) => [d.sysid, d]));
    const swarmIds = (sel.sysids || []).filter((id) => {
      if (tids.has(id)) return false;
      const d = byId.get(id);
      return !d || d.satcom || d.mesh_reachable !== false;
    });
    const body = { action };
    if (swarmIds.length) body.sysids = swarmIds;
    await post("/api/swarm", body);
    document.getElementById("btn-takeoff")?.classList.toggle("active", action === "takeoff");
    document.getElementById("btn-land")?.classList.toggle("active", action === "land");
  }

  async function targetFlight(action) {
    const tids = targetIds();
    if (!tids.length) throw new Error("pas de cible");
    await post("/api/swarm", { action, sysids: tids });
    document.getElementById("btn-target-takeoff")?.classList.toggle("active", action === "takeoff");
    document.getElementById("btn-target-land")?.classList.toggle("active", action === "land");
  }

  async function applyTargetGuidance() {
    const mission = pendingTarget || "goto";
    pendingTarget = mission;
    await post("/api/mission", buildTargetBody(mission));
  }

  document.getElementById("btn-spawn-sitl").addEventListener("click", () =>
    post("/api/fleet/spawn", {}).catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );
  document.getElementById("btn-reconnect").addEventListener("click", () =>
    post("/api/mavlink/reconnect", {}).catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );

  async function addFleet(vehicle) {
    const n = Math.max(1, Math.min(50, parseInt(document.getElementById("fleet-add-count").value, 10) || 1));
    try {
      await post("/api/fleet/add", { vehicle, count: n });
      document.getElementById("ai-error").textContent = "";
    } catch (e) {
      document.getElementById("ai-error").textContent = e.message;
    }
  }
  document.getElementById("btn-add-copter").addEventListener("click", () => addFleet("copter"));
  document.getElementById("btn-add-plane").addEventListener("click", () => addFleet("plane"));

  document.getElementById("btn-start-demo").addEventListener("click", async () => {
    try {
      orbitCenter = state.home || orbitCenter;
      pendingMission = "orbit";
      pendingFormation = pendingFormation || "circle";
      await post("/api/mavlink/reconnect", {});
      await swarmFlight("takeoff");
      await post("/api/mission", buildAssignBody("orbit"));
      document.getElementById("ai-error").textContent = "";
      if (state.home) map.setView([state.home.lat, state.home.lon], 15);
    } catch (e) {
      document.getElementById("ai-error").textContent = e.message;
    }
  });

  document.getElementById("btn-takeoff").addEventListener("click", () =>
    swarmFlight("takeoff").catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );
  document.getElementById("btn-land").addEventListener("click", () =>
    swarmFlight("land").catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );

  document.getElementById("btn-target-takeoff")?.addEventListener("click", () =>
    targetFlight("takeoff").catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );
  document.getElementById("btn-target-land")?.addEventListener("click", () =>
    targetFlight("land").catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );
  document.querySelectorAll("#btn-add-radar, #btn-add-factory").forEach((btn) => {
    btn.dataset.ground = btn.id === "btn-add-radar" ? "radar" : "factory";
    btn.addEventListener("click", () => {
      pendingGround = btn.dataset.ground;
      pendingTarget = null;
      document.querySelectorAll("[data-ground]").forEach((b) => b.classList.toggle("active", b === btn));
      const hint = document.getElementById("ground-hint");
      if (hint) hint.textContent = pendingGround === "radar" ? "Clic carte : poser un radar." : "Clic carte : poser une usine.";
    });
  });

  document.getElementById("btn-target-apply")?.addEventListener("click", () =>
    applyTargetGuidance().catch((e) => {
      document.getElementById("ai-error").textContent = e.message;
    })
  );
  document.getElementById("btn-sel-target-panel")?.addEventListener("click", () => {
    document.getElementById("btn-sel-target")?.click();
  });

  document.getElementById("btn-apply").addEventListener("click", () => applyNow());

  document.getElementById("btn-phrase").addEventListener("click", async () => {
    const phrase = document.getElementById("phrase").value.trim();
    if (!phrase) return;
    try {
      await post("/api/phrase", { phrase });
      document.getElementById("ai-error").textContent = "";
    } catch (e) {
      document.getElementById("ai-error").textContent = e.message;
    }
  });

  const mic = document.getElementById("btn-mic");
  if (window.SpeechRecognition || window.webkitSpeechRecognition) {
    const Rec = window.SpeechRecognition || window.webkitSpeechRecognition;
    const rec = new Rec();
    rec.lang = "fr-FR";
    mic.addEventListener("click", () => {
      rec.onresult = (ev) => {
        document.getElementById("phrase").value = ev.results[0][0].transcript;
      };
      rec.start();
    });
  } else mic.disabled = true;

  window.addEventListener("focus-objective", (ev) => {
    const o = ev.detail;
    const g = o.geometry;
    if (g.center) map.setView([g.center.lat, g.center.lon], 15);
    else if (g.points?.[0]) map.setView([g.points[0].lat, g.points[0].lon], 15);
  });

  window.addEventListener("select-drones", (ev) => {
    selectedSysids = new Set((ev.detail || []).map(Number));
  });

  document.getElementById("btn-mesh-toggle")?.addEventListener("click", (ev) => {
    showMesh = !showMesh;
    ev.currentTarget.classList.toggle("active", showMesh);
    ev.currentTarget.textContent = showMesh ? "Mesh ON" : "Mesh OFF";
    updateMeshLinks();
  });

  initMap();
  map.on("moveend zoomend", pushView);
  map.whenReady(pushView);
  orbitCenter = null;
  requestAnimationFrame(animateMarkers);
  if (window.DroneSimuConnectSSE) window.DroneSimuConnectSSE(onState);
  else {
    const es = new EventSource("/api/events");
    es.onmessage = (ev) => onState(JSON.parse(ev.data));
  }
})();
