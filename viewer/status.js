/** Panneaux objectifs / drones — mise à jour sans recréer les lignes. */
const StatusPanel = (() => {
  const objRoot = () => document.getElementById("objectives-list");
  const droneRoot = () => document.getElementById("drones-list");
  const filterSel = () => document.getElementById("drone-filter");
  const objMap = new Map();
  const droneMap = new Map();
  let selectedObjectiveId = null;
  let selectedSysids = new Set();
  let filterObjectiveId = "";
  let stateCache = { objectives: [], drones: [], target_sysid: 100, target_sysids: [100] };

  function stateClass(s) {
    return `state-${s}`;
  }

  function targetIdSet() {
    const ids = stateCache.target_sysids || [stateCache.target_sysid];
    return new Set(ids);
  }

  function isSwarmDrone(d) {
    if (!d) return false;
    if (d.role === "target") return false;
    if (targetIdSet().has(d.sysid)) return false;
    return true;
  }

  function isTargetDrone(d) {
    if (!d) return false;
    return d.role === "target" || targetIdSet().has(d.sysid);
  }

  function isControllable(d) {
    if (!isSwarmDrone(d)) return !!d;
    return !!d.satcom || d.mesh_reachable !== false;
  }

  function isSelectable(d) {
    return isControllable(d);
  }

  function emitSelection() {
    window.dispatchEvent(new CustomEvent("select-drones", { detail: [...selectedSysids] }));
  }

  function syncDroneSelection({ emit = true } = {}) {
    droneMap.forEach((el, sid) => {
      const on = selectedSysids.has(sid);
      el.classList.toggle("selected", on);
      const cb = el.querySelector(".sel");
      if (cb) cb.checked = on;
    });
    const n = selectedSysids.size;
    const ids = [...selectedSysids].sort((a, b) => a - b);
    const label = !n ? "—" : n > 8 ? n + " PISTES" : n + " · " + ids.join(" ");
    document.getElementById("stat-selection").textContent = label;
    if (emit) emitSelection();
  }

  function setSelection(ids) {
    selectedSysids = new Set(
      (ids || []).map(Number).filter((sid) => {
        const d = stateCache.drones?.find((x) => x.sysid === sid);
        return isSelectable(d) || !d;
      })
    );
    syncDroneSelection({ emit: true });
  }

  function toggleSysid(sid, { exclusive = false } = {}) {
    sid = +sid;
    const d = stateCache.drones?.find((x) => x.sysid === sid);
    if (d && !isSelectable(d)) return;
    if (exclusive) {
      selectedSysids = selectedSysids.has(sid) && selectedSysids.size === 1 ? new Set() : new Set([sid]);
    } else if (selectedSysids.has(sid)) selectedSysids.delete(sid);
    else selectedSysids.add(sid);
    syncDroneSelection({ emit: true });
  }

  function ensureObjective(o) {
    let el = objMap.get(o.id);
    if (!el) {
      el = document.createElement("div");
      el.className = "obj-card";
      el.dataset.id = o.id;
      el.innerHTML = `<div class="name"></div><div class="meta"></div><div class="progress"><span></span></div>`;
      el.addEventListener("click", () => {
        selectedObjectiveId = el.dataset.id;
        document.querySelectorAll(".obj-card").forEach((c) => c.classList.toggle("selected", c.dataset.id === el.dataset.id));
        const obj = stateCache.objectives.find((x) => x.id === el.dataset.id);
        if (obj) window.dispatchEvent(new CustomEvent("focus-objective", { detail: obj }));
      });
      objRoot().appendChild(el);
      objMap.set(o.id, el);
    }
    return el;
  }

  function ensureDrone(d) {
    let el = droneMap.get(d.sysid);
    if (!el) {
      const sid = +d.sysid;
      const target = isTargetDrone(d);
      el = document.createElement("div");
      el.className = "drone-row" + (target ? " is-target" : "");
      el.dataset.sysid = sid;
      el.innerHTML =
        `<label class="sel-wrap" title="${target ? "Sélectionner la cible ★" : "Sélectionner"}">` +
        `<input type="checkbox" class="sel" /></label>` +
        `<span class="sid-col"><span class="hb" aria-hidden="true"><svg viewBox="0 0 32 12" width="32" height="12"><path class="hb-line" d="M0 6 H6 L8 2 L10 10 L12 6 H32" fill="none" stroke-width="1.5"/></svg></span><span class="sid"></span></span>` +
        `<span class="info"><span class="head"><span class="rtf"></span></span><span class="line"></span><span class="tel"></span></span>`;
      const cb = el.querySelector(".sel");
      cb.addEventListener("click", (ev) => ev.stopPropagation());
      cb.addEventListener("change", () => {
        if (cb.checked) selectedSysids.add(sid);
        else selectedSysids.delete(sid);
        syncDroneSelection({ emit: true });
      });
      el.addEventListener("click", (ev) => {
        if (ev.target.closest(".sel-wrap")) return;
        toggleSysid(sid, { exclusive: !ev.shiftKey && !ev.metaKey && !ev.ctrlKey });
      });
      droneRoot().appendChild(el);
      droneMap.set(sid, el);
    }
    return el;
  }

  let filterSignature = "";

  function updateFilterOptions(objectives) {
    const sig = objectives.map((o) => `${o.id}:${o.name}`).join("|");
    if (sig === filterSignature) return;
    filterSignature = sig;
    const sel = filterSel();
    const cur = sel.value;
    sel.replaceChildren();
    const all = document.createElement("option");
    all.value = "";
    all.textContent = "Tous";
    sel.appendChild(all);
    objectives.forEach((o) => {
      const opt = document.createElement("option");
      opt.value = o.id;
      opt.textContent = o.name;
      sel.appendChild(opt);
    });
    if ([...sel.options].some((opt) => opt.value === cur)) sel.value = cur;
    else sel.value = "";
  }

  filterSel().addEventListener("change", () => {
    filterObjectiveId = filterSel().value;
    if (renderLast) renderLast();
  });

  let renderLast = null;

  function update(state) {
    stateCache = state;
    updateFilterOptions(state.objectives);
    const ids = new Set(state.objectives.map((o) => o.id));
    objMap.forEach((el, id) => {
      if (!ids.has(id)) {
        el.remove();
        objMap.delete(id);
      }
    });
    state.objectives.forEach((o) => {
      const el = ensureObjective(o);
      el.querySelector(".name").textContent = o.name;
      const p = o.progress || { arrived: 0, assigned: 0 };
      const meta = el.querySelector(".meta");
      const form = o.geometry?.formation ? ` · ${o.geometry.formation}` : "";
      const metaText = `${o.state} · ${o.kind}${form} · ${p.arrived}/${p.assigned}`;
      if (meta.dataset.v !== metaText) {
        meta.dataset.v = metaText;
        meta.innerHTML = `<span class="${stateClass(o.state)}">${o.state}</span> · ${o.kind}${form} · ${p.arrived}/${p.assigned}`;
      }
      const pct = p.assigned ? (100 * p.arrived) / p.assigned : 0;
      const bar = el.querySelector(".progress > span");
      const pw = pct + "%";
      if (bar.style.width !== pw) bar.style.width = pw;
    });

    const drones = state.drones.filter((d) => {
      if (d.role === "target") return true;
      if (!filterObjectiveId) return true;
      return d.objective_id === filterObjectiveId;
    });
    const dsids = new Set(drones.map((d) => d.sysid));
    droneMap.forEach((el, sid) => {
      if (!dsids.has(sid)) {
        el.remove();
        droneMap.delete(sid);
      }
    });
    const fmt = (v, dec = 0) => (v != null && Number.isFinite(v) ? v.toFixed(dec) : "—");
    drones.forEach((d) => {
      const el = ensureDrone(d);
      const swarm = isSwarmDrone(d);
      const controllable = isControllable(d);
      const cb = el.querySelector(".sel");
      if (cb) {
        cb.disabled = !controllable;
        cb.title = controllable ? "" : "Hors mesh, sans SATCOM";
        if (!controllable) selectedSysids.delete(+d.sysid);
        cb.checked = selectedSysids.has(+d.sysid);
      }
      el.title = controllable ? "" : "Hors mesh, sans SATCOM — non commandable";
      el.classList.toggle("is-target", !swarm);
      el.classList.toggle("satcom", !!d.satcom);
      el.classList.toggle("mesh-lost", swarm && d.mesh_reachable === false);
      el.classList.toggle("mesh-tx", !!d.mesh_tx && d.mesh_reachable !== false);
      const hbAge = d.heartbeat_age_ms ?? -1;
      el.classList.toggle("link-off", !d.linked);
      el.classList.remove("hb-live", "hb-stale", "hb-dead");
      if (!d.linked || hbAge < 0) el.classList.add("hb-dead");
      else if (hbAge < 2000) el.classList.add("hb-live");
      else el.classList.add("hb-stale");
      const period = Math.max(0.45, Math.min(1.4, hbAge / 1000 + 0.35));
      el.style.setProperty("--hb-period", `${period}s`);
      const rtf = el.querySelector(".rtf");
      const ready = !!d.ready_to_fly;
      rtf.textContent = ready ? "PRÊT" : "PAS PRÊT";
      rtf.className = "rtf " + (ready ? "ready" : "not-ready");
      el.querySelector(".sid").textContent = d.sysid;
      const miss = d.mission || "—";
      const line = el.querySelector(".line");
      const tel = el.querySelector(".tel");
      const meshBit = !isSwarmDrone(d)
        ? " · hors mesh"
        : d.satcom
          ? " · SAT"
          : d.mesh_reachable === false
            ? " · cherche signal"
            : ` · mesh↔${d.mesh_peers ?? 0}`;
      const lineText =
        `${d.vehicle}${d.role === "target" ? " ★" : ""} · ${miss} · ${d.phase}` +
        meshBit +
        (d.arrived ? " ✓" : "");
      const arm = d.armed ? "armé" : "moteur off";
      const telText = `alt ${fmt(d.alt_m, 0)} m · cap ${fmt(d.hdg, 0)}° · ${fmt(d.groundspeed_m_s, 1)} m/s · ${arm}` +
        (d.linked ? "" : " · hors ligne");
      if (line.textContent !== lineText) line.textContent = lineText;
      if (tel.textContent !== telText) tel.textContent = telText;
    });
    let extra = "";
    if (state.stats.linked < state.stats.total) extra = "LIAISON INCOMPLÈTE — poste SYS";
    else if (!state.swarm_launched) extra = "ESSAIM AU SOL — poste OPS";
    const pend = state.stats.spawn_pending > 0 ? ` · FILE ${state.stats.spawn_pending}` : "";
    document.getElementById("stat-links").textContent =
      `${state.stats.linked}/${state.stats.total}${pend}`;
    const sitlEl = document.getElementById("stat-sitl");
    if (sitlEl) {
      sitlEl.textContent =
        state.stats.sitl_total != null ? `${state.stats.sitl_up ?? 0}/${state.stats.sitl_total}` : "—";
    }
    const cue = document.getElementById("stat-cue");
    if (cue) cue.textContent = extra;
    document.getElementById("stat-ratio").textContent = `${state.stats.realtime_ratio}×`;
    const mesh = state.mesh || {};
    const sm = document.getElementById("stat-mesh");
    if (sm) {
      if (!mesh.enabled) sm.textContent = "OFF";
      else {
        const nL = mesh.n_links ?? state.stats?.mesh_links ?? 0;
        const age = mesh.last_pkt_age_ms;
        const live = age != null && age >= 0 && age < 3000;
        const tx = Object.keys(mesh.transmitters || {}).length;
        sm.textContent = live ? `${nL} LIENS · ${tx} TX` : `${nL} · SILENCE`;
      }
    }
    const tgt = (state.drones || []).find(isTargetDrone);
    const st = document.getElementById("stat-target");
    const ts = document.getElementById("target-status");
    if (tgt) {
      const fly = state.target_launched ? "EN VOL" : "SOL";
      const arm = tgt.armed ? "armé" : "désarmé";
      const alt = tgt.alt_m != null ? `${tgt.alt_m.toFixed(0)} m` : "—";
      const line =
        `#${tgt.sysid} · ${fly} · ${tgt.phase || "—"} · ${tgt.mode || "—"} · ${arm} · ${alt}` +
        (tgt.linked ? "" : " · hors ligne");
      if (st) st.textContent = fly;
      if (ts) ts.textContent = line;
    } else {
      if (st) st.textContent = "ABSENTE";
      if (ts) ts.textContent = "Pas de drone cible";
    }
    const ms = document.getElementById("mesh-summary");
    if (ms && mesh.enabled) {
      ms.textContent =
        `${mesh.mcast || "multicast"} · ${mesh.packets_total || 0} pkts · ` +
        `${mesh.n_links || 0} liens actifs (sélection filtre les tirets)`;
    }
    const fs = document.getElementById("fleet-summary");
    if (fs && state.fleet) {
      fs.textContent = `${state.fleet.copters} quad(s) · ${state.fleet.planes} avion(s) · ${state.fleet.swarm} essaim`;
    }
    let pruned = false;
    for (const sid of [...selectedSysids]) {
      if (!state.drones.some((d) => d.sysid === sid)) {
        selectedSysids.delete(sid);
        pruned = true;
      }
    }
    syncDroneSelection({ emit: pruned });
    renderLast = () => update(state);
  }

  document.getElementById("btn-sel-all")?.addEventListener("click", () => {
    const drones = (stateCache.drones || []).filter(isSwarmDrone);
    const visible = filterObjectiveId
      ? drones.filter((d) => d.objective_id === filterObjectiveId)
      : drones;
    setSelection(visible.map((d) => d.sysid));
  });
  document.getElementById("btn-sel-none")?.addEventListener("click", () => setSelection([]));
  document.getElementById("btn-sel-quads")?.addEventListener("click", () => {
    setSelection((stateCache.drones || []).filter((d) => isSwarmDrone(d) && d.vehicle === "copter").map((d) => d.sysid));
  });
  document.getElementById("btn-sel-planes")?.addEventListener("click", () => {
    setSelection((stateCache.drones || []).filter((d) => isSwarmDrone(d) && d.vehicle === "plane").map((d) => d.sysid));
  });
  document.getElementById("btn-sel-target")?.addEventListener("click", () => {
    const t = (stateCache.drones || []).find(isTargetDrone);
    setSelection(t ? [t.sysid] : []);
  });

  window.addEventListener("drone-marker-click", (ev) => {
    const { sysid, shift, meta } = ev.detail || {};
    if (sysid == null) return;
    toggleSysid(sysid, { exclusive: !(shift || meta) });
  });

  window.addEventListener("gcs-role", (ev) => {
    const role = ev.detail;
    if (role === "ops") {
      setSelection(
        [...selectedSysids].filter((sid) => {
          const d = stateCache.drones?.find((x) => x.sysid === sid);
          return !d || isSwarmDrone(d);
        })
      );
    } else if (role === "tgt") {
      const t = (stateCache.drones || []).find(isTargetDrone);
      setSelection(t ? [t.sysid] : []);
    }
  });

  return {
    update,
    getSelection: () => ({
      sysids: [...selectedSysids],
      objectiveId: selectedObjectiveId,
    }),
    setSelection,
    toggleSysid,
    selectAllSwarm: (drones) => setSelection((drones || []).filter(isSwarmDrone).map((d) => d.sysid)),
    clearSelection: () => setSelection([]),
  };
})();
