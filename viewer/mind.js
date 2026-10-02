/** Poste MIND — journal OpenRouter et sessions par SITL. */
const MindPanel = (() => {
  const sessRoot = () => document.getElementById("mind-sessions");
  const callRoot = () => document.getElementById("mind-calls");
  const sessMap = new Map();
  const callMap = new Map();

  function fmtAge(s) {
    if (s == null || !Number.isFinite(s)) return "jamais";
    if (s < 1) return "<1 s";
    if (s < 60) return `${Math.round(s)} s`;
    return `${Math.round(s / 60)} min`;
  }

  function clock(t) {
    if (!t) return "—";
    const d = new Date(t * 1000);
    const p = (v) => String(v).padStart(2, "0");
    return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
  }

  function rulesLine(rules) {
    if (!rules || typeof rules !== "object") return "—";
    const bits = [
      `dist ${rules.w_dist}`,
      `batt ${rules.w_batt}`,
      `foule ${rules.w_crowd}`,
      `max ${rules.max_per_target}`,
    ];
    if (Array.isArray(rules.order)) bits.push(rules.order.slice(0, 3).join(">"));
    return bits.join(" · ");
  }

  function ensureSess(s) {
    let el = sessMap.get(s.sysid);
    if (el) return el;
    el = document.createElement("article");
    el.className = "mind-row";
    el.innerHTML =
      `<div class="sid">#${s.sysid}</div>` +
      `<div><span class="line"></span><span class="tel"></span><span class="facts"></span></div>`;
    sessMap.set(s.sysid, el);
    sessRoot()?.appendChild(el);
    return el;
  }

  function callKey(c) {
    return `${c.t}|${c.kind}|${c.sysid ?? ""}`;
  }

  function ensureCall(c) {
    const k = callKey(c);
    let el = callMap.get(k);
    if (el) return el;
    el = document.createElement("article");
    el.className = "mind-row call";
    el.dataset.k = k;
    el.innerHTML = `<div class="sid ok">—</div><div><span class="line"></span><span class="tel"></span><span class="facts"></span></div>`;
    callMap.set(k, el);
    callRoot()?.appendChild(el);
    return el;
  }

  function update(state) {
    const mind = state.mind || {};
    const st = document.getElementById("mind-status");
    const meta = document.getElementById("mind-meta");
    const hud = document.getElementById("stat-mind");
    const chip = document.getElementById("chip-mind");
    const status = mind.status || "—";
    if (st) st.textContent = status;
    if (meta) {
      const q = mind.queue ? ` · file ${mind.queue}` : "";
      const fly = mind.inflight
        ? ` · en cours ${mind.inflight.kind}${mind.inflight.sysid != null ? " #" + mind.inflight.sysid : ""}`
        : "";
      meta.textContent =
        `${mind.enabled === false ? "off" : "on"} · ${mind.model || "—"} · ` +
        `clé ${mind.key ? "oui" : "non"} · timeout ${mind.timeout_s ?? "—"} s · ` +
        `intervalle ${mind.interval_s ?? "—"} s${q}${fly}`;
    }
    if (hud) {
      hud.textContent = !mind.enabled
        ? "OFF"
        : mind.busy
          ? "POST"
          : mind.key
            ? "OK"
            : "NO KEY";
    }
    chip?.classList.toggle("mind-nokey", mind.enabled !== false && !mind.key);
    chip?.classList.toggle("mind-busy", !!mind.busy);
    chip?.classList.toggle("mind-err", !!(mind.calls || []).some((c) => c.ok === false) && !mind.busy && mind.key);

    const sessions = mind.sessions || [];
    const live = new Set(sessions.map((s) => s.sysid));
    sessMap.forEach((el, sid) => {
      if (!live.has(sid)) {
        el.remove();
        sessMap.delete(sid);
      }
    });
    sessions.forEach((s) => {
      const el = ensureSess(s);
      el.classList.toggle("queued", !!s.queued);
      el.classList.toggle("err", !!s.error);
      const wait = s.queued
        ? "file"
        : s.mission !== "converge"
          ? "idle"
          : s.error
            ? "bloqué"
            : s.dirty
              ? "à envoyer"
              : "idle";
      const miss = s.mission || "—";
      const line =
        `${miss} · mesh ${s.mesh_id ?? 0} · ${wait}` +
        (s.error ? ` · ${s.error}` : "") +
        ` · prompt ${fmtAge(s.prompt_age_s)}`;
      const tel = rulesLine(s.rules);
      const facts = s.reply ? `règles ${s.reply}` : s.facts || "";
      const lineEl = el.querySelector(".line");
      const telEl = el.querySelector(".tel");
      const factsEl = el.querySelector(".facts");
      if (lineEl.textContent !== line) lineEl.textContent = line;
      if (telEl.textContent !== tel) telEl.textContent = tel;
      if (factsEl.textContent !== facts) factsEl.textContent = facts;
    });
    if (!sessions.length && sessRoot()) {
      sessMap.forEach((el) => el.remove());
      sessMap.clear();
    }

    const calls = mind.calls || [];
    const callKeys = new Set(calls.map(callKey));
    callMap.forEach((el, k) => {
      if (!callKeys.has(k)) {
        el.remove();
        callMap.delete(k);
      }
    });
    const root = callRoot();
    calls.forEach((c) => {
      const el = ensureCall(c);
      el.classList.toggle("ok", c.ok === true);
      el.classList.toggle("err", c.ok === false);
      const sid = c.sysid != null ? ` #${c.sysid}` : "";
      const ms = c.ms != null ? ` ${c.ms} ms` : "";
      const mark = el.querySelector(".sid");
      const tag = c.ok ? "OK" : "ERR";
      if (mark.textContent !== tag) mark.textContent = tag;
      const line = `${clock(c.t)} · ${c.kind || "chat"}${sid}${ms}` + (c.error ? ` · ${c.error}` : "");
      const lineEl = el.querySelector(".line");
      const telEl = el.querySelector(".tel");
      const factsEl = el.querySelector(".facts");
      if (lineEl.textContent !== line) lineEl.textContent = line;
      const user = c.user ? `→ ${c.user}` : "";
      if (telEl.textContent !== user) telEl.textContent = user;
      const reply = c.reply ? `← ${c.reply}` : "";
      if (factsEl.textContent !== reply) factsEl.textContent = reply;
    });
    if (root) calls.forEach((c) => root.appendChild(ensureCall(c)));
  }

  return { update };
})();
