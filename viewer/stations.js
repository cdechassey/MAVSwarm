/** Postes GCS : un rôle visible à la fois. Les ordres restent dans map.js. */
(() => {
  const ROLES = {
    sit: {
      title: "SIT — SITUATION",
      duty: "Image tactique. Lecture : aucun ordre de vol depuis ce poste.",
      cue: "OBSERVATION — postes OPS et TGT pour ordonner",
    },
    cmd: {
      title: "CMD — COMMANDEMENT",
      duty: "Départ d’exercice, objectifs, ordre vocal. Le vol fin est sur OPS et TGT.",
      cue: "CMD — départ exercice ici, conduite sur OPS / TGT",
    },
    ops: {
      title: "OPS — ESSAIM",
      duty: "Quads et avions amis. La cible ★ n’est pas commandée ici.",
      cue: "CLIC CARTE = centre d’orbite ou de tenue",
    },
    tgt: {
      title: "TGT — CIBLE",
      duty: "Piste ★ hors mesh, radars et usines au sol.",
      cue: "CLIC CARTE = point ★, ou poser radar / usine",
    },
    sys: {
      title: "SYS — SYSTÈMES",
      duty: "Effectif, simulateurs, MAVLink, bus mesh. Pas d’ordre de vol.",
      cue: "MAINTENANCE LIAISON",
    },
    setup: {
      title: "SETUP — BATTERIES",
      duty: "Capacité, consommation, seuil RTL. Le SOC est dans la liste.",
      cue: "RÉGLAGES BATTERIE",
    },
    mind: {
      title: "MIND — OPENROUTER",
      duty: "Sessions par SITL, règles JSON, file HTTP. Lecture : aucun ordre de vol.",
      cue: "JOURNAL OPENROUTER — un POST à la fois",
    },
  };

  const order = ["sit", "cmd", "ops", "tgt", "sys", "setup", "mind"];

  function apply(role) {
    if (!ROLES[role]) role = "ops";
    document.body.dataset.role = role;
    try {
      localStorage.setItem("gcs-station", role);
    } catch {
      /* navigation privée */
    }
    document.querySelectorAll("[data-stations]").forEach((el) => {
      const ok = el.dataset.stations.split(/\s+/).includes(role);
      el.hidden = !ok;
    });
    document.querySelectorAll("#role-nav [data-role]").forEach((btn) => {
      const on = btn.dataset.role === role;
      btn.classList.toggle("active", on);
      btn.setAttribute("aria-pressed", on ? "true" : "false");
    });
    const meta = ROLES[role];
    const title = document.getElementById("dock-title");
    const duty = document.getElementById("dock-duty");
    const cue = document.getElementById("map-cue");
    if (title) title.textContent = meta.title;
    if (duty) duty.textContent = meta.duty;
    if (cue) cue.textContent = meta.cue;
    const tracks = document.getElementById("tracks-label");
    if (tracks) tracks.textContent = role === "tgt" ? "Cible" : role === "ops" ? "Essaim" : "Pistes";
    window.dispatchEvent(new CustomEvent("gcs-role", { detail: role }));
    requestAnimationFrame(() => window.dispatchEvent(new Event("resize")));
  }

  document.getElementById("role-nav")?.addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-role]");
    if (btn) apply(btn.dataset.role);
  });

  document.getElementById("phrase")?.addEventListener("keydown", (ev) => {
    if (ev.key === "Enter") document.getElementById("btn-phrase")?.click();
  });

  window.addEventListener("keydown", (ev) => {
    if (ev.metaKey || ev.ctrlKey || ev.altKey) return;
    const tag = document.activeElement?.tagName;
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    const n = order[Number(ev.key) - 1];
    if (!n) return;
    ev.preventDefault();
    apply(n);
  });

  let saved = "ops";
  try {
    saved = localStorage.getItem("gcs-station") || "ops";
  } catch {
    /* ignore */
  }
  apply(saved);

  const DOCK_MIN = 280;
  const DOCK_DEFAULT = 400;
  let dockW = DOCK_DEFAULT;

  function dockMax() {
    const layout = document.querySelector(".layout");
    const w = layout?.clientWidth || window.innerWidth;
    return Math.max(DOCK_MIN, Math.floor(w * 0.72));
  }

  function setDockW(px, persist) {
    const w = Math.round(Math.min(dockMax(), Math.max(DOCK_MIN, px)));
    const changed = w !== dockW;
    dockW = w;
    document.documentElement.style.setProperty("--dock-w", `${w}px`);
    const handle = document.getElementById("dock-resizer");
    if (handle) {
      handle.setAttribute("aria-valuenow", String(w));
      handle.setAttribute("aria-valuemin", String(DOCK_MIN));
      handle.setAttribute("aria-valuemax", String(dockMax()));
    }
    if (persist) {
      try {
        localStorage.setItem("gcs-dock-w", String(w));
      } catch {
        /* ignore */
      }
    }
    if (changed) window.dispatchEvent(new Event("resize"));
    return w;
  }

  function readDockW() {
    try {
      const n = Number(localStorage.getItem("gcs-dock-w"));
      if (Number.isFinite(n) && n >= DOCK_MIN) return n;
    } catch {
      /* ignore */
    }
    return DOCK_DEFAULT;
  }

  setDockW(readDockW(), false);

  const resizer = document.getElementById("dock-resizer");
  if (resizer) {
    resizer.addEventListener("pointerdown", (ev) => {
      if (ev.button != null && ev.button !== 0) return;
      ev.preventDefault();
      const layout = document.querySelector(".layout");
      const startW = layout ? layout.getBoundingClientRect().right - ev.clientX : DOCK_DEFAULT;
      const originX = ev.clientX;
      document.body.classList.add("dock-resizing");
      resizer.setPointerCapture(ev.pointerId);
      const move = (e) => {
        setDockW(startW + (originX - e.clientX), false);
      };
      const up = (e) => {
        resizer.removeEventListener("pointermove", move);
        resizer.removeEventListener("pointerup", up);
        resizer.removeEventListener("pointercancel", up);
        document.body.classList.remove("dock-resizing");
        const cur = parseFloat(getComputedStyle(document.documentElement).getPropertyValue("--dock-w")) || DOCK_DEFAULT;
        setDockW(cur, true);
        if (e.pointerId != null) {
          try {
            resizer.releasePointerCapture(e.pointerId);
          } catch {
            /* déjà relâché */
          }
        }
      };
      resizer.addEventListener("pointermove", move);
      resizer.addEventListener("pointerup", up);
      resizer.addEventListener("pointercancel", up);
    });
    resizer.addEventListener("dblclick", () => setDockW(DOCK_DEFAULT, true));
  }
  window.addEventListener("resize", () => {
    if (document.body.classList.contains("dock-resizing")) return;
    const cur = parseFloat(getComputedStyle(document.documentElement).getPropertyValue("--dock-w")) || readDockW();
    setDockW(cur, false);
  });

  const clock = document.getElementById("hud-clock");
  const tick = () => {
    if (!clock) return;
    const d = new Date();
    const p = (v) => String(v).padStart(2, "0");
    clock.textContent = `${p(d.getUTCHours())}:${p(d.getUTCMinutes())}:${p(d.getUTCSeconds())}Z`;
  };
  tick();
  setInterval(tick, 1000);
})();
