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
      duty: "Piste ★ hors mesh. Indépendante de l’essaim.",
      cue: "CLIC CARTE = point ★ puis ENGAGER",
    },
    sys: {
      title: "SYS — SYSTÈMES",
      duty: "Effectif, simulateurs, MAVLink, bus mesh. Pas d’ordre de vol.",
      cue: "MAINTENANCE LIAISON",
    },
  };

  const order = ["sit", "cmd", "ops", "tgt", "sys"];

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
