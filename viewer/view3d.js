/** Vue 3D — barres d'altitude (Canvas 2D, fiable sans WebGL). */
const View3D = (() => {
  const canvas = document.getElementById("view3d");
  if (!canvas) return { update: () => {} };

  const parent = canvas.parentElement;
  const ctx = canvas.getContext("2d");
  if (!ctx) return { update: () => {} };

  function resize() {
    if (!parent) return;
    const r = parent.getBoundingClientRect();
    const w = Math.max(160, (r.width || 300) | 0);
    const h = Math.max(100, (r.height || 140) | 0);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
  }
  if (parent && typeof ResizeObserver !== "undefined") {
    new ResizeObserver(() => {
      resize();
    }).observe(parent);
  }
  resize();

  function color(d) {
    if (d.crashed) return "#8b9384";
    if (d.role === "target") return "#ff6666";
    if (d.vehicle === "plane") return "#6eb8ff";
    return "#6ecf7a";
  }

  function update(state) {
    resize();
    const w = canvas.width;
    const h = canvas.height;
    const drones = (state.drones || []).slice().sort((a, b) => a.sysid - b.sysid);
    const pad = 8;
    const floor = h - pad - 4;

    ctx.fillStyle = "#0c1014";
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = "#2a3544";
    ctx.lineWidth = 1;
    for (let y = floor; y > pad + 20; y -= 28) {
      ctx.beginPath();
      ctx.moveTo(pad, y);
      ctx.lineTo(w - pad, y);
      ctx.stroke();
    }
    ctx.fillStyle = "#3d4f66";
    ctx.fillRect(pad, floor, w - 2 * pad, 2);

    if (!drones.length) {
      ctx.fillStyle = "#8b9cb3";
      ctx.font = "11px system-ui,sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("En attente télémétrie…", w / 2, h / 2);
      return;
    }

    let maxAlt = 40;
    drones.forEach((d) => {
      maxAlt = Math.max(maxAlt, d.alt_m || 0, d.target_alt_m || 50);
    });

    const n = drones.length;
    const slot = (w - 2 * pad) / n;
    const chartH = floor - pad - 16;

    drones.forEach((d, i) => {
      const alt = Math.max(0, d.alt_m || 0);
      const bh = Math.max(6, (alt / maxAlt) * chartH);
      const x = pad + i * slot + slot * 0.15;
      const bw = slot * 0.7;
      const y = floor - bh;

      const g = ctx.createLinearGradient(x, y, x, floor);
      const c = color(d);
      g.addColorStop(0, c);
      g.addColorStop(1, c + "55");
      ctx.fillStyle = g;
      ctx.fillRect(x, y, bw, bh);

      ctx.strokeStyle = d.crashed ? "#8b9384" : d.ready_to_fly ? "#6bcf7f" : "#ff6b6b";
      ctx.lineWidth = 1;
      ctx.strokeRect(x, y, bw, bh);

      ctx.fillStyle = "#e8eaed";
      ctx.font = "bold 10px system-ui,sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(String(d.sysid), x + bw / 2, floor + 12);

      ctx.fillStyle = "#a8b8cc";
      ctx.font = "9px system-ui,sans-serif";
      ctx.fillText(`${Math.round(alt)} m`, x + bw / 2, y - 3);
    });

    ctx.fillStyle = "#6b7c93";
    ctx.font = "9px system-ui,sans-serif";
    ctx.textAlign = "right";
    ctx.fillText(`max ${Math.round(maxAlt)} m`, w - pad, pad + 10);
  }

  return { update };
})();
