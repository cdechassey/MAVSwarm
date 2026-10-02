/** Onglet SETUP — capacité, conso, seuil RTL. */
(() => {
  const ids = {
    capacity_wh: "batt-wh",
    copter_w: "batt-copter",
    plane_w: "batt-plane",
    rtl_pct: "batt-rtl",
  };

  function formHasFocus() {
    const el = document.activeElement;
    return !!el && el.closest && el.closest("#sec-setup");
  }

  function fill(batt) {
    if (!batt || formHasFocus()) return;
    for (const [key, id] of Object.entries(ids)) {
      const input = document.getElementById(id);
      if (input && batt[key] != null) input.value = batt[key];
    }
  }

  async function post(path, body) {
    const res = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) throw new Error(data.error || res.statusText);
    return data;
  }

  function read() {
    const out = {};
    for (const [key, id] of Object.entries(ids)) {
      out[key] = Number(document.getElementById(id)?.value);
    }
    return out;
  }

  document.getElementById("btn-batt-save")?.addEventListener("click", async () => {
    try {
      const data = await post("/api/battery", read());
      fill(data.battery);
    } catch (err) {
      console.error(err);
    }
  });

  document.getElementById("btn-batt-charge")?.addEventListener("click", async () => {
    try {
      await post("/api/battery/recharge", {});
    } catch (err) {
      console.error(err);
    }
  });

  window.addEventListener("gcs-state", (ev) => fill(ev.detail?.battery));
})();
