/** Reconnexion SSE + reload auto quand l'orchestrateur redémarre (mode --dev). */
(() => {
  let lastRev = null;

  async function pollRevision() {
    try {
      const r = await fetch("/api/dev/revision", { cache: "no-store" });
      if (!r.ok) return;
      const { rev } = await r.json();
      if (lastRev === null) lastRev = rev;
      else if (rev !== lastRev) window.location.reload();
    } catch {
      /* orchestrateur down */
    }
  }

  setInterval(pollRevision, 700);
  pollRevision();

  window.DroneSimuConnectSSE = function (onState) {
    let delay = 500;
    const connect = () => {
      const es = new EventSource("/api/events");
      es.onmessage = (ev) => {
        delay = 500;
        onState(JSON.parse(ev.data));
      };
      es.onerror = () => {
        es.close();
        setTimeout(connect, delay);
        delay = Math.min(delay * 1.4, 8000);
      };
    };
    connect();
  };
})();
