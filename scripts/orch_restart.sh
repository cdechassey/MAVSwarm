#!/usr/bin/env bash
# Arrête main.py (pas SITL) et relance l'orchestrateur.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
PORT="$(.venv/bin/python -c "import yaml; print(yaml.safe_load(open('config.yaml'))['server']['port'])")"
MOCK=0
for a in "$@"; do
  [[ "$a" == "--mock" ]] && MOCK=1
done

if [[ -f .orch.pid ]]; then
  pid="$(cat .orch.pid)"
  if kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
    for _ in {1..20}; do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    kill -9 "$pid" 2>/dev/null || true
  fi
fi
while read -r pid; do
  [[ -n "$pid" ]] && kill "$pid" 2>/dev/null || true
done < <(lsof -ti ":$PORT" 2>/dev/null || true)

mkdir -p logs
date +%s > .dev_revision
ARGS=()
[[ "$MOCK" -eq 1 ]] && ARGS+=(--mock)
if ((${#ARGS[@]})); then
  nohup .venv/bin/python main.py "${ARGS[@]}" >> logs/orchestrator.log 2>&1 &
else
  nohup .venv/bin/python main.py >> logs/orchestrator.log 2>&1 &
fi
echo $! > .orch.pid

for _ in {1..40}; do
  if curl -sf "http://127.0.0.1:${PORT}/api/state" >/dev/null; then
    listen_pid="$(lsof -ti ":$PORT" 2>/dev/null | head -1)"
    [[ -n "$listen_pid" ]] && echo "$listen_pid" > .orch.pid
    echo "orchestrator http://127.0.0.1:${PORT}/viewer/index.html (pid $(cat .orch.pid))"
    exit 0
  fi
  sleep 0.15
done
echo "orchestrator started but /api/state not ready (see logs/orchestrator.log)" >&2
exit 1
