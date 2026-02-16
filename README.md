# dronesimu — essaim SITL

Carte + panneaux d’état, commandes MAVLink, IA via **OpenRouter** (`OPENROUTER_API_KEY`).

## Prérequis

- ArduPilot compilé dans `~/ardupilot` (`./waf copter plane`)
- Python 3.10+

```bash
cd /Users/cyrildechassey/Perso/dronesimu
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

## Lancement

```bash
# Terminal 1 — dev (recommandé) : restart auto + reload UI
export OPENROUTER_API_KEY=sk-or-...   # optionnel
./scripts/dev.sh

# Sans watcher : python main.py puis ./scripts/orch_restart.sh après modif

# Terminal 2 — SITL (après l’orchestrateur)
python sitl/launch.py start

# UI sans SITL (dev)
python main.py --mock
```

Ouvrir http://127.0.0.1:18888/

Arrêt SITL : `python sitl/launch.py stop`

## Config

[`config.yaml`](config.yaml) : effectifs, home, modèle OpenRouter. Monter `copters` / `planes` pour le bench (voir `scripts/bench_scale.py`).

## Scale

Sur M3 16 Go, viser 25–40 véhicules temps réel confortable ; 100 possible avec horloge ralentie (bandeau `sim N×`).
