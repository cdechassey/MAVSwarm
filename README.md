# MavSwarm — SITL swarm

Ground control station (GCS) and Python orchestrator for a simulated ArduPilot swarm. The UI states the frame: **SITL exercise, not operational**. Nothing here is a weapon system or a certified autopilot. “Strikes”, the radio, and the battery are simulator rules.

The repo flies quads (and planes, if you add them) in SITL, draws them on a map, and gives them four missions: orbit, hold, supervised intercept, autonomous intercept. Targets are other SITL vehicles, outside the swarm, plus ground sites (radar, factory) that have no SITL process. In autonomous mode each drone runs a local auction; an elected lead can, through a language model, lock an assignment by groups. Fine guidance stays in ArduPilot (`GUIDED`, `FOLLOW`, `RTL`).

## Results

What the loop produces with the default configuration (`config.yaml`):

- **Ten quads** on pads 1 m apart (rows of 10), home at the town hall of Fresnoy-le-Luat (49.21390 °N, 2.78510 °E, 97 m AMSL). **Four target planes** from sysid 100, outside the mesh. No friendly planes while `planes` stays 0.
- **Takeoff and landing are separate from the mission.** Assigning an orbit or an intercept does not arm. Only the OPS station launches the swarm; only the TGT station launches the targets.
- **Climb is held until 85% of the target altitude** (50 m base for a quad, 120 m for a plane, +3 m per slot). During that climb there is no `FOLLOW` and no `set_position`: those commands would cancel `NAV_TAKEOFF`.
- **Four formations** (square, circle, spiral, star), kept in orbit and in hold. Default spacing is 35 m.
- **Intercept.** The drone switches to `FOLLOW` on the elected target. Dash speed is pushed after takeoff: plane at 20 m/s, quad at 3× that cruise (60 m/s), with a max attitude angle of 70° because the SITL default (30°) caps speed around 10 m/s. At boot, `WP_SPD` stays at 10 m/s for the climb.
- **Strike at 15 m.** The nearest hunter already airborne (relative altitude ≥ 5 m, so it does not “hit” a neighbour on the pad) and the target are marked crashed. The matching SITL is stopped. A ground site is marked destroyed, with no second process. When no live target remains, the other drones drop the intercept mission and the objective becomes `reached`.
- **Radio capped at 200 m**, while SITL multicast has no range. A drone with no RF path to the SAT gateway ignores the mission and, in the air, searches for the signal. Neighbours are pushed at least 15 m apart, except during intercept. Blue dashes on the map are the SAT mesh, purple ones a sub-mesh. The target is not on the mesh.
- **Simulated battery, not ArduPilot’s.** 400 Wh, 900 W for a quad, 250 W for a plane, discharge only while airborne. Forced return (`RTL`) starts at 20%. With these constants a quad empties its reserve in 400 / 900 h ≈ **27 min**, and crosses the RTL threshold after 80% of that time, about **21 min** of flight. A plane lasts 400 / 250 h = **1 h 36** to empty, and about **1 h 17** before RTL. `battery.json` overrides these defaults when it exists.
- **Empty task book → RTL without landing**, regrouping toward the pad or the SAT gateway: mesh lost, or no target left. The battery RTL is a real `RTL` mode.
- **Mind at 20 Hz without waiting for the model.** The OpenRouter call is off the tick, one POST at a time, at most every 20 s per session, 20 s timeout. If it fails, the default rules keep running the auction.
- **Two intercept regimes.**
  - *Supervised*: the local auction (ETA, untouched targets, one hunter per target) chooses. The model only retouches the weights.
  - *Autonomous*: the same auction, plus a lead plan. Each mesh member gets at most one live target and a group name. Two distinct names become two sub-swarms, each with its own lead after the split. The plan does not drop a target that is still alive, and does not move a drone from one group to another while its target exists.
- **Plain-language order** (CMD station): a sentence becomes mission or target-guidance JSON. It does not arm and it does not take off. Without `OPENROUTER_API_KEY`, interpretation is refused; the rest of the GCS still works.
- **Clock.** The `SIM` chip shows the ratio between the intended step (50 ms, i.e. 20 Hz) and the time the tick actually took, capped at 10×. That is not the SITL `speedup`. `sitl.speedup` slows ArduPilot physics; it does not reduce RAM.

None of these figures is a flight-test campaign. They are the constants in the code and what those constants imply. `scripts/bench_scale.py` only reads the RSS of an already running `arducopter` and the snapshot ratio: it does not resize the fleet.

## Architecture

```
GCS (viewer/)  --HTTP/SSE-->  orchestrator (fleet/)  --MAVLink TCP-->  SITL ArduPilot
                                    |                         |
                                    | range filter, auction   | AP_SwarmMesh
                                    +---- UDP multicast bus --+
                                    |
                                    +-- one POST at a time --> OpenRouter
```

| Layer | Role |
| --- | --- |
| `main.py` | Entry point. Re-execs the `.venv` Python when it exists. `--mock` without SITL, `--dev` for UI reload. |
| `fleet/orchestrator.py` | ~20 Hz tick, state, HTTP, link heal, strike, battery, radio. |
| `fleet/agent.py` | Flight phase, formation slot, `FOLLOW` / `GUIDED` / `RTL`. |
| `fleet/link.py` | Only module that transmits to a SITL. TCP `SERIAL0`, no pymavlink autoreconnect. |
| `fleet/mind.py` | One session per vehicle. Auction, sharing, mesh decision. Model-call queue. |
| `fleet/director.py` | Lead plan: election, sanitize, reconcile with the previous report. |
| `fleet/ai.py` | OpenRouter client. Global lock: the operator phrase and the minds share one queue. |
| `sitl/launch.py` | Kills every ArduPilot process on the machine, then starts the roster. |
| `viewer/` | Leaflet map, stations, altitude profile. No framework. |

The server listens on `127.0.0.1:18888`. No authentication: the local machine is the boundary.

## Flight procedure

1. **Pads.** The roster comes from `config.yaml`, unless `.fleet.runtime.json` exists (additions made from the SYS station). Sysids 1… are friendlies; targets occupy `target_sysid` + i (100…103 by default) and are skipped when numbering quads. SITL instance `n` speaks TCP on `5760 + 10n`.
2. **SITL launch.** `python sitl/launch.py start` first signals **every** ArduPilot / SITL process on the machine, not only this repo’s. It requires the orchestrator to already answer `/api/health`, then posts `/api/mavlink/reconnect`. `--reset` changes nothing: the wipe already happens.
3. **Link.** One TCP client per `SERIAL0`. A socket still `ESTABLISHED` but without a heartbeat freezes the tick if it is read blocking: connect is short, close sends an RST, and the orchestrator decides a reset then a respawn. Heartbeat fresh under 6 s, warning at 12 s, socket reset after 8 s of silence. At most one reconnect per tick. Up to 40 vehicles, every link is polled each tick; beyond that, 40 per tick round-robin.
4. **Takeoff** (`/api/swarm`, takeoff action). Quad: climb sequence, retry every 4 s if the ack is not accepted or in progress. Plane: every 8 s. The vehicle is released only at 85% of altitude, or if the climb was already latched and relative altitude stays ≥ 2 m. Landing is the reverse action; a vehicle still high gets `RTL` (plane) or a landing on its pad (quad).
5. **Swarm mission** (`orbit`, `converge`, `autonomous`, `hold`). Selection is `all`, `quads`, `planes`, or a sysid list. Orbit requires a centre (map click). Formation and spacing live in the geometry. The objective goes from `draft` to `assigned`, then `active` as soon as one drone has arrived, then `reached` when every assignee has arrived — or, on intercept, when the last target falls.
6. **Target guidance** (`patrol`, `loiter`, `goto`), TGT station only. Patrol wanders inside the GCS screen rectangle (`geometry.view`), falling back to four North/East metre points if the screen has not been sent yet. Patrol altitude between 70 and 180 m, dwells of 5 to 22 s, loiter of 40 to 240 m. `loiter` and `goto` require a centre or points.
7. **Intercept, on the drone.** If the mind is on and no target is elected, the quad stays in `GUIDED` (eight ticks of grace, ~0.4 s, so it does not oscillate `FOLLOW` ↔ `GUIDED`). Otherwise `FOLL_SYSID` receives the elected air sysid, or synthetic sysid 90 for a ground site, and the mode becomes `FOLLOW`. Follow offsets are zero: the drone seeks contact, not a formation behind the target. The target position is fed back in (`feed_target`). A ground site is also sent as a tunnel designation to the gateway.
8. **Off the radio link and with nothing to do**, an airborne vehicle orbits in search of the signal instead of flying the mission.
9. **Crash.** The orchestrator pins the wreck, forgets the target in the mind sessions, and stops the SITL. A crashed sysid is no longer a neighbour, a relay, or a radio root. If the gateway (sysid 1) falls, the SAT root becomes the smallest sysid still alive.

## Mind: auction, then model

The tick does not call the model. `_eval` applies JSON rules, by default:

| Rule | Default | Effect |
| --- | --- | --- |
| `w_eta` | 1 | Weight of estimated time to intercept |
| `w_dist` | 0.2 | Weight of distance (ETA × speed, floor 1 m/s) |
| `w_crowd` | 0.8 | Penalty per hunter already engaged |
| `w_virgin` | 2 | Bonus if nobody has claimed the target |
| `w_batt` | 0.2 | A full drone accepts a slightly worse score |
| `w_close` | 0.25 | Bonus if range is decreasing |
| `max_per_target` | 1 | Hunter cap; a second joins only if it is idle and the first hunter’s ETA exceeds `backup_if_eta_s` (12 s) |
| `release_if_crowd_gt` | 2 | Drops the target if the crowd exceeds this and this drone is not the smallest sysid in the group |
| `submesh_if_dist_m` | 180 | Outside a lead plan: leaves the SAT mesh if the target is far, the link to the gateway is stretched, and peers are present |
| `order` | claim, release, share, leave, form, rejoin | Actions run in list order |

The lowest score wins. The current target is kept while it stays within a factor 1.25 of the best score: no zigzag every tick. A claim heard on the radio expires after 1.5 s.

Each drone “sees” a target only inside `sensor_range_m` (600 m), unless it has the SAT role (`satcom`) or it was already holding that target. Positions, claims, and batteries travel on the mesh (TTL 3): a drone can therefore pursue a target it no longer detects itself, as long as the rumour holds. Sharing is cooled to one emission every 0.5 s.

### What the model adds

Default model: `meta-llama/llama-3.2-3b-instruct` via OpenRouter. Temperature 0.2 (wing or supervised intercept) or 0.3 (lead). Reply capped at 400 tokens for the mind, 250 for an operator phrase. Text is parsed by taking the first JSON object; `sanitize_rules` clamps weights to [0, 5] and ignores unknown keys. If the reply is the prompt’s example schema, the weights stay at the defaults: **the auction does not change**.

In autonomous mode only, the mesh lead may return `scenario`, `intent`, and `groups` (name, role, sysids, target). `sanitize_plan` drops any sysid outside the mesh and any target absent from the live set. That plan:

- forces `plan_target`: the auction does not re-pick this target;
- forbids dropping the assigned target because a peer has a better ETA;
- reserves targets already taken in the report, so others do not claim them;
- opens a sub-mesh whose id is a hash of the group name (1…199), with its own lead;
- blocks return to the parent mesh while the group exists;
- is reconciled with the previous report: an assignment whose target is still alive is kept. The new plan only fills the gaps.

Wings rewrite their weights. The prompt forbids them from inventing a group that would contradict the report. `lead: false` yields the lead; `lead: true` claims it. The election itself is code: the incumbent stays, unless they yield, or a challenger knows more targets, or has satcom while the incumbent does not. A roster change (crash, split, reconnect) forces a re-election where everyone is a candidate. The handover report is a short text, at most 480 characters, folded into the fact sent to the model.

The operator phrase follows another schema (`assign` and/or `target`) and the same validation as the GCS buttons. It shares the lock: while a mind is talking to the model, the phrase waits, and the reverse.

## SwarmMesh

The expected firmware is an ArduPilot built with `AP_SwarmMesh` ([PR #33881](https://github.com/ArduPilot/ardupilot/pull/33881)), path `sitl.ardupilot_dir` (default `~/ardupilot-swarmmesh`). `sitl/copter.parm` sets `P2P_TYPE=10` (SITL transport). The simulated bus is UDP multicast `239.65.83.0:57733`. Because that multicast is in practice unlimited on the machine, **range, separation, and connectivity are computed in `fleet/mesh_net.py`**, not in the firmware.

A drone is commandable if it is the SAT gateway or if an RF-neighbour path exists to it, including through a sub-mesh relay. `leave_mesh` cuts that path. The SYS station can turn mesh display and logic off.

## Battery

`fleet/battery.py` applies `drain` to the percentage: energy = power × dt / 3600, then a subtraction in percentage points. A wild dt is capped by the caller. Below `rtl_pct`, the agent requests `RTL` mode. Recharge is a POST `/api/battery/recharge` (back to 100%). Editable fields go through `/api/battery` and are written to `battery.json` (capacity 10…100,000 Wh, power 1…20,000 W, RTL threshold 5…80%).

This model does not talk to the SITL battery. A battery RTL does not burn ArduPilot fuel, and a crash does not “empty” a physical pack.

## GCS

One page, seven stations (shortcuts 1…7):

| Station | Role |
| --- | --- |
| SIT | Situation. Map, selection, altitude profile. |
| CMD | Phrase or dictation. Assigns a mission or guidance, does not take off. |
| OPS | Swarm takeoff / landing, mission, formation. Never the target. |
| TGT | Target takeoff / landing, patrol / loiter / goto, radar and factory sites. |
| SYS | Add quads or planes, bring missing SITLs back, reconnect MAVLink, turn the mesh off. |
| SETUP | Battery settings and the related display parameters. |
| MIND | Sessions, lead plan, log of OpenRouter HTTP calls. |

The map is Leaflet. A click sets the centre of an orbit, hold, loiter, or goto, or the ground site after the type is chosen. An SSE stream `/api/events` pushes a snapshot every 250 ms. The send buffer is reduced: a tab that stops reading must not fill the kernel buffer and freeze the SITL behind it.

## API

Everything is JSON on `127.0.0.1`. CORS is open (`*`), because the page is served by the same process.

| Method | Path | Effect |
| --- | --- | --- |
| GET | `/api/health` | `{ok: true}` — used by the watcher and `sitl/launch.py`. |
| GET | `/api/state` | Full snapshot. |
| GET | `/api/events` | SSE of the same snapshot, 4 Hz. |
| GET | `/api/dev/revision` | Present only with `--dev`. |
| POST | `/api/swarm` | `action` + optional `sysids`. Takeoff and landing. |
| POST | `/api/mission` | Swarm objective, or guidance if the body contains `target`. |
| POST | `/api/phrase` | Phrase → OpenRouter → the same validation as `/api/mission`. |
| POST | `/api/view` | Screen rectangle for target patrol. |
| POST | `/api/ground` | `{kind: radar\|factory, lat, lon}`. |
| POST | `/api/ground/remove` | `{id}`. |
| POST | `/api/fleet/add` | `{vehicle: copter\|plane, count}`. Cap `fleet.max_vehicles` (100). |
| POST | `/api/fleet/spawn` | Restarts roster SITLs that are not running. |
| POST | `/api/mavlink/reconnect` | Recreates the TCP sockets. |
| POST | `/api/battery` | Updates capacity, power draws, RTL threshold. |
| POST | `/api/battery/recharge` | Every SOC back to 100%. |

## Run

Requirements: Python 3.10+, an ArduPilot `copter` and `plane` already built in `sitl.ardupilot_dir`.

```bash
# from the repo root
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

export OPENROUTER_API_KEY=...   # optional; without a key, no phrase and no plan
./scripts/dev.sh                # orchestrator + reload
# other terminal, once /api/health is green:
python sitl/launch.py start
```

Open http://127.0.0.1:18888/

Stop the SITLs: `python sitl/launch.py stop` (same machine-wide wipe).

Without SITL, UI only: `python main.py --mock`. Positions are then kinematic, inside the orchestrator.

Without the watcher: `python main.py`, then `./scripts/orch_restart.sh` after a Python change.

`scripts/dev.sh` runs `scripts/dev_watch.py`. It restarts the orchestrator if the process dies or if `/api/health` fails for 3 s, and also when `fleet/`, `main.py`, `config.yaml`, `sitl/launch.py`, or `sitl/vehicle.py` change. A change under `viewer/` bumps `.dev_revision` and the page reloads, without killing the port. An orchestrator restart does not restart the SITLs. Restart the SITLs only if home, roster, or SITL parameters changed.

Python dependencies: `pymavlink` and `pyyaml`. The map loads Leaflet and the fonts from a CDN when the page opens.

## Configuration

Everything lives in [`config.yaml`](config.yaml). The blocks that change behaviour:

- `copters`, `planes`, `targets`, `target_sysid`, `target_vehicle` — initial roster. `target_vehicle: plane` makes the targets planes.
- `fleet.max_vehicles` (100) and `max_sitl_recommended` (35) — the second is a comfort warning, not a hard stop. SYS additions refuse past the first.
- `fleet.pad_cols`, `pad_spacing_m` — ground geometry, also used as the SITL `--home`.
- `home` — geographic origin.
- `sitl.speedup` — 1 = ArduPilot real time. A smaller value slows the physics and eases the CPU. It does not free RAM.
- `sitl.spawn_delay_s` — pause between two processes.
- `mesh.range_m`, `separation_m`, `gateway_sysid`, multicast address.
- `speeds.plane_m_s`, `copter_plane_ratio`.
- `battery.*` — see above; `battery.json` wins over the YAML at load.
- `orbit.*`, `formation.*`, `converge.hit_m` / `arrive_m`, `target_patrol.*`.
- `openrouter.model`, `mind.interval_s`, `timeout_s`, `ttl`, `sensor_range_m`, `mind.enabled`.

`sitl/lean.parm` turns off flash logs, a second GPS, and extra barometers (`SIM_RATE_HZ` 200). `sitl/copter.parm` sets the loop to 200 Hz: the 400 Hz default, times about ten instances, saturates the machine. SITL arming checks are disabled so the scripted takeoff does not stall on GPS.

## Tests

```bash
python -m unittest discover -s tests
```

They cover the auction (ETA, untouched target, claim), the lead plan (sanitize, election, reconcile, plan priority over the auction), MAVLink heal (fresh link, zombie with no heartbeat, stall), and the OpenRouter HTTP timeout (a server that accepts and then stays silent must not block the worker). They start neither SITL nor OpenRouter.

## Limits

- **Local exercise.** No auth, no TLS, loopback listen. Do not expose the port.
- **`launch.py start` and `stop` kill every ArduPilot process on the machine**, including a SITL started by hand for something else.
- **Specific firmware.** Without the SwarmMesh build, the P2P bus and part of the SI parameters (`WP_SPD` in m/s, `ATC_ANGLE_MAX` in degrees) do not match stock ArduCopter.
- **Radio is not simulated in the firmware.** Two SITLs “see” each other over multicast even at opposite ends of the map; only the Python filter separates them. Real fading, jamming, or a directional antenna do not exist.
- **The strike is a distance threshold** in the orchestrator, then a process stop. No ArduPilot collision detection, no debris, no survivability.
- **The battery is a Python counter.** It does not affect SITL thrust. RTL is the only consequence.
- **The mind is not a pilot.** It picks a target and weights a few times a minute. Between calls the law is deterministic. A model that copies the prompt schema does nothing beyond the defaults. The default model is a 3B: it picks the wrong sysid, invents keys, or returns markdown. Sanitize drops what is illegal; it does not fix a poor plan that still validates.
- **One model call at a time**, for the whole fleet and for the operator phrase. With ten drones and a 20 s interval, the queue can fall behind; the timeout cuts at 20 s and the drone keeps its previous rules.
- **The lead does not reassign a live target.** That is intentional (no about-face). A bad initial plan stays until the target is destroyed, a crash, or a roster change.
- **Omniscient sensors on the SAT side.** The gateway sees every live target, with no range. The others are limited to 600 m plus mesh rumours. There is no radar model and no occlusion.
- **Scale.** The config comment aims at 25 to 40 vehicles in comfortable real time, and up to 100 if a slowed clock is acceptable (`sitl.speedup` or a degraded SIM ratio). That is not a measurement archived in the repo. Past 40 links, the MAVLink poll is partial on each tick. RAM mostly follows the number of SITL processes; lightening `lean.parm` or lowering `speedup` does not divide it.
- **Hot add.** `+ Quad` / `+ Plane` writes `.fleet.runtime.json` and requests a spawn. The YAML roster is no longer the source while that file exists.
- **Mock.** `--mock` does not speak MAVLink. Useful for the GCS, worthless for ArduPilot behaviour (`FOLLOW`, climb, EKF).
- **The bench does not scale.** It prints one line per step assuming the operator already changed `config.yaml` and restarted the SITLs.
- **Model network.** OpenRouter is an external service. Outage, quota, or refusal show up as an error on the mind session or on the phrase alert bar. No flight data is stored beyond the in-memory log of the last 24 calls, apart from whatever the provider keeps on its side.
- **No mission resume after an orchestrator restart.** Objectives start again from the defaults. The SITLs may still be airborne: heal reattaches to them, the Python mission state does not.

## Tree

```
main.py                 HTTP entry
config.yaml             roster, home, mesh, speeds, mind
fleet/                  orchestrator, agent, mind, director, MAVLink, battery
sitl/                   launch, copter / plane / target parameters, lean.parm
viewer/                 GCS (map, stations, mind)
scripts/dev.sh          dev watcher
scripts/bench_scale.py  RSS + ratio probe, does not change the roster
tests/                  auction, plan, heal, HTTP timeout
```
