"""OpenRouter — un POST à la fois (phrase opérateur et mind)."""
from __future__ import annotations

import json
import logging
import os
import re
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from typing import Any

from fleet.mission import validate_ai_payload

log = logging.getLogger(__name__)

OPENROUTER_URL = "https://openrouter.ai/api/v1/chat/completions"
_LOCK = threading.Lock()
_LOG_LOCK = threading.Lock()
_LOG: deque[dict[str, Any]] = deque(maxlen=24)
_INFLIGHT: dict[str, Any] | None = None
_REPLY_MAX = 600
_USER_MAX = 400

SYSTEM_PROMPT = """Tu traduis des ordres opérateur pour un essaim de drones simulés.
Réponds UNIQUEMENT avec un objet JSON valide, sans markdown.
Schéma:
{"assign":{"selection":{"kind":"all"|"quads"|"planes"|"ids","ids":[1,2]},"mission":"orbit"|"converge"|"hold","geometry":{"center":{"lat":47.4,"lon":8.55},"radius_m":200,"formation":"square"|"circle"|"spiral"|"star","spacing_m":35},"name":"..."}}
Formations: square (carré), circle (rond), spiral, star (étoile). La formation est conservée en orbite et en tenue.
« Traitement autonome des cibles », « traiter la cible », « clear » ou « nettoyer » = mission converge : les drones vont percuter la cible ★.
ou {"target":{"mission":"patrol"|"loiter"|"goto","geometry":{"center":{"lat":47.4,"lon":8.55},"view":{"south":47.3,"west":8.5,"north":47.5,"east":8.6},"radius_m":100},"name":"..."}}
patrol = errance aléatoire dans l'écran GCS (geometry.view optionnel).
Tu peux combiner assign et target dans le même objet si besoin.
"""


def has_key() -> bool:
    return bool(os.environ.get("OPENROUTER_API_KEY"))


def inflight() -> dict[str, Any] | None:
    with _LOG_LOCK:
        return dict(_INFLIGHT) if _INFLIGHT else None


def call_log() -> list[dict[str, Any]]:
    with _LOG_LOCK:
        return list(_LOG)


def _clip(text: str, n: int) -> str:
    text = text.replace("\n", " ").strip()
    return text if len(text) <= n else text[: n - 1] + "…"


def _push(entry: dict[str, Any]) -> None:
    with _LOG_LOCK:
        _LOG.appendleft(entry)


def parse_json_from_text(text: str) -> dict[str, Any]:
    text = text.strip()
    m = re.search(r"\{.*\}", text, re.DOTALL)
    if not m:
        raise ValueError("pas de JSON dans la réponse")
    return json.loads(m.group(0))


def complete(
    messages: list[dict[str, str]],
    model: str,
    *,
    temperature: float = 0.1,
    timeout: float = 60.0,
    kind: str = "chat",
    sysid: int | None = None,
) -> str:
    """Un seul appel OpenRouter en vol. Phrase et sessions mind partagent le verrou."""
    global _INFLIGHT
    t0 = time.time()
    user = next((m.get("content") or "" for m in reversed(messages) if m.get("role") == "user"), "")
    rec: dict[str, Any] = {
        "t": t0,
        "kind": kind,
        "sysid": sysid,
        "model": model,
        "user": _clip(user, _USER_MAX),
    }
    api_key = os.environ.get("OPENROUTER_API_KEY")
    if not api_key:
        rec.update(ok=False, ms=0, error="clé absente", reply="")
        _push(rec)
        raise ValueError("clé absente: définir OPENROUTER_API_KEY")
    body = json.dumps(
        {
            "model": model,
            "messages": messages,
            "temperature": temperature,
        }
    ).encode("utf-8")
    req = urllib.request.Request(
        OPENROUTER_URL,
        data=body,
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": "application/json",
            "HTTP-Referer": "https://dronesimu.local",
            "X-Title": "dronesimu",
        },
        method="POST",
    )
    with _LOCK:
        with _LOG_LOCK:
            _INFLIGHT = {**rec, "state": "post"}
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
            content = payload["choices"][0]["message"]["content"]
            rec.update(ok=True, ms=int((time.time() - t0) * 1000), error=None, reply=_clip(content, _REPLY_MAX))
            _push(rec)
            return content
        except urllib.error.HTTPError as e:
            rec.update(ok=False, ms=int((time.time() - t0) * 1000), error=f"HTTP {e.code}", reply="")
            _push(rec)
            log.warning("OpenRouter HTTP %s", e.code)
            raise ValueError("erreur OpenRouter") from e
        except Exception as e:
            rec.update(ok=False, ms=int((time.time() - t0) * 1000), error=str(e)[:180], reply="")
            _push(rec)
            raise
        finally:
            with _LOG_LOCK:
                _INFLIGHT = None


def interpret_phrase(phrase: str, model: str, home: dict[str, float]) -> list[dict[str, Any]]:
    user = f"Home lat={home['lat']} lon={home['lon']}. Ordre: {phrase}"
    content = complete(
        [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": user},
        ],
        model,
        temperature=0.1,
        timeout=60.0,
        kind="phrase",
    )
    return validate_ai_payload(parse_json_from_text(content))
