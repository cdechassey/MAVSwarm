"""OpenRouter — phrase vers JSON mission."""
from __future__ import annotations

import json
import logging
import os
import re
import urllib.error
import urllib.request
from typing import Any

from fleet.mission import validate_ai_payload

log = logging.getLogger(__name__)

OPENROUTER_URL = "https://openrouter.ai/api/v1/chat/completions"

SYSTEM_PROMPT = """Tu traduis des ordres opérateur pour un essaim de drones simulés.
Réponds UNIQUEMENT avec un objet JSON valide, sans markdown.
Schéma:
{"assign":{"selection":{"kind":"all"|"quads"|"planes"|"ids","ids":[1,2]},"mission":"orbit"|"converge"|"hold","geometry":{"center":{"lat":47.4,"lon":8.55},"radius_m":200,"formation":"square"|"circle"|"spiral"|"star","spacing_m":35},"name":"..."}}
Formations: square (carré), circle (rond), spiral, star (étoile). La formation est conservée en orbite, convergence et tenue.
ou {"target":{"mission":"patrol"|"loiter"|"goto","geometry":{"center":{"lat":47.4,"lon":8.55},"points":[{"lat":47.4,"lon":8.55}],"radius_m":100},"name":"..."}}
Tu peux combiner assign et target dans le même objet si besoin.
"""


def parse_json_from_text(text: str) -> dict[str, Any]:
    text = text.strip()
    m = re.search(r"\{.*\}", text, re.DOTALL)
    if not m:
        raise ValueError("pas de JSON dans la réponse")
    return json.loads(m.group(0))


def interpret_phrase(phrase: str, model: str, home: dict[str, float]) -> list[dict[str, Any]]:
    api_key = os.environ.get("OPENROUTER_API_KEY")
    if not api_key:
        raise ValueError("clé absente: définir OPENROUTER_API_KEY")

    user = f"Home lat={home['lat']} lon={home['lon']}. Ordre: {phrase}"
    body = json.dumps(
        {
            "model": model,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user},
            ],
            "temperature": 0.1,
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
    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        log.warning("OpenRouter HTTP %s", e.code)
        raise ValueError("erreur OpenRouter") from e

    content = payload["choices"][0]["message"]["content"]
    data = parse_json_from_text(content)
    return validate_ai_payload(data)
