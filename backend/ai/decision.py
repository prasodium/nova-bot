"""Parses the planner LLM's reply. Standard library only, so it can run offline."""
import json

FALLBACK = {"scene": "uncertain", "action": "stop", "speed": 0.0, "say": "", "mood": "neutral"}

def parse_decision(text: str) -> dict:
    text = text.strip()
    if text.startswith("```"):
        text = text.strip("`")
        if text.lower().startswith("json"):
            text = text[4:]
    start, end = text.find("{"), text.rfind("}")
    if start >= 0 and end > start:
        text = text[start:end + 1]
    try:
        d = json.loads(text)
        return {
            "scene": str(d.get("scene", ""))[:120],
            "action": str(d.get("action", "stop")).lower(),
            "speed": float(d.get("speed", 0.4)),
            "say": str(d.get("say", ""))[:200],
            "mood": str(d.get("mood") or "neutral"),
        }
    except Exception as e:
        print(f"[planner] bad JSON from model ({e}): {text[:120]!r}")
        return dict(FALLBACK)
