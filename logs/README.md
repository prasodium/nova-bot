# Session logs

JSON Lines, one event per line; the format is described in
[`backend/session_log.py`](../backend/session_log.py). Replay them with:

```bash
python tools/replay.py logs/*/*.jsonl
```

| Folder | Origin |
|--------|--------|
| `simulated/` | Written by `tools/simulate.py`. The telemetry comes from the real firmware code running against a **simulated** robot, and the LLM replies are scripted. These are not hardware recordings. |

The header line of each log says where it came from: `"source": "simulator"` or
`"source": "robot"`.

## Adding a recording from the real robot

1. Set `RECORD_SESSION=true` in `backend/.env` and start the backend.
2. Drive, then stop the backend. The log is in `backend/captures/session-*.jsonl`.
3. Read it before sharing: it contains the LLM's scene descriptions and spoken
   lines (no images or audio).
4. Copy it to `logs/recorded/` and run `python tools/replay.py` on it.
