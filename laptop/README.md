# laptop/ — Python programs

Python 3 with `uv`, asyncio and websockets. Every program talks to the robot **only through the
bridge** (WebSocket 8765).

| Folder | Owner | Role |
|---|---|---|
| `common/` | M2 + M5 | Python mirror of `interfaces/protocol.h` + C/Python consistency test |
| `bridge/` | M5 | the only UDP gateway; arbitrates `cmd_remote` / `cmd_auto`; a stop always passes; records every packet |
| [`perception/`](perception/README.md) | M3 | ToF processing, front classifier, wall estimator, ArUco marker → `perception` topic |
| `behavior/` | M4 | wall following, obstacle choice, stop at marker → `cmd_auto` |
