# Cognitive aerial integration (robotics-mcp)

**Status:** active (2026-12-06)

---

## Role of this repo

`robotics-mcp` remains the **unified robotics MCP** for ground bots, sims, and fleet dashboards.
Aerial cognition demos should prefer **`open-drone-mcp`** as the vehicle peer (safety engine +
backends). This repo supplies:

- **Pipeline template:** `pipeline/13_cognitive_aerial_harness.py`
- **Training spine:** Isaac / MuJoCo / world-model stages (`07-12`) for policies that may later
  fly on MAVLink (`open-drone-mcp` `mavlink` backend), not on Tello UDP.
- **Cross-links** in README and gemini distillations when aerial missions need sim validation.

---

## When to call which server

| Task | Server |
|------|--------|
| Fly Tello / Crazyflie / MAVLink with geofence | `open-drone-mcp` |
| Nori / Saschibot / Yahboom / Unitree orchestration | `robotics-mcp` |
| VLA weights / rollout | `vla-mcp` |
| Desktop operator UX | `robotcraft` |

Do not add a ROS 2 node in `robotics-mcp` to wrap Tello UDP.

---

## Pipeline 13

```powershell
cd D:\Dev\repos\robotics-mcp
uv run python pipeline\13_cognitive_aerial_harness.py --dry-run --steps 5
```

Expect `motion_allowed=False` with default `--reference-score 0.4` (below matcher threshold).

---

## Normative docs (MCD)

- [COGNITIVE_ROBOTICS_STACK.md](file:///D:/Dev/repos/mcp-central-docs/docs/robotics/COGNITIVE_ROBOTICS_STACK.md)
- [AERIAL_THIN_STACK.md](file:///D:/Dev/repos/mcp-central-docs/docs/robotics/AERIAL_THIN_STACK.md)
- [COGNITIVE_HARNESS_VS_ROS2_SPINE.md](file:///D:/Dev/repos/mcp-central-docs/patterns/COGNITIVE_HARNESS_VS_ROS2_SPINE.md)

---

## Future wiring (optional)

`robotics-mcp` server crossconnect could expose `open-drone-mcp` health beside yahboom/dreame
peers (`server.py`). Not required for MCP clients that mount both servers in Cursor.