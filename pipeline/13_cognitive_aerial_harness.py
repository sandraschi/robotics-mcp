#!/usr/bin/env python3
"""Reference cognitive aerial mission loop (Layer 3 orchestration sketch).

Documents the harness pattern from:
https://oleksgorpynich.com/blog/claude-drone

This script does not embed a VLM. It logs the decision cadence and optional guard results so
operators can compare latency budgets before wiring Cursor / Claude / local VLA.

Usage:
    uv run python pipeline/13_cognitive_aerial_harness.py --dry-run
    uv run python pipeline/13_cognitive_aerial_harness.py --steps 3 --clearance 0.35

Fleet docs:
    mcp-central-docs/docs/robotics/COGNITIVE_ROBOTICS_STACK.md
    open-drone-mcp/docs/COGNITIVE_AERIAL.md
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path

logger = logging.getLogger(__name__)

_OPEN_DRONE_ROOT = Path(__file__).resolve().parents[2] / "open-drone-mcp" / "src"
if _OPEN_DRONE_ROOT.is_dir():
    sys.path.insert(0, str(_OPEN_DRONE_ROOT))

try:
    from open_drone_mcp.cognitive_harness import (
        CollisionGuard,
        HarnessStepLog,
        ReferenceImageMatcher,
    )
except ImportError:
    logger.error("open_drone_mcp not on PYTHONPATH; run from robotics-mcp with ../open-drone-mcp present")
    raise


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Cognitive aerial harness reference loop")
    parser.add_argument("--dry-run", action="store_true", help="Log only; no MCP calls")
    parser.add_argument("--steps", type=int, default=5, help="Number of decision cycles to log")
    parser.add_argument(
        "--clearance",
        type=float,
        default=0.35,
        help="Collision guard minimum clearance (metres)",
    )
    parser.add_argument(
        "--nearest-ahead-m",
        type=float,
        default=1.2,
        help="Simulated forward obstacle distance for dry-run",
    )
    parser.add_argument(
        "--reference-score",
        type=float,
        default=0.4,
        help="Simulated reference match score (0-1)",
    )
    return parser.parse_args()


def run_loop(args: argparse.Namespace) -> int:
    guard = CollisionGuard(min_clearance_m=args.clearance)
    matcher = ReferenceImageMatcher(pass_threshold=0.75)
    logs: list[dict] = []

    for step in range(args.steps):
        frame_ts = time.time()
        depth_t0 = time.perf_counter()
        collision = guard.evaluate_forward_cm(args.nearest_ahead_m)
        depth_latency = time.perf_counter() - depth_t0

        agent_t0 = time.perf_counter()
        time.sleep(0.05)
        agent_latency = time.perf_counter() - agent_t0

        reference = matcher.grade(args.reference_score)
        motion_allowed = collision.allowed and reference.matched

        entry = HarnessStepLog(
            frame_ts=frame_ts,
            agent_latency_s=agent_latency,
            depth_latency_s=depth_latency,
            collision=collision,
            reference=reference,
            motion_allowed=motion_allowed,
        )
        logs.append(entry.as_dict())
        logger.info(
            "step=%s motion_allowed=%s collision=%s reference=%s",
            step,
            motion_allowed,
            collision.reason,
            reference.reason,
        )
        if args.dry_run:
            continue

    logger.info("completed %s steps (dry_run=%s)", len(logs), args.dry_run)
    return 0


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    return run_loop(_parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
