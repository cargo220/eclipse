#!/usr/bin/env python3
"""Write a zero-weight height-outcome checkpoint for launch wiring tests.

Does not train. A skeleton loads OutcomeGridPolicy but scores every
candidate as delta_ekf=0, so propose() stays on the nearest grid height
(45 mm if the robot is at the fixed default).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src" / "eclipse_pkg"))

from eclipse_pkg.height_ai_policy import write_skeleton_checkpoint  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "models" / "height_outcome_skeleton.json"),
        help="Checkpoint JSON path",
    )
    args = parser.parse_args()
    path = write_skeleton_checkpoint(args.output)
    print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
