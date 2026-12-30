#!/usr/bin/env python3
"""Run experiment 4 alone or compare both road recordings."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from road_analysis import run


if __name__ == "__main__":
    run(4)
