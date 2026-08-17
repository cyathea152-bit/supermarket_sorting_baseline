#!/usr/bin/env python3
"""Merge real coverage runs while preserving every missing ID as missing."""

from __future__ import annotations

import argparse
from pathlib import Path

from semantic_map import ArucoCoverageMatrix


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", action="append", required=True, type=Path)
    parser.add_argument("--fallback-observation-pose", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    matrix = ArucoCoverageMatrix(minimum_stable_frames=3)
    for source in args.input:
        matrix.merge_csv(source, fallback_observation_pose=args.fallback_observation_pose)
    matrix.write_csv(args.output)


if __name__ == "__main__":
    main()
