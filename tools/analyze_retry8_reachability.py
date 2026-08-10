#!/usr/bin/env python3
"""Offline P2d reachability analysis from retry8 participant-visible evidence."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from kinematics.approach_trajectory import ApproachTrajectoryPlanner, MultiSeedIKSolver
from manipulation import GripperGeometry
from tools.validate_live_grasp_ik import (
    ARM_FEED_FORWARD_OFFSETS_M,
    GRASP_SLIDE_M,
    VISION_SURFACE_TO_CENTER_M,
)


def trajectory_summary(result: dict, *, include_attempts: bool = False) -> dict:
    waypoints = []
    for waypoint in result["waypoints"]:
        item = {
            key: value
            for key, value in waypoint.items()
            if include_attempts or key != "attempts"
        }
        if not include_attempts:
            item["attempt_count"] = len(waypoint.get("attempts", ()))
            item["attempt_reasons"] = sorted({
                attempt["reason"] for attempt in waypoint.get("attempts", ())
            })
        waypoints.append(item)
    return {
        key: value
        for key, value in result.items()
        if key not in {"waypoints"}
    } | {"waypoints": waypoints}


def scan_summary(result: dict) -> dict:
    summary = {
        "name": result["name"],
        "spine_height": result["spine_height"],
        "admitted": result["admitted"],
        "reachable_waypoint_count": sum(
            waypoint["success"] for waypoint in result["waypoints"]
        ),
        "waypoint_success": [
            bool(waypoint["success"]) for waypoint in result["waypoints"]
        ],
        "minimum_joint_margin": result["minimum_joint_margin"],
        "maximum_joint_delta": result["maximum_joint_delta"],
        "worst_joint": result["worst_joint"],
        "maximum_fk_residual": result["maximum_fk_residual"],
        "final_grasp_center_preserved": result["final_grasp_center_preserved"],
    }
    for key in (
        "required_base_forward_adjustment_m",
        "world_object_center_changed",
        "current_frame_desired_grasp_center",
        "adjusted_base_frame_desired_grasp_center",
    ):
        if key in result:
            summary[key] = result[key]
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--evidence",
        type=Path,
        default=Path("diagnostics/m46_grasp_runs/run_retry8/evidence.json"),
    )
    parser.add_argument(
        "--joint-state",
        type=Path,
        default=Path("diagnostics/m46_grasp_runs/run_retry8/open_posture.json"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("diagnostics/m46_p2d_reachability_analysis.json"),
    )
    args = parser.parse_args()
    evidence = json.loads(args.evidence.read_text(encoding="utf-8"))
    public_joint_state = json.loads(args.joint_state.read_text(encoding="utf-8"))[
        "final_joint_positions"
    ]
    admission = evidence["ik_admission"]
    desired_grasp_center = np.asarray(
        admission["object_center_footprint"], dtype=float
    )
    geometry = GripperGeometry.load()
    current_joint_state = np.asarray([
        GRASP_SLIDE_M,
        *(
            float(public_joint_state[f"right_arm_joint{index}"])
            for index in range(1, 7)
        ),
    ])
    solver = MultiSeedIKSolver()
    planner = ApproachTrajectoryPlanner(geometry, solver)
    result = planner.plan(
        desired_grasp_center=desired_grasp_center,
        current_joint_state=current_joint_state,
        configured_orientation=geometry.rotation_matrix,
        current_spine_height=GRASP_SLIDE_M,
    )
    nominal = min(
        result["spine_scan"]["candidates"],
        key=lambda candidate: abs(candidate["spine_height"] - GRASP_SLIDE_M),
    )
    step4_reachable = bool(nominal["waypoints"][3]["success"])
    final_reachable = bool(nominal["waypoints"][4]["success"])
    if not step4_reachable and final_reachable:
        classification = "A_ONLY_STEP4_UNREACHABLE"
    elif not step4_reachable and not final_reachable:
        classification = "B_STEP4_AND_FINAL_UNREACHABLE"
    else:
        classification = "C_NEAR_REGION_REACHABILITY_REQUIRES_CHAIN_REVIEW"
    spine_candidates = result["spine_scan"]["candidates"]
    admitted_spines = [candidate for candidate in spine_candidates if candidate["admitted"]]
    orientation_summary = []
    for candidate in result["orientation_scan"]:
        orientation_summary.append({
            "candidate": candidate["candidate"],
            "rpy_delta_deg": candidate["rpy_delta_deg"],
            "orientation": candidate["orientation"],
            "reachable_waypoint_count": candidate["reachable_waypoint_count"],
            "best_spine_result": scan_summary(candidate["best_spine_result"]),
        })
    best = result["best_trajectory"]
    base_x, base_y, base_yaw = map(float, admission["base_world_pose"])
    cosine, sine = math.cos(base_yaw), math.sin(base_yaw)
    original_world_center = np.asarray([
        base_x + cosine * desired_grasp_center[0] - sine * desired_grasp_center[1],
        base_y + sine * desired_grasp_center[0] + cosine * desired_grasp_center[1],
        desired_grasp_center[2],
    ])
    base_adjustment = (
        0.0
        if best is None
        else float(best.get("required_base_forward_adjustment_m", 0.0))
    )
    adjusted_center = desired_grasp_center - np.asarray([base_adjustment, 0.0, 0.0])
    adjusted_base_x = base_x + cosine * base_adjustment
    adjusted_base_y = base_y + sine * base_adjustment
    adjusted_world_center = np.asarray([
        adjusted_base_x + cosine * adjusted_center[0] - sine * adjusted_center[1],
        adjusted_base_y + sine * adjusted_center[0] + cosine * adjusted_center[1],
        adjusted_center[2],
    ])
    payload = {
        "schema_version": 1,
        "phase": "M4.6-P2d",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "analysis_mode": "OFFLINE_PARTICIPANT_VISIBLE_RETRY8_EVIDENCE",
        "command_publishers_created": 0,
        "source_evidence": str(args.evidence),
        "source_joint_state": str(args.joint_state),
        "object_world_pose": admission["target"]["object_world_pose"],
        "object_center_footprint": desired_grasp_center.tolist(),
        "vision_surface_to_cylinder_center_m": VISION_SURFACE_TO_CENTER_M,
        "vision_center_correction_changed": False,
        "ad_hoc_target_offset_added": False,
        "configured_tool_orientation": geometry.rotation_matrix.tolist(),
        "current_joint_seed": current_joint_state.tolist(),
        "joint_limits": [list(limit) for limit in solver.joint_limits],
        "original_forward_offsets_m": list(ARM_FEED_FORWARD_OFFSETS_M),
        "nominal_spine_height_m": GRASP_SLIDE_M,
        "nominal_all_five_waypoints": trajectory_summary(
            nominal, include_attempts=True
        ),
        "nominal_classification": classification,
        "step4_reachable_at_nominal_spine": step4_reachable,
        "final_reachable_at_nominal_spine": final_reachable,
        "multiseed": {
            "seed_policy": [
                "previous_solution",
                "current_joint_state",
                "model_midpoint",
                "model_lower_quartile",
                "model_upper_quartile",
            ],
            "random_search_used": False,
            "previous_solution_seeded_chain": True,
            "nominal_result": trajectory_summary(nominal),
        },
        "spine_scan": {
            "model_limits_m": list(map(float, solver.kdl.spine.joint_limits)),
            "full_range_fallback_used": result["spine_scan"][
                "full_range_fallback_used"
            ],
            "candidate_count": len(spine_candidates),
            "admitted_candidate_count": len(admitted_spines),
            "candidates": [scan_summary(candidate) for candidate in spine_candidates],
        },
        "orientation_scan": {
            "necessary": not bool(admitted_spines),
            "maximum_delta_degrees": 5.0,
            "identity_orientation_restored": False,
            "candidates": orientation_summary,
        },
        "approach_path_scan": [
            scan_summary(candidate) for candidate in result["approach_path_scan"]
        ],
        "base_standoff_scan": {
            "priority": "AFTER_SPINE_ORIENTATION_AND_ARM_PATH_SCANS",
            "world_object_center_changed": False,
            "candidates": [
                scan_summary(candidate)
                for candidate in result["base_standoff_scan"]
            ],
        },
        "trajectory_admission": result["trajectory_admission"],
        "world_grasp_center_preservation": {
            "required_base_forward_adjustment_m": base_adjustment,
            "before_world_center": original_world_center.tolist(),
            "after_world_center": adjusted_world_center.tolist(),
            "residual_m": float(np.linalg.norm(
                original_world_center - adjusted_world_center
            )),
            "preserved": bool(np.allclose(
                original_world_center, adjusted_world_center, atol=1e-9
            )),
        },
        "best_trajectory": (
            None if best is None else trajectory_summary(best)
        ),
        "fresh_retry9_admitted_offline": result["trajectory_admission"] == "PASS",
        "retry9_started": False,
        "kele_grasp_ready": False,
        "p3_allowed": False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
