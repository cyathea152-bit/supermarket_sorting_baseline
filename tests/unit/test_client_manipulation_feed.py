import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "client_task_1.py"


def _source_tree():
    return ast.parse(SOURCE.read_text(encoding="utf-8"), filename=str(SOURCE))


def _constant_assignments(tree):
    values = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            target = node.targets[0]
            if isinstance(target, ast.Name) and isinstance(node.value, ast.Constant):
                values[target.id] = node.value.value
    return values


def _phase_branch(tree, phase_name):
    for node in ast.walk(tree):
        if not isinstance(node, ast.If):
            continue
        text = ast.unparse(node.test)
        if f"self.phase == {phase_name}" in text:
            return node
    raise AssertionError(f"phase branch not found: {phase_name}")


def test_arm_only_feed_uses_zero_base_command():
    branch = _phase_branch(_source_tree(), "CREEP")
    calls = [n for n in ast.walk(branch) if isinstance(n, ast.Call)]
    twists = [n for n in calls if isinstance(n.func, ast.Attribute) and n.func.attr == "set_twist"]
    assert twists, "CREEP must explicitly command a safe stop"
    assert any(
        len(call.args) >= 2
        and all(isinstance(arg, ast.Constant) and arg.value == 0.0 for arg in call.args[:2])
        for call in twists
    )
    assert not any(
        isinstance(call.args[0], ast.Name) and call.args[0].id == "CREEP_SPEED"
        for call in twists if call.args
    )


def test_final_target_is_footprint_relative_and_visually_refreshed():
    source = SOURCE.read_text(encoding="utf-8")
    assert "_refresh_final_grasp_target" in source
    assert "object_fp = self.world_to_footprint(object_world)" in source
    assert "targets.append(self.footprint_to_world(target_fp))" in source
    assert "self.CREEP_TARGET_WORLD = targets[-1]" in source
    assert "self._refresh_final_grasp_target()" in source
    assert "self.arm_to(self.creep_targets_world[0])" in source


def test_pregrasp_and_insert_offsets_are_explicit():
    constants = _constant_assignments(_source_tree())
    assert constants["PREGRASP_FWD"] == 0.220
    assert constants["FINAL_INSERT_FWD"] == 0.035
    assert "DEPLOY_OFFSET" not in SOURCE.read_text(encoding="utf-8")


def test_ik_failure_guard_keeps_arm_command_unchanged():
    source = SOURCE.read_text(encoding="utf-8")
    assert "if positions is not None:" in source
    assert "(arm holds)" in source
    assert "and self.arm_to(self.creep_targets_world[0])" in source


def test_arm_feed_uses_incremental_cartesian_waypoints():
    source = SOURCE.read_text(encoding="utf-8")
    assert "ARM_FEED_FWD_OFFSETS" in source
    assert "self.creep_target_reached" in source
    assert "self.arm_to(self.creep_targets_world[next_idx])" in source
