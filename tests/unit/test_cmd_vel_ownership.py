import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SUPERVISOR = Path("ros_nodes/base_command_supervisor.py")


def publisher_topics(path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    constants = {}
    for node in tree.body:
        if (
            isinstance(node, ast.Assign)
            and len(node.targets) == 1
            and isinstance(node.targets[0], ast.Name)
            and isinstance(node.value, ast.Constant)
            and isinstance(node.value.value, str)
        ):
            constants[node.targets[0].id] = node.value.value

    topics = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "create_publisher" or len(node.args) < 2:
            continue
        topic_node = node.args[1]
        if isinstance(topic_node, ast.Constant) and isinstance(topic_node.value, str):
            topics.append(topic_node.value)
        elif isinstance(topic_node, ast.Name) and topic_node.id in constants:
            topics.append(constants[topic_node.id])
    return topics


def test_only_supervisor_publishes_server_cmd_vel():
    server_publishers = []
    desired_publishers = []
    for path in ROOT.rglob("*.py"):
        relative = path.relative_to(ROOT)
        if relative.parts[0] in {"tests", "diagnostics"}:
            continue
        topics = publisher_topics(path)
        if "/cmd_vel" in topics:
            server_publishers.append(relative)
        if "/baseline/cmd_vel_desired" in topics:
            desired_publishers.append(relative)

    assert server_publishers == [SUPERVISOR]
    assert Path("client_task_1.py") in desired_publishers
    assert Path("ros_nodes/path_follower_node.py") in desired_publishers
