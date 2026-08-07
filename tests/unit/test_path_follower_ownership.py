import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def test_path_follower_uses_desired_topic_only():
    path = ROOT / "ros_nodes" / "path_follower_node.py"
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    topics = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if node.func.attr == "create_publisher" and len(node.args) >= 2:
                topic = node.args[1]
                if isinstance(topic, ast.Constant) and isinstance(topic.value, str):
                    topics.append(topic.value)
    assert topics == ["/baseline/cmd_vel_desired"]
