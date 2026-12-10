"""Resolve machine-specific settings without publishing a workstation identity."""
import ast
import os
from pathlib import Path

CALIBRATIONS = ("astra_rgbd_candidate.json", "astra_to_omx_base.json")


def previous_settings(directory):
    """Read literal defaults from the team's earlier installation without importing it."""
    values = {}
    for name in ("live_act.py", "supervised_act.py"):
        path = directory / name
        if not path.is_file():
            continue
        try:
            tree = ast.parse(path.read_text(encoding="utf-8-sig"))
        except (SyntaxError, OSError, UnicodeError):
            continue
        for node in tree.body:
            if not isinstance(node, ast.Assign) or len(node.targets) != 1 or not isinstance(node.targets[0], ast.Name):
                continue
            key = node.targets[0].id
            value = node.value
            if key == "FOLLOWER" and isinstance(value, ast.Call) and isinstance(value.func, ast.Name) and value.func.id == "Path" and len(value.args) == 1:
                value = value.args[0]
            if key in ("FOLLOWER", "CHECKPOINT") and isinstance(value, ast.Constant) and isinstance(value.value, str):
                values[key] = value.value
        if name == "supervised_act.py":
            for node in ast.walk(tree):
                if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                        and node.func.attr == "add_argument" and node.args
                        and isinstance(node.args[0], ast.Constant) and node.args[0].value == "--server"):
                    for kw in node.keywords:
                        if kw.arg == "default" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                            values["SERVER"] = kw.value.value
    return values


def defaults(root):
    previous = Path(os.environ.get("OMX_EXISTING_HAND_ACT", root.parent / "hand-act"))
    values = previous_settings(previous) if previous.resolve() != root.resolve() else {}
    own = root / "calibration"
    shared = previous / "calibration"
    folder = own
    if not any((own / name).is_file() for name in CALIBRATIONS) and all((shared / name).is_file() for name in CALIBRATIONS):
        folder = shared
    return (os.environ.get("OMX_FOLLOWER_PORT") or values.get("FOLLOWER"),
            os.environ.get("OMX_GPU_SERVER") or values.get("SERVER"),
            os.environ.get("OMX_REMOTE_MODEL") or values.get("CHECKPOINT"),
            Path(os.environ.get("OMX_CALIBRATION_DIR", folder)))
