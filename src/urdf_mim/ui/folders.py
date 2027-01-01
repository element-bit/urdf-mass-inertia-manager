"""Folder picking, project scanning and link placement for the GUI."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

SKIP = {".venv", "venv", ".git", "__pycache__", "node_modules", "build", "install", "log"}
MESH_SUFFIXES = {".stl", ".dae", ".obj", ".ply"}

_DIALOG = """
import sys, tkinter
from tkinter import filedialog
root = tkinter.Tk()
root.withdraw()
root.attributes('-topmost', True)
path = filedialog.askdirectory(title=sys.argv[1], initialdir=sys.argv[2] or None)
sys.stdout.buffer.write((path or '').encode('utf-8'))
"""


def pick_folder(title: str, start: str = "") -> Optional[str]:
    """Open the system folder dialog on the computer running the app.

    Returns "" if cancelled, or None if no dialog can be shown.
    Runs in a separate process because Tk cannot run in Streamlit's threads.
    """
    try:
        result = subprocess.run(
            [sys.executable, "-c", _DIALOG, title, start],
            capture_output=True, timeout=600,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    return result.stdout.decode("utf-8")


def clean_path(text: str) -> str:
    """Strip spaces and the quotes added by Windows 'Copy as path'."""
    return text.strip().strip('"').strip("'")


def _walk(folder: Path, max_depth: int = 4):
    for root, dirs, files in os.walk(folder):
        if len(Path(root).relative_to(folder).parts) >= max_depth:
            dirs[:] = []
        dirs[:] = sorted(d for d in dirs if d not in SKIP)
        yield Path(root), sorted(files)


def find_urdfs(folder: str) -> List[Path]:
    path = Path(folder).expanduser()
    if path.is_file():
        return [path]
    if not folder or not path.is_dir():
        return []
    return [
        root / f for root, files in _walk(path) for f in files
        if f.lower().endswith((".urdf", ".xacro"))
    ]


def find_mesh_dirs(folder: str) -> List[Path]:
    """Folders under `folder` that directly contain mesh files."""
    path = Path(folder).expanduser()
    if not folder or not path.is_dir():
        return []
    return [
        root for root, files in _walk(path)
        if any(Path(f).suffix.lower() in MESH_SUFFIXES for f in files)
    ]


def link_transforms(robot) -> Dict[str, np.ndarray]:
    """4x4 pose of every link in the root frame, with all joints at zero."""
    parent_of = {j.child: j for j in robot.joints}
    done: Dict[str, np.ndarray] = {}

    def solve(name: str, seen: frozenset) -> np.ndarray:
        if name not in done:
            joint = parent_of.get(name)
            if joint is None or name in seen:
                done[name] = np.eye(4)
            else:
                done[name] = solve(joint.parent, seen | {name}) @ pose_matrix(joint.origin)
        return done[name]

    for link_name in robot.links:
        solve(link_name, frozenset())
    return done


def pose_matrix(pose) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = pose.rotation_matrix()
    T[:3, 3] = pose.as_xyz_array()
    return T


def transform_points(T: np.ndarray, points) -> np.ndarray:
    return np.asarray(points, dtype=float) @ T[:3, :3].T + T[:3, 3]
