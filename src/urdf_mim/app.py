"""High-level RobotManager facade."""

from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
from typing import List, Optional

from urdf_mim.parsers.urdf_parser import load_urdf
from urdf_mim.services.calculator import InertiaCalculator
from urdf_mim.services.validator import Validator
from urdf_mim.services.exporter import export_urdf
from urdf_mim.material_agent.agent import MaterialAgent
from urdf_mim.domain.robot import Robot


class RobotManager:
    """Main entry point for programmatic use."""

    def __init__(self, robot: Robot, mesh_dirs: Optional[List[str]] = None):
        self.robot = robot
        self.name = robot.name  # base name for exported files
        self.mesh_dirs = mesh_dirs or []
        self.calculator = InertiaCalculator(mesh_dirs=self.mesh_dirs)
        self.validator = Validator()
        self.agent = MaterialAgent()
        self.undo_stack: list = []  # (label, state before the change)
        self.redo_stack: list = []  # (label, state after the change)
        self._editing = False

    def _state(self) -> dict:
        return {n: (l.inertial, l.material_assignment) for n, l in self.robot.links.items()}

    @contextmanager
    def edit(self, label: str):
        """Record everything changed inside the block as one undo step."""
        if self._editing:
            yield
            return
        self._editing, before = True, self._state()
        try:
            yield
        finally:
            self._editing = False
            if self._state() != before:
                self.undo_stack.append((label, before))
                self.redo_stack.clear()

    def _step(self, source: list, target: list) -> Optional[str]:
        if not source:
            return None
        label, state = source.pop()
        target.append((label, self._state()))
        for name, (inertial, material) in state.items():
            link = self.robot.links[name]
            link.inertial, link.material_assignment = inertial, material
        return label

    def undo(self) -> Optional[str]:
        return self._step(self.undo_stack, self.redo_stack)

    def redo(self) -> Optional[str]:
        return self._step(self.redo_stack, self.undo_stack)

    @classmethod
    def load(cls, urdf_path: str | Path, mesh_dirs: Optional[List[str]] = None) -> "RobotManager":
        robot = load_urdf(urdf_path, mesh_dirs=mesh_dirs)
        mgr = cls(robot, mesh_dirs=mesh_dirs)
        # robot.urdf and robot.urdf.xacro both give "robot"
        stem = Path(urdf_path).stem
        mgr.name = stem[:-5] if stem.lower().endswith(".urdf") else stem
        return mgr

    def recompute(self, density: Optional[float] = None, fill_factor: float = 1.0, only: Optional[List[str]] = None):
        with self.edit("recompute"):
            self.calculator.recompute_robot(self.robot, density=density, fill_factor=fill_factor, only_links=only)

    def set_mass(self, link_name: str, mass: float):
        with self.edit(f"mass of {link_name}"):
            return self.calculator.set_mass(self.robot, link_name, mass)

    def set_density(self, link_name: str, density: float, fill_factor: float = 1.0):
        with self.edit(f"density of {link_name}"):
            return self.calculator.set_density(self.robot, link_name, density, fill_factor)

    def validate(self):
        return self.validator.validate(self.robot)

    def export(self, output_path: str | Path):
        return export_urdf(self.robot, output_path)

    def summary(self) -> str:
        return self.robot.summary()
