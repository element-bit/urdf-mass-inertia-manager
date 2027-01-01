"""Physical plausibility validation."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List

from urdf_mim.domain.robot import Robot


@dataclass
class ValidationIssue:
    level: str  # "error", "warning", "info"
    link: str
    message: str


@dataclass
class ValidationReport:
    issues: List[ValidationIssue] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not any(i.level == "error" for i in self.issues)

    def summary(self) -> str:
        if not self.issues:
            return "✓ All checks passed"
        lines = []
        for i in self.issues:
            icon = {"error": "✗", "warning": "⚠", "info": "ℹ"}.get(i.level, "•")
            lines.append(f"{icon} [{i.level.upper()}] {i.link}: {i.message}")
        return "\n".join(lines)


class Validator:
    def validate(self, robot: Robot) -> ValidationReport:
        report = ValidationReport()

        for name, link in robot.links.items():
            if link.inertial is None:
                report.issues.append(
                    ValidationIssue("warning", name, "No inertial properties defined")
                )
                continue

            iner = link.inertial
            if iner.mass <= 0:
                report.issues.append(
                    ValidationIssue("error", name, f"Mass is non-positive ({iner.mass})")
                )
            elif iner.mass < 1e-4:
                report.issues.append(
                    ValidationIssue("warning", name, f"Mass is extremely small ({iner.mass:.2e} kg)")
                )
            elif iner.mass > 500:
                report.issues.append(
                    ValidationIssue("warning", name, f"Mass is very large ({iner.mass:.1f} kg)")
                )

            if not iner.inertia.is_physical():
                report.issues.append(
                    ValidationIssue("error", name, "Inertia tensor is not physically possible")
                )

            # Rough density sanity if we have volume
            geoms = link.geometries_for_inertia()
            if any(getattr(g, "is_approximate", lambda: False)() for g in geoms):
                report.issues.append(ValidationIssue(
                    "warning", name,
                    "Mesh is not a closed solid: recomputed values are estimates from its outer hull",
                ))
            if geoms:
                vol = sum(g.volume() for g in geoms)
                if vol > 1e-9:
                    dens = iner.mass / vol
                    if dens < 50:
                        report.issues.append(
                            ValidationIssue("warning", name, f"Very low density ({dens:.1f} kg/m³)")
                        )
                    elif dens > 20000:
                        report.issues.append(
                            ValidationIssue("warning", name, f"Unrealistically high density ({dens:.1f} kg/m³)")
                        )

        total = robot.total_mass()
        if total < 0.01:
            report.issues.append(
                ValidationIssue("warning", "robot", f"Total mass is very low ({total:.4f} kg)")
            )

        return report
