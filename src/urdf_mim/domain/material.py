"""Material definitions and assignments."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class Material:
    id: str
    name: str
    category: str  # metal, plastic, composite, wood, foam, other
    density_kg_m3: float
    typical_fill_range: tuple[float, float] = (1.0, 1.0)
    youngs_modulus_gpa: Optional[float] = None
    notes: str = ""
    processes: List[str] = field(default_factory=list)
    sources: List[str] = field(default_factory=list)

    def recommended_density(self, fill_factor: float = 1.0) -> float:
        fill = max(0.01, min(1.0, fill_factor))
        return self.density_kg_m3 * fill


@dataclass
class MaterialAssignment:
    material: Material
    fill_factor: float = 1.0
    notes: str = ""

    @property
    def effective_density(self) -> float:
        return self.material.recommended_density(self.fill_factor)
