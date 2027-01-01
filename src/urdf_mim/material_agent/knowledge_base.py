"""Local material knowledge base."""

from __future__ import annotations

import json
from pathlib import Path
from typing import List, Optional

from urdf_mim.domain.material import Material


class MaterialKnowledgeBase:
    def __init__(self, path: Optional[str | Path] = None):
        if path is None:
            # Default location relative to package
            path = Path(__file__).resolve().parents[3] / "data" / "materials" / "materials.json"
        self.path = Path(path)
        self.materials: List[Material] = []
        self._load()

    def _load(self) -> None:
        if not self.path.is_file():
            self.materials = []
            return
        with open(self.path, "r", encoding="utf-8") as f:
            data = json.load(f)
        self.materials = [
            Material(
                id=item["id"],
                name=item["name"],
                category=item["category"],
                density_kg_m3=float(item["density_kg_m3"]),
                typical_fill_range=tuple(item.get("typical_fill_range", [1.0, 1.0])),
                youngs_modulus_gpa=item.get("youngs_modulus_gpa"),
                notes=item.get("notes", ""),
                processes=item.get("processes", []),
                sources=item.get("sources", []),
            )
            for item in data
        ]

    def list_all(self) -> List[Material]:
        return list(self.materials)

    def get(self, material_id: str) -> Optional[Material]:
        for m in self.materials:
            if m.id == material_id:
                return m
        return None

    def search(self, query: str) -> List[Material]:
        tokens = [t for t in query.lower().replace(",", " ").split() if len(t) > 1]
        if not tokens:
            return []
        results = []
        for m in self.materials:
            text = " ".join([
                m.id.lower(),
                m.name.lower(),
                m.category.lower(),
                m.notes.lower(),
                " ".join(p.lower() for p in m.processes),
            ])
            if any(tok in text for tok in tokens):
                results.append(m)

        def score(mat: Material) -> int:
            text = " ".join([mat.id, mat.name, mat.category, mat.notes] + mat.processes).lower()
            return sum(1 for t in tokens if t in text)

        results.sort(key=score, reverse=True)
        return results

    def recommend_for_process(self, process: str) -> List[Material]:
        process = process.lower()
        return [m for m in self.materials if any(process in p.lower() for p in m.processes)]
