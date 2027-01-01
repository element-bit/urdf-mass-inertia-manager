"""AI Material Research Agent (local KB + optional LLM)."""

from __future__ import annotations

import os
from typing import List, Optional

from urdf_mim.domain.material import Material, MaterialAssignment
from urdf_mim.material_agent.knowledge_base import MaterialKnowledgeBase


class MaterialAgent:
    def __init__(self, kb: Optional[MaterialKnowledgeBase] = None):
        self.kb = kb or MaterialKnowledgeBase()
        self._openai_client = None
        api_key = os.environ.get("OPENAI_API_KEY")
        if api_key:
            try:
                from openai import OpenAI
                self._openai_client = OpenAI(api_key=api_key)
            except Exception:
                self._openai_client = None

    def list_materials(self) -> List[Material]:
        return self.kb.list_all()

    def search(self, query: str) -> List[Material]:
        return self.kb.search(query)

    def recommend(
        self,
        description: str,
        fill_factor: float = 1.0,
    ) -> List[dict]:
        """
        Return a list of recommendation dicts:
        {
            "material": Material,
            "density": float,
            "fill_factor": float,
            "rationale": str,
            "confidence": float
        }
        """
        # First try local knowledge base
        hits = self.kb.search(description)
        recommendations = []

        for m in hits[:5]:
            # Adjust fill for plastics if user mentioned infill
            ff = fill_factor
            desc_lower = description.lower()
            if "infill" in desc_lower or "3d print" in desc_lower or "fdm" in desc_lower:
                if m.category == "plastic":
                    # Try to extract percentage
                    import re
                    match = re.search(r"(\d+)\s*%", description)
                    if match:
                        ff = float(match.group(1)) / 100.0
                    else:
                        ff = 0.2  # default reasonable infill
            dens = m.recommended_density(ff)
            recommendations.append({
                "material": m,
                "density": dens,
                "fill_factor": ff,
                "rationale": m.notes or f"Matched on '{description}'",
                "confidence": 0.85 if m in hits[:2] else 0.6,
            })

        # If LLM available and few local hits, ask it
        if self._openai_client and len(recommendations) < 2:
            llm_rec = self._ask_llm(description)
            if llm_rec:
                recommendations.insert(0, llm_rec)

        if not recommendations:
            # Fallback generic
            recommendations.append({
                "material": Material(
                    id="generic_plastic",
                    name="Generic Engineering Plastic",
                    category="plastic",
                    density_kg_m3=1200,
                    notes="Fallback recommendation",
                ),
                "density": 1200 * fill_factor,
                "fill_factor": fill_factor,
                "rationale": "No strong match found; using generic plastic density.",
                "confidence": 0.3,
            })

        return recommendations

    def _ask_llm(self, description: str) -> Optional[dict]:
        if not self._openai_client:
            return None
        try:
            prompt = (
                "You are a materials expert for robotics. "
                "Given the following part description, recommend a realistic material "
                "and density in kg/m³. Reply in JSON with keys: "
                "name, density_kg_m3, category, notes, confidence (0-1).\n\n"
                f"Description: {description}"
            )
            resp = self._openai_client.chat.completions.create(
                model="gpt-4o-mini",
                messages=[{"role": "user", "content": prompt}],
                temperature=0.2,
            )
            text = resp.choices[0].message.content
            import json, re
            match = re.search(r"\{.*\}", text, re.DOTALL)
            if not match:
                return None
            data = json.loads(match.group(0))
            mat = Material(
                id=data.get("name", "llm_material").lower().replace(" ", "_"),
                name=data.get("name", "LLM Recommendation"),
                category=data.get("category", "other"),
                density_kg_m3=float(data.get("density_kg_m3", 1000)),
                notes=data.get("notes", ""),
            )
            return {
                "material": mat,
                "density": mat.density_kg_m3,
                "fill_factor": 1.0,
                "rationale": mat.notes,
                "confidence": float(data.get("confidence", 0.7)),
            }
        except Exception:
            return None

    def apply(
        self,
        robot,
        link_names: List[str],
        recommendation: dict,
    ) -> None:
        """Apply a recommendation to the given links."""
        from urdf_mim.domain.material import MaterialAssignment
        mat = recommendation["material"]
        ff = recommendation.get("fill_factor", 1.0)
        assignment = MaterialAssignment(material=mat, fill_factor=ff)
        for name in link_names:
            if name in robot.links:
                robot.links[name].material_assignment = assignment
