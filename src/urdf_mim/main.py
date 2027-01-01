"""CLI entry point for URDF Mass and Inertia Manager."""

from __future__ import annotations

from pathlib import Path
from typing import Optional, List

import typer
from rich.console import Console
from rich.table import Table
from rich.panel import Panel

from urdf_mim.app import RobotManager
from urdf_mim.material_agent.agent import MaterialAgent

app = typer.Typer(
    name="urdf-mim",
    help="URDF Mass and Inertia Manager with AI Material Research Agent",
    add_completion=False,
)
console = Console()


@app.command()
def info(
    urdf: Path = typer.Argument(..., help="Path to URDF file"),
    meshes: Optional[Path] = typer.Option(None, help="Directory containing mesh files"),
):
    """Show robot summary (links, masses, inertias)."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)
    console.print(Panel(mgr.summary(), title="Robot Summary", border_style="cyan"))


@app.command()
def recompute(
    urdf: Path = typer.Argument(..., help="Path to URDF file"),
    density: Optional[float] = typer.Option(None, "--density", "-d", help="Uniform density (kg/m³)"),
    fill: float = typer.Option(1.0, "--fill", help="Fill factor (0-1) for additive manufacturing"),
    output: Optional[Path] = typer.Option(None, "--output", "-o", help="Output URDF path"),
    meshes: Optional[Path] = typer.Option(None, help="Mesh directory"),
):
    """Recompute all inertias from geometry using the given density."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)

    if density is None:
        console.print("[yellow]No density given – using existing masses where possible, otherwise 1000 kg/m³[/yellow]")
        density = 1000.0

    mgr.recompute(density=density, fill_factor=fill)
    report = mgr.validate()
    console.print(mgr.summary())
    console.print(Panel(report.summary(), title="Validation", border_style="green" if report.ok else "red"))

    if output:
        path = mgr.export(output)
        console.print(f"[green]Exported → {path}[/green]")


@app.command("set-mass")
def set_mass(
    urdf: Path = typer.Argument(...),
    link: str = typer.Argument(..., help="Link name"),
    mass: float = typer.Argument(..., help="Mass in kg"),
    output: Optional[Path] = typer.Option(None, "--output", "-o"),
    meshes: Optional[Path] = typer.Option(None),
):
    """Set absolute mass for a link and recompute its inertia."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)
    mgr.set_mass(link, mass)
    console.print(f"Set {link} mass = {mass} kg")
    console.print(mgr.summary())
    if output:
        mgr.export(output)
        console.print(f"[green]Exported → {output}[/green]")


@app.command("set-density")
def set_density(
    urdf: Path = typer.Argument(...),
    link: str = typer.Argument(...),
    density: float = typer.Argument(..., help="Density kg/m³"),
    fill: float = typer.Option(1.0, "--fill"),
    output: Optional[Path] = typer.Option(None, "--output", "-o"),
    meshes: Optional[Path] = typer.Option(None),
):
    """Set density for a link and recompute its inertia."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)
    mgr.set_density(link, density, fill_factor=fill)
    console.print(f"Set {link} density = {density} kg/m³ (fill={fill})")
    console.print(mgr.summary())
    if output:
        mgr.export(output)
        console.print(f"[green]Exported → {output}[/green]")


@app.command()
def validate(
    urdf: Path = typer.Argument(...),
    meshes: Optional[Path] = typer.Option(None),
):
    """Run physical validation checks."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)
    report = mgr.validate()
    style = "green" if report.ok else "red"
    console.print(Panel(report.summary(), title="Validation Report", border_style=style))


@app.command()
def export(
    urdf: Path = typer.Argument(...),
    output: Path = typer.Argument(...),
    meshes: Optional[Path] = typer.Option(None),
):
    """Export the current robot (useful after programmatic edits)."""
    mesh_dirs = [str(meshes)] if meshes else None
    mgr = RobotManager.load(urdf, mesh_dirs=mesh_dirs)
    path = mgr.export(output)
    console.print(f"[green]Exported → {path}[/green]")


@app.command("list-materials")
def list_materials():
    """List materials from the knowledge base."""
    agent = MaterialAgent()
    table = Table(title="Material Knowledge Base")
    table.add_column("ID", style="cyan")
    table.add_column("Name")
    table.add_column("Category")
    table.add_column("Density (kg/m³)", justify="right")
    table.add_column("Notes")

    for m in agent.list_materials():
        table.add_row(
            m.id,
            m.name,
            m.category,
            f"{m.density_kg_m3:.0f}",
            m.notes[:60] + ("…" if len(m.notes) > 60 else ""),
        )
    console.print(table)


@app.command()
def agent(
    query: str = typer.Argument(..., help="Natural language material question"),
    fill: float = typer.Option(1.0, "--fill", help="Default fill factor"),
):
    """Ask the Material Research Agent for recommendations."""
    mat_agent = MaterialAgent()
    recs = mat_agent.recommend(query, fill_factor=fill)

    console.print(Panel(f"[bold]Query:[/bold] {query}", border_style="blue"))
    for i, r in enumerate(recs):
        m = r["material"]
        console.print(
            f"\n[cyan]#{i}[/cyan] [bold]{m.name}[/bold] ({m.category})\n"
            f"   Density : {r['density']:.1f} kg/m³  (fill={r['fill_factor']:.2f})\n"
            f"   Confidence: {r['confidence']:.0%}\n"
            f"   {r['rationale']}"
        )


if __name__ == "__main__":
    app()
