"""
Streamlit Graphical Interface for URDF Mass and Inertia Manager
Run with:  streamlit run src/urdf_mim/ui/streamlit_app.py
or:        urdf-mim-gui
"""

from __future__ import annotations

import tempfile
from pathlib import Path
from typing import Optional, List, Tuple

import numpy as np
import pandas as pd
import streamlit as st

# ---------------------------------------------------------------------------
# Page config must be first Streamlit command
# ---------------------------------------------------------------------------
st.set_page_config(
    page_title="URDF Mass & Inertia Manager",
    page_icon=":material/adjust:",
    layout="wide",
    initial_sidebar_state="expanded",
)

# ---------------------------------------------------------------------------
# Package imports
# ---------------------------------------------------------------------------
import sys
ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from urdf_mim.app import RobotManager
from urdf_mim.ui.style import CSS, HEADER
from urdf_mim.services.xacro_exporter import export_xacro_zip
from urdf_mim.material_agent.agent import MaterialAgent
from urdf_mim.domain.robot import Robot
from urdf_mim.geometry_engine.mesh_processor import load_mesh
from urdf_mim.ui.folders import (
    clean_path, find_mesh_dirs, find_urdfs, link_transforms, pick_folder,
    pose_matrix, transform_points,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def robot_to_dataframe(robot: Robot) -> pd.DataFrame:
    rows = []
    for name, link in sorted(robot.links.items()):
        if link.inertial:
            I = link.inertial.inertia
            com = link.inertial.origin.xyz
            dens = None
            geoms = link.geometries_for_inertia()
            if geoms:
                vol = sum(max(g.volume(), 0) for g in geoms)
                if vol > 1e-12:
                    dens = link.inertial.mass / vol
            rows.append({
                "Link": name,
                "Mass (kg)": round(link.inertial.mass, 6),
                "CoM X": round(com[0], 5),
                "CoM Y": round(com[1], 5),
                "CoM Z": round(com[2], 5),
                "Ixx": round(I.ixx, 8),
                "Iyy": round(I.iyy, 8),
                "Izz": round(I.izz, 8),
                "Ixy": round(I.ixy, 8),
                "Ixz": round(I.ixz, 8),
                "Iyz": round(I.iyz, 8),
                "Density (kg/m³)": round(dens, 1) if dens else None,
                "Has geometry": bool(geoms),
            })
        else:
            rows.append({
                "Link": name,
                "Mass (kg)": None,
                "CoM X": None, "CoM Y": None, "CoM Z": None,
                "Ixx": None, "Iyy": None, "Izz": None,
                "Ixy": None, "Ixz": None, "Iyz": None,
                "Density (kg/m³)": None,
                "Has geometry": bool(link.geometries_for_inertia()),
            })
    return pd.DataFrame(rows)


def build_mesh_dirs(meshes_folder: Optional[str], urdf_path: Optional[Path]) -> List[str]:
    dirs: List[str] = []
    if meshes_folder and meshes_folder.strip():
        mf = Path(meshes_folder.strip()).expanduser().resolve()
        dirs.append(str(mf))
        dirs.append(str(mf / "meshes"))
        dirs.append(str(mf / "mesh"))
        dirs.extend(str(d) for d in find_mesh_dirs(str(mf)))
    if urdf_path is not None:
        parent = urdf_path.parent
        dirs.extend([
            str(parent),
            str(parent / "meshes"),
            str(parent / "mesh"),
            str(parent.parent),
            str(parent.parent / "meshes"),
        ])
    # unique preserve order
    seen, out = set(), []
    for d in dirs:
        if d not in seen:
            seen.add(d)
            out.append(d)
    return out


def count_and_load_meshes(mgr: RobotManager) -> Tuple[int, int, List[str]]:
    """Returns (found_count, total_mesh_refs, missing_list)."""
    found, total, missing = 0, 0, []
    for link in mgr.robot.links.values():
        for g in link.geometries_for_inertia():
            if hasattr(g, "filename") and g.filename:
                total += 1
                if getattr(g, "_mesh", None) is None:
                    g._mesh = load_mesh(
                        g.filename,
                        getattr(g, "scale", (1.0, 1.0, 1.0)),
                        mgr.mesh_dirs,
                    )
                if g._mesh is not None:
                    found += 1
                else:
                    missing.append(g.filename)
    return found, total, list(dict.fromkeys(missing))


def shape_mesh(mgr: RobotManager, g):
    """Triangle mesh for an STL/DAE/OBJ file or a box, cylinder or sphere."""
    import trimesh

    if hasattr(g, "filename"):
        if g._mesh is None and g.filename:
            g._mesh = load_mesh(g.filename, g.scale, mgr.mesh_dirs)
        return g._mesh
    if hasattr(g, "size"):
        return trimesh.creation.box(extents=g.size)
    if hasattr(g, "length"):
        return trimesh.creation.cylinder(radius=g.radius, height=g.length)
    return trimesh.creation.icosphere(subdivisions=3, radius=g.radius)


def show_link_preview(mgr: RobotManager, name: str, key: str):
    """3D view of one link in its own frame, with its center of mass."""
    import plotly.graph_objects as go

    link = mgr.robot.links[name]
    fig = go.Figure()
    for g in link.visual or link.collision:
        mesh = shape_mesh(mgr, g)
        if mesh is None:
            continue
        v = transform_points(pose_matrix(g.origin), mesh.vertices)
        f = np.asarray(mesh.faces)
        fig.add_trace(go.Mesh3d(
            x=v[:, 0], y=v[:, 1], z=v[:, 2], i=f[:, 0], j=f[:, 1], k=f[:, 2],
            color="#4C78A8", opacity=0.6, flatshading=True, name=name,
        ))
    if not fig.data:
        st.info(f"No 3D shape to show for {name}. Check that its mesh file was found.")
        return
    if link.inertial:
        c = link.inertial.origin.xyz
        fig.add_trace(go.Scatter3d(
            x=[c[0]], y=[c[1]], z=[c[2]], mode="markers",
            marker=dict(size=6, color="red", symbol="diamond"), name="Center of mass",
        ))
    fig.update_layout(scene=dict(aspectmode="data", camera=dict(eye=dict(x=1.7, y=1.7, z=1.3))), height=450,
                      margin=dict(l=0, r=0, t=0, b=0), showlegend=False)
    st.plotly_chart(fig.update_layout(paper_bgcolor="rgba(0,0,0,0)", font_color="#E6ECEF"), width="stretch", key=key)
    if link.inertial:
        st.caption(f"{name}: {link.inertial.mass:.4f} kg. The red diamond is the center of mass.")


def make_3d_figure(mgr: RobotManager, show_com: bool = True, show_labels: bool = True):
    """Build a Plotly 3D figure of all loaded meshes + CoM markers."""
    import plotly.graph_objects as go

    fig = go.Figure()
    colors = [
        "#4C78A8", "#F58518", "#E45756", "#72B7B2", "#54A24B",
        "#EECA3B", "#B279A2", "#FF9DA6", "#9D755D", "#BAB0AC",
    ]

    link_names = sorted(mgr.robot.links.keys())
    any_mesh = False
    poses = link_transforms(mgr.robot)

    for idx, name in enumerate(link_names):
        link = mgr.robot.links[name]
        color = colors[idx % len(colors)]
        geoms = link.geometries_for_inertia()

        for g in geoms:
            mesh = shape_mesh(mgr, g)
            if mesh is None:
                continue

            any_mesh = True
            verts = transform_points(poses[name] @ pose_matrix(g.origin), mesh.vertices)
            faces = np.asarray(mesh.faces)

            fig.add_trace(go.Mesh3d(
                x=verts[:, 0], y=verts[:, 1], z=verts[:, 2],
                i=faces[:, 0], j=faces[:, 1], k=faces[:, 2],
                color=color,
                opacity=0.75,
                name=name,
                showlegend=True,
                flatshading=True,
                lighting=dict(ambient=0.55, diffuse=0.8, specular=0.2),
            ))

        # CoM marker
        if show_com and link.inertial is not None:
            com = transform_points(poses[name], link.inertial.origin.xyz)
            fig.add_trace(go.Scatter3d(
                x=[com[0]], y=[com[1]], z=[com[2]],
                mode="markers+text" if show_labels else "markers",
                marker=dict(size=6, color="red", symbol="diamond"),
                text=[f"CoM:{name}"] if show_labels else None,
                textposition="top center",
                name=f"CoM {name}",
                showlegend=False,
            ))

    if not any_mesh:
        # Fallback: show CoM points only
        xs, ys, zs, labels = [], [], [], []
        for name, link in mgr.robot.links.items():
            if link.inertial:
                c = transform_points(poses[name], link.inertial.origin.xyz)
                xs.append(c[0]); ys.append(c[1]); zs.append(c[2])
                labels.append(name)
        if xs:
            fig.add_trace(go.Scatter3d(
                x=xs, y=ys, z=zs,
                mode="markers+text",
                marker=dict(size=8, color="crimson"),
                text=labels,
                textposition="top center",
                name="Centers of Mass",
            ))
        fig.update_layout(
            title="No meshes loaded — showing Centers of Mass only",
            scene=dict(aspectmode="data"),
            height=600,
        )
        return fig

    fig.update_layout(
        showlegend=False,
        scene=dict(
            aspectmode="data",
            camera=dict(eye=dict(x=1.9, y=1.9, z=1.2)),
            xaxis_title="X (m)",
            yaxis_title="Y (m)",
            zaxis_title="Z (m)",
        ),
        height=650,
        margin=dict(l=0, r=0, t=0, b=0),
    )
    return fig


# ---------------------------------------------------------------------------
# Session state
# ---------------------------------------------------------------------------
if "mgr" not in st.session_state:
    st.session_state.mgr = None
if "urdf_input" not in st.session_state:
    st.session_state.urdf_input = ""
if "meshes_input" not in st.session_state:
    st.session_state.meshes_input = ""


def browse(key: str, title: str):
    """Button callback: fill a path box from the system folder dialog."""
    chosen = pick_folder(title, clean_path(st.session_state[key]))
    if chosen is None:
        st.session_state.browse_failed = True
    elif chosen:
        st.session_state[key] = chosen


# ---------------------------------------------------------------------------
# Sidebar
# ---------------------------------------------------------------------------
with st.sidebar:
    st.markdown(CSS, unsafe_allow_html=True)
    st.title("URDF MIM")
    st.caption("Mass & Inertia Manager")

    st.header("1. Load Robot")

    st.text_input(
        "URDF folder, robot folder or .urdf file",
        placeholder=r"C:\...\my_robot",
        help="Pick the whole robot folder and both URDFs and meshes are found for you.",
        key="urdf_input",
    )
    st.button("Browse for URDF folder", icon=":material/folder_open:", width="stretch",
              on_click=browse, args=("urdf_input", "Choose the URDF or robot folder"))

    source = clean_path(st.session_state.urdf_input)
    urdfs = find_urdfs(source)
    urdf_path = None
    if len(urdfs) == 1:
        urdf_path = urdfs[0]
        st.caption(f"Found {urdf_path.name}")
    elif urdfs:
        urdf_path = st.selectbox(
            f"{len(urdfs)} robot files found", urdfs,
            format_func=lambda p: str(p.relative_to(Path(source).expanduser())),
        )
    elif source:
        st.error("No .urdf or .xacro file found there. Check the path.")

    st.text_input(
        "Meshes folder (optional)",
        placeholder="Found automatically if inside the robot folder",
        help="Only needed if the meshes are stored somewhere else.",
        key="meshes_input",
    )
    st.button("Browse for meshes folder", icon=":material/folder_open:", width="stretch",
              on_click=browse, args=("meshes_input", "Choose the meshes folder"))
    meshes_input = clean_path(st.session_state.meshes_input)

    if st.session_state.pop("browse_failed", False):
        st.warning("Couldn't open a folder window here. Paste the folder path instead.")

    if st.button("Load robot", icon=":material/play_arrow:", type="primary", width="stretch", disabled=urdf_path is None):
        urdf_path = Path(urdf_path).resolve()
        # If the chosen folder is the robot folder, search it for meshes too.
        search = meshes_input or (source if Path(source).expanduser().is_dir() else "")
        mesh_dirs = build_mesh_dirs(search, urdf_path)
        with st.spinner(f"Loading {urdf_path.name}…"):
            try:
                mgr = RobotManager.load(str(urdf_path), mesh_dirs=mesh_dirs)
                st.session_state.mgr = mgr
                found, total, missing = count_and_load_meshes(mgr)
                st.success(f"Loaded **{urdf_path.name}**")
                if total == 0:
                    st.info("URDF has no mesh references (primitives only).")
                elif missing:
                    st.warning(
                        f"Meshes: {found}/{total} found. Choose the meshes folder above. Missing:\n"
                        + "\n".join(f"- `{m}`" for m in missing[:6])
                        + ("\n- …" if len(missing) > 6 else "")
                    )
                else:
                    st.info(f"All {found} mesh(es) found ✓")
            except Exception as e:
                st.error(f"Load failed: {e}")

    st.divider()
    with st.expander("Or upload a single URDF file"):
        uploaded = st.file_uploader("Upload URDF / Xacro", type=["urdf", "xacro", "xml"])
        if uploaded is not None:
            suffix = Path(uploaded.name).suffix or ".urdf"
            with tempfile.NamedTemporaryFile(delete=False, suffix=suffix) as tmp:
                tmp.write(uploaded.getvalue())
                tmp_path = tmp.name
            mesh_dirs = build_mesh_dirs(meshes_input, None)
            try:
                mgr = RobotManager.load(tmp_path, mesh_dirs=mesh_dirs or None)
                mgr.name = Path(uploaded.name).stem.removesuffix(".urdf")
                st.session_state.mgr = mgr
                st.success(f"Uploaded: {uploaded.name}")
                found, total, missing = count_and_load_meshes(mgr)
                if missing:
                    st.warning(f"{len(missing)} mesh(es) missing — set Meshes folder above.")
            except Exception as e:
                st.error(str(e))

    if st.button("Load example (simple_arm)", width="stretch"):
        example = ROOT / "examples" / "simple_arm.urdf"
        if example.exists():
            st.session_state.mgr = RobotManager.load(example)
            st.success("Example loaded")
        else:
            st.error("Example not found")

    st.divider()
    st.header("Quick Actions")
    if st.session_state.mgr:
        if st.button("Validate", icon=":material/check_circle:", width="stretch"):
            report = st.session_state.mgr.validate()
            if report.ok:
                st.success("All checks passed")
            else:
                st.warning(report.summary())
    else:
        st.info("Load a robot to enable actions")


# ---------------------------------------------------------------------------
# Main area
# ---------------------------------------------------------------------------
st.markdown(HEADER, unsafe_allow_html=True)

mgr: Optional[RobotManager] = st.session_state.mgr

if mgr is None:
    st.info(
        "To start, use the sidebar:\n"
        "1. Click **Browse for URDF folder** and pick your robot folder\n"
        "2. Choose a robot file, if there is more than one\n"
        "3. Click **Load robot**"
    )
    st.stop()

# Metrics
try:
    found, total, missing = count_and_load_meshes(mgr)
    c1, c2, c3, c4, c5 = st.columns(5)
    c1.metric("Links", len(mgr.robot.links))
    c2.metric("Joints", len(mgr.robot.joints))
    c3.metric("Total Mass", f"{mgr.robot.total_mass():.3f} kg")
    c4.metric("Meshes", f"{found}/{total}" if total else "n/a")
    report = mgr.validate()
    c5.metric("Validation", "Passed" if report.ok else "Issues")
except Exception:
    st.warning("Could not display metrics.")
    st.stop()

undo_col, redo_col, _ = st.columns([1, 1, 3])
undo_col.button("Undo", icon=":material/undo:", on_click=mgr.undo, disabled=not mgr.undo_stack, width="stretch",
                help=f"Undo {mgr.undo_stack[-1][0]}" if mgr.undo_stack else "Nothing to undo")
redo_col.button("Redo", icon=":material/redo:", on_click=mgr.redo, disabled=not mgr.redo_stack, width="stretch",
                help=f"Redo {mgr.redo_stack[-1][0]}" if mgr.redo_stack else "Nothing to redo")

st.divider()

tab_view, tab_overview, tab_edit, tab_materials, tab_agent, tab_export = st.tabs(
    ["3D view", "Overview", "Edit links", "Materials", "AI agent", "Export"]
)

# ======================== 3D VIEW ========================
with tab_view:
    st.caption("Red diamonds mark the centers of mass.")
    col_a, col_b = st.columns([3, 1])
    with col_b:
        show_com = st.checkbox("Show Centers of Mass", value=True)
        show_labels = st.checkbox("Show CoM labels", value=False)
        st.caption("Hover over a part to see its name. Rotate / zoom with the mouse in the 3D view.")
    with col_a:
        with st.spinner("Building 3D view…"):
            fig = make_3d_figure(mgr, show_com=show_com, show_labels=show_labels)
            st.plotly_chart(fig.update_layout(paper_bgcolor="rgba(0,0,0,0)", font_color="#E6ECEF"), width="stretch")

    if missing:
        with st.expander(f"{len(missing)} mesh(es) could not be loaded"):
            for m in missing:
                st.code(m, language=None)

# ======================== OVERVIEW ========================
with tab_overview:
    st.subheader("Link Inertial Properties")
    df = robot_to_dataframe(mgr.robot)
    st.dataframe(df, width="stretch", hide_index=True)
    if not report.ok:
        st.subheader("Validation Issues")
        for issue in report.issues:
            if issue.level == "error":
                st.error(f"**{issue.link}**: {issue.message}")
            elif issue.level == "warning":
                st.warning(f"**{issue.link}**: {issue.message}")

# ======================== EDIT ========================
with tab_edit:
    st.subheader("Edit individual links")
    link_names = sorted(mgr.robot.links.keys())
    selected = st.selectbox("Select link", link_names)
    if selected:
        show_link_preview(mgr, selected, key="edit_preview")
        link = mgr.robot.links[selected]
        c1, c2 = st.columns(2)
        for g in link.geometries_for_inertia():
            shape_mesh(mgr, g)  # make sure mesh files are loaded
        volume = sum(g.volume() for g in link.geometries_for_inertia())
        with c1:
            st.markdown("**Current values**")
            if volume > 0:
                st.write(f"Volume: {volume:.6g} m³")
                if link.inertial:
                    st.write(f"Density (mass ÷ volume): **{link.inertial.mass / volume:.1f} kg/m³**")
            if link.inertial:
                st.write(f"Mass: **{link.inertial.mass:.6f} kg**")
                I = link.inertial.inertia
                st.write(f"Ixx={I.ixx:.6g}  Iyy={I.iyy:.6g}  Izz={I.izz:.6g}")
                x, y, z = link.inertial.origin.xyz
                st.write(f"CoM (m): x={x:.6g}, y={y:.6g}, z={z:.6g}")
            else:
                st.write("No inertial data")
        with c2:
            from urdf_mim.domain.material import MaterialAssignment

            mode = st.radio("Mode", ["Set mass", "Material", "Custom density"], horizontal=True)
            if mode == "Set mass":
                new_mass = st.number_input(
                    "Mass (kg)", min_value=0.0001,
                    value=float(link.inertial.mass) if link.inertial else 1.0,
                    step=0.01, format="%.4f",
                )
                if st.button("Apply mass to this link", type="primary"):
                    with mgr.edit(f"mass of {selected}"):
                        mgr.set_mass(selected, new_mass)
                        link.material_assignment = None
                    st.rerun()
            elif volume <= 0:
                st.warning("This link has no shape with a volume, so use Set mass instead.")
            else:
                material = None
                if mode == "Material":
                    material = st.selectbox(
                        "Material", MaterialAgent().list_materials(),
                        format_func=lambda m: f"{m.name} ({m.density_kg_m3:g} kg/m³)",
                        key="edit_material",
                    )
                    base = float(material.density_kg_m3)
                else:
                    base = st.number_input("Density (kg/m³)", min_value=1.0, value=1000.0, step=10.0)
                fill = st.slider("Fill factor (3D prints)", 0.05, 1.0, 1.0, 0.05, key="edit_fill")
                st.write(f"New mass: **{base * fill * volume:.4f} kg**")
                if st.button("Apply to this link", type="primary"):
                    with mgr.edit(f"density of {selected}"):
                        mgr.set_density(selected, base * fill)
                        link.material_assignment = (
                            MaterialAssignment(material=material, fill_factor=fill) if material else None
                        )
                    st.rerun()

# ======================== MATERIALS ========================
with tab_materials:
    st.subheader("Material Knowledge Base")
    agent = MaterialAgent()
    mats = agent.list_materials()
    mat_df = pd.DataFrame([{
        "ID": m.id, "Name": m.name, "Category": m.category,
        "Density": m.density_kg_m3,
        "Notes": (m.notes[:80] + "…") if len(m.notes) > 80 else m.notes,
    } for m in mats])
    st.dataframe(mat_df, width="stretch", hide_index=True)

    st.divider()
    st.subheader("Apply material to links")
    mat_ids = [m.id for m in mats]
    chosen = st.selectbox("Material", mat_ids, format_func=lambda i: next(m.name for m in mats if m.id == i))
    fill_m = st.slider("Fill factor", 0.05, 1.0, 1.0, 0.05, key="mat_fill")
    targets = st.multiselect("Target links", link_names, default=link_names[:1])
    if targets:
        shown = st.selectbox("Preview link", targets, key="mat_preview_link") if len(targets) > 1 else targets[0]
        show_link_preview(mgr, shown, key="material_preview")
    if st.button("Apply material", type="primary") and targets:
        mat = next(m for m in mats if m.id == chosen)
        dens = mat.recommended_density(fill_m)
        from urdf_mim.domain.material import MaterialAssignment
        with mgr.edit(f"{mat.name} on {len(targets)} link(s)"):
            for name in targets:
                mgr.set_density(name, dens, fill_factor=1.0)
                mgr.robot.links[name].material_assignment = MaterialAssignment(material=mat, fill_factor=fill_m)
        st.success(f"Applied {mat.name} to {len(targets)} link(s)")
        st.rerun()

# ======================== AI AGENT ========================
with tab_agent:
    st.subheader("Material research agent")
    query = st.text_input("Describe the part / material", placeholder="e.g. 3D printed PETG with 20% infill")
    if st.button("Ask agent", type="primary") and query:
        with st.spinner("Thinking…"):
            recs = agent.recommend(query)
        for i, r in enumerate(recs):
            m = r["material"]
            with st.expander(
                f"#{i}  {m.name}  —  {r['density']:.0f} kg/m³  ({r['confidence']:.0%})",
                expanded=(i == 0),
            ):
                st.write(r["rationale"])
                apply_to = st.multiselect("Apply to links", link_names, key=f"apply_{i}")
                if st.button(f"Apply #{i}", key=f"btn_{i}") and apply_to:
                    with mgr.edit(f"{m.name} on {len(apply_to)} link(s)"):
                        for name in apply_to:
                            mgr.set_density(name, r["density"], fill_factor=1.0)
                    st.success(f"Applied to {apply_to}")
                    st.rerun()

# ======================== EXPORT ========================
with tab_export:
    st.subheader("Export updated URDF")
    if st.button("Generate URDF", type="primary"):
        with tempfile.NamedTemporaryFile(delete=False, suffix=".urdf") as tmp:
            out_path = Path(tmp.name)
        mgr.export(out_path)
        st.download_button(
            "Download updated URDF", icon=":material/download:",
            data=out_path.read_bytes(),
            file_name="robot_updated.urdf",
            mime="application/xml",
        )
    st.divider()
    st.subheader("Export as Xacro, one file per link")
    st.download_button(
        "Download Xacro files (.zip)", icon=":material/download:",
        data=export_xacro_zip(mgr.robot, mgr.name),
        file_name=f"{mgr.name}.zip",
        mime="application/zip",
    )
    st.divider()
    st.code(mgr.summary(), language=None)
