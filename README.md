# URDF Mass and Inertia Manager

Inspect, correct and export the mass, center of mass and inertia of the links in a URDF robot.

## Why I built this

I needed to change the mass and material of parts in my spherical robot, Raven, but the URDF export I was using didn't let me. I built this tool to inspect and correct those values directly in the URDF.

![The app showing the example arm](docs/screenshot.png)

## Demo

[Watch the demo](urdf_manager_demo.mp4)

## Features

- Browse to a robot folder; URDF and mesh files are found automatically
- 3D view of the whole robot and of the link being edited
- Enter a link's measured mass, or choose its material or density, without changing other links
- Apply one of the built-in materials to several chosen links
- Undo and redo
- Checks for missing, zero or physically impossible values and broken joints
- Export a single URDF, or a zip with one Xacro file per link

## Quick start

Requires Python 3.11 or newer (3.12 recommended).

**Windows:** double-click `run_gui.bat`.

**Linux and macOS:**

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e .
urdf-mim-gui
```

In the app, click **Browse for URDF folder**, pick your robot folder, then **Load robot**.
To try it without a robot, click **Load example**.

## Before you trust the numbers

Recalculating assumes each link is a solid of uniform density. For hollow parts, or assemblies with
motors and electronics, this can be very wrong. Keep CAD values where they are reliable, and weigh
real parts when you can. Setting a mass also recalculates center of mass and inertia from the shape,
replacing the existing values. A measured mass does not tell the tool how the weight is spread.
Meshes that are not closed solids are estimated from their outer hull, with a warning.

These are geometry-based estimates, not system identification: the tool does not fit values to
recorded motion from a physical robot.

Keep a copy of your original files.

## Limitations

- Xacro macros are not expanded. Convert first with `xacro my_robot.urdf.xacro > my_robot.urdf`.
  This includes the per-link files this app exports.
- The 3D view shows all joints at zero.
- Undo history is lost when you reload the robot or refresh the page.
- The Windows folder dialog opens on the computer that runs the app.

## Command line

| Command | What it does |
|---|---|
| `info` | Show links, masses and inertias |
| `validate` | Run the checks |
| `recompute` | Recalculate inertia from geometry at a given density |
| `set-mass` | Set one link's mass |
| `set-density` | Set one link's density |
| `export` | Write the URDF out again |
| `list-materials` | List the built-in materials |
| `agent` | Suggest materials from a description |

```bash
urdf-mim info examples/simple_arm.urdf
urdf-mim set-mass examples/simple_arm.urdf base_link 3 -o updated.urdf
```

## Material suggestions

Suggestions come from a keyword search of `data/materials/materials.json`, which you can extend.
If you install with `pip install -e ".[ai]"` and set `OPENAI_API_KEY`, OpenAI is asked only when
the search finds fewer than two matches. Your description is then sent to OpenAI.

## Development

```bash
pip install -e ".[dev]"
pytest
```

Code is in `src/urdf_mim`: `domain` (data models), `geometry_engine` (inertia math),
`parsers`, `services` (calculate, check, export), `material_agent` and `ui`.

## License

[MIT](LICENSE)
