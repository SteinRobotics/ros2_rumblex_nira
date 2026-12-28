# Nira CAD

`robot_nira.py` and `robot_nira/` contain the complete robot assembly and its
components. `boards/`, `common/` and `utils/` provide the helpers used by this model.
Use a local `.venv` with build123d and the dependencies in `requirements-laser.txt`.

Create and activate the environment from this directory:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-laser.txt
source .venv/bin/activate
```

The HLS3950M servo defaults to simplified geometry in assemblies. Use
`build_model(detail="detailed")` for inspection. Running
`.venv/bin/python -m common.servo_feetech_hls3950m` inside the resource wrapper
exports the detailed STEP and sample cutout DXFs and opens the viewer.
See [servo interfaces and dimensions](DESIGN.md#hls3950m-servo).

The Feetech brackets are built from sketches and require no vendor STEP files.
Generated exports are local, ignored files. Tracked runtime meshes remain in `../nira_description/meshes/nira/`.

Read [AGENTS.md](AGENTS.md) before running CAD jobs. Run one bounded job at a time,
with the memory limits and timeout documented there. Do not regenerate all meshes
as a routine software check.

With ROS sourced and `xacro` and `PyYAML` available, run
`.venv/bin/python robot_nira.py` inside the resource wrapper. The headless
export builds the standing assembly once, stages its nine STL files, and
checks the mesh set, scale, link bounds, horn bores and joint transforms
against the expanded URDF before copying them into `nira_description`.
Add `--local-only` to validate and write just `generated/nira/stl/`.
Rebuild `nira_description` after mesh names change. Individual assembly
modules still provide STEP exports and interactive previews.

To export an individual Feetech bracket into
`generated/nira/step/`, run `.venv/bin/python -m common.bracket_bottom` or
`.venv/bin/python -m common.bracket_side` inside the same wrapper.

`generate_dxf.py --output <new-directory>` generates thickness-separated
laser-cut jobs for Nira; use `--help` for sheet size, kerf and nesting options.
Outputs use only the `nira` directory. Retained tests validate this model and shared helpers.

See [design notes](DESIGN.md) for mounting conventions, mechanical relationships and model validation.
