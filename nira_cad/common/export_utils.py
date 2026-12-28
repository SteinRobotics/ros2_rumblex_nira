"""Write shared CAD parts to the Nira export directory."""

from pathlib import Path

from build123d import export_step, export_stl


GENERATED_DIR = Path(__file__).resolve().parents[1] / "generated"


def export_sides(name, build):
    """Standalone preview and STEP/STL export for a left/right part pair."""
    from utils.ocp_utils import show

    for side in ("left", "right"):
        part = build(side)
        label = f"{name}_{side}"
        export_common_part(part, label, stl=True)
        show(part, name=label, clear=True)


def export_common_part(part, name: str, *, stl: bool = False) -> None:
    export_dir = GENERATED_DIR / "nira"
    step_dir = export_dir / "step"
    step_dir.mkdir(parents=True, exist_ok=True)
    export_step(part, str(step_dir / f"{name}.step"))
    if stl:
        stl_dir = export_dir / "stl"
        stl_dir.mkdir(parents=True, exist_ok=True)
        export_stl(part, str(stl_dir / f"{name}.stl"))
