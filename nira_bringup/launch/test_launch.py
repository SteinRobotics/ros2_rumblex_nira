"""Forward the offline desktop launch without requiring visualization on the robot."""

from ament_index_python.packages import PackageNotFoundError, get_package_share_path
from launch.launch_description_sources import get_launch_description_from_python_launch_file


def generate_launch_description():
    try:
        share = get_package_share_path("nira_viz")
    except PackageNotFoundError as error:
        raise RuntimeError(
            "The offline launch requires nira_viz. Build and source the desktop "
            "workspace or use target_launch.py on the robot."
        ) from error

    return get_launch_description_from_python_launch_file(str(share / "launch" / "test_launch.py"))
