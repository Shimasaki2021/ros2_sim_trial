import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


def main():

    # Package root directory
    root = Path(__file__).resolve().parent.parent

    # Input / output files
    xacro_file = root / "urdf/vehicle.urdf.xacro"
    urdf_file = root / "urdf/vehicle.urdf"
    sdf_file = root / "models/vehicle/model.sdf"

    # --------------------------------------------------
    # 1. Xacro -> URDF
    # --------------------------------------------------

    print("Generating URDF...")

    subprocess.run(
        [
            "ros2",
            "run",
            "xacro",
            "xacro",
            str(xacro_file),
            "-o",
            str(urdf_file),
        ],
        check=True,
    )

    # --------------------------------------------------
    # 2. URDF -> SDF
    # --------------------------------------------------

    print("Generating SDF...")

    result = subprocess.run(
        [
            "gz",
            "sdf",
            "-p",
            str(urdf_file),
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    sdf_file.write_text(
        result.stdout,
        encoding="utf-8",
    )

    # --------------------------------------------------
    # 3. Validate SDF
    # --------------------------------------------------

    print("Validating SDF...")

    tree = ET.parse(sdf_file)
    model = tree.getroot().find("model")

    if model is None:
        raise RuntimeError("SDF model not found")

    # Required joints
    required_joints = {
        "front_left_steering_joint",
        "front_right_steering_joint",
        "front_left_wheel_joint",
        "front_right_wheel_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    }

    actual_joints = {
        joint.get("name")
        for joint in model.findall("joint")
    }

    missing_joints = required_joints - actual_joints

    if missing_joints:
        raise RuntimeError(
            f"Missing joints: {missing_joints}"
        )

    # Required plugins
    required_plugins = {
        "gz::sim::systems::AckermannSteering",
        "gz::sim::systems::PosePublisher",
        "gz::sim::systems::JointStatePublisher",
    }

    actual_plugins = {
        plugin.get("name")
        for plugin in model.findall("plugin")
    }

    missing_plugins = required_plugins - actual_plugins

    if missing_plugins:
        raise RuntimeError(
            f"Missing plugins: {missing_plugins}"
        )

    print("Validation OK")
    print(f"URDF: {urdf_file}")
    print(f"SDF : {sdf_file}")
    print("Vehicle model generation completed.")


if __name__ == "__main__":
    main()
