import json
from pathlib import Path
from textwrap import dedent


OUT = Path(__file__).with_name("Pleuth_PlantCrawler_AWS_Isaac_ROS2.ipynb")


def md(cell_id, source):
    return {"cell_type": "markdown", "id": cell_id, "metadata": {"id": cell_id}, "source": dedent(source).strip().splitlines(True)}


def code(cell_id, source):
    return {"cell_type": "code", "execution_count": None, "id": cell_id, "metadata": {"id": cell_id}, "outputs": [], "source": dedent(source).strip().splitlines(True)}


cells = [
    md("title", """
    # Pleuth PlantCrawler — AWS Isaac Sim + ROS 2 Jazzy + Nav2 + MoveIt 2

    This notebook is the build and job-control plane for the real PlantCrawler runtime. It does **not** attempt to run Isaac Sim inside Colab. It validates robot metadata, converts exchange CAD, packages USD/URDF/SRDF/configuration, submits the bundle to the AWS GPU worker, waits for the ROS/Isaac qualification gates, and downloads the render plus evidence.

    The AWS worker must run the `pleuth-robot/isaacsim` stack. The existing `pleuth-platform` bridge sends only approved `ExecuteEvidenceMission` goals; the worker action server checks the exact payload SHA and the two safety topics before accepting motion.
    """),
    md("install-header", "## 1 — Install build-side dependencies"),
    code("install-deps", """
    import subprocess, sys
    subprocess.check_call(["apt-get", "update", "-qq"])
    subprocess.check_call(["apt-get", "install", "-y", "-qq", "unar"])
    subprocess.check_call([sys.executable, "-m", "pip", "install", "-q", "cadquery>=2.5", "trimesh>=4.5", "usd-core>=25.5", "PyYAML>=6", "requests>=2.32", "jsonschema>=4.23"])
    from pathlib import Path
    import hashlib, json, os, shutil, time, zipfile, yaml, requests

    ROOT = Path("/content/pleuth_plant_crawler")
    for name in ("input", "converted", "bundle", "output"):
        (ROOT / name).mkdir(parents=True, exist_ok=True)
    print(ROOT)
    """),
    md("settings-header", "## 2 — AWS worker and repository settings"),
    code("settings", """
    ISAAC_WORKER_URL = "https://YOUR_AWS_ISAAC_HOST"
    ISAAC_API_TOKEN = "SET_IN_COLAB_SECRETS"
    ISAAC_SIM_IMAGE = "nvcr.io/nvidia/isaac-sim:6.2.0"
    ROS_DISTRO = "jazzy"
    ROS_DOMAIN_ID = 42

    # These names must match the final URDF/USD articulation.
    ROBOT_NAME = "plant_crawler"
    ROBOT_PRIM = "/World/PlantCrawler"
    FACTORY_PRIM = "/World/Factory"
    """),
    md("upload-header", """
    ## 3 — Upload the robot and factory sources

    Upload per-link STEP/STP (preferred), GLB/glTF, URDF/Xacro, SRDF, YAML and any existing USD. Native SLDPRT/SLDASM is detected but must be exported from SolidWorks to per-link STEP; a desktop CAD kernel is required to preserve assembly mates and link separation.
    """),
    code("upload", """
    from google.colab import files
    uploaded = files.upload()
    for name, payload in uploaded.items():
        path = ROOT / "input" / Path(name).name
        path.write_bytes(payload)
        print(path.name, path.stat().st_size)
        if path.suffix.lower() == ".rar":
            extract_dir = ROOT / "input" / path.stem
            extract_dir.mkdir(exist_ok=True)
            subprocess.check_call(["unar", "-quiet", "-output-directory", str(extract_dir), str(path)])
            print("Extracted", path.name, "to", extract_dir)
    urdfs = sorted((ROOT / "input").rglob("*.urdf"))
    print("URDF files:", [str(p.relative_to(ROOT)) for p in urdfs])
    """),
    md("convert-header", "## 4 — Tessellate STEP and emit static USD + GLB"),
    code("convert", """
    import cadquery as cq
    import numpy as np
    import trimesh
    from pxr import Gf, Usd, UsdGeom

    def convert_step(source):
        shape = cq.importers.importStep(str(source)).val()
        vertices, triangles = shape.tessellate(0.1, 0.1)
        vertices = np.asarray([[v.x, v.y, v.z] for v in vertices], dtype=np.float32)
        faces = np.asarray(triangles, dtype=np.int32)
        if not len(vertices) or not len(faces):
            raise RuntimeError(f"No geometry in {source.name}")
        usd_path = ROOT / "converted" / f"{source.stem}.usda"
        stage = Usd.Stage.CreateNew(str(usd_path))
        root = UsdGeom.Xform.Define(stage, "/Asset")
        stage.SetDefaultPrim(root.GetPrim())
        UsdGeom.SetStageMetersPerUnit(stage, 0.001)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        mesh = UsdGeom.Mesh.Define(stage, "/Asset/Mesh")
        mesh.CreatePointsAttr([Gf.Vec3f(*map(float, p)) for p in vertices])
        mesh.CreateFaceVertexCountsAttr([3] * len(faces))
        mesh.CreateFaceVertexIndicesAttr(faces.reshape(-1).tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        stage.GetRootLayer().Save()
        trimesh.Trimesh(vertices=vertices * 0.001, faces=faces, process=True).export(ROOT / "converted" / f"{source.stem}.glb")
        return {"source": source.name, "usd": usd_path.name, "triangles": int(len(faces))}

    native = [p.name for p in (ROOT / "input").iterdir() if p.suffix.lower() in {".sldprt", ".sldasm"}]
    if native:
        raise RuntimeError("Export these SolidWorks files to per-link STEP first: " + ", ".join(native))
    conversions = [convert_step(p) for p in (ROOT / "input").iterdir() if p.suffix.lower() in {".step", ".stp"}]
    print(json.dumps(conversions, indent=2))
    """),
    md("spec-header", "## 5 — Define and validate articulation/control metadata"),
    code("robot-spec", """
    ROBOT_SPEC = {
      "schema_version": 1,
      "robot_name": ROBOT_NAME,
      "base": {
        "base_link": "base_link", "left_command_joints": ["left_track_joint"],
        "right_command_joints": ["right_track_joint"],
        "wheel_separation_m": None, "wheel_radius_m": None,
        "max_linear_velocity_mps": None, "max_angular_velocity_rps": None,
      },
      "manipulator": {
        "planning_group": "manipulator", "base_link": "arm_base_link", "tip_link": "tool0",
        "joints": [], "gripper_group": "gripper", "gripper_joints": [],
      },
      "sensors": {"lidar_topic": "/scan", "rgb_topic": "/camera/color/image_raw", "depth_topic": "/camera/depth/image_raw"},
    }

    missing = [f"base.{k}" for k in ("wheel_separation_m", "wheel_radius_m", "max_linear_velocity_mps", "max_angular_velocity_rps") if not isinstance(ROBOT_SPEC["base"][k], (int, float)) or ROBOT_SPEC["base"][k] <= 0]
    if not ROBOT_SPEC["manipulator"]["joints"]:
        missing.append("manipulator.joints")
    if missing:
        raise ValueError("Complete measured robot metadata before submission: " + ", ".join(missing))
    (ROOT / "bundle" / "robot_spec.yaml").write_text(yaml.safe_dump(ROBOT_SPEC, sort_keys=False))
    print("Robot spec valid")
    """),
    md("mission-header", "## 6 — Build the approved mission and exact SHA"),
    code("mission", """
    ACTION = "capture_panel_image"
    PARAMETERS = {
      "target_pose": {"frame_id": "map", "x": 4.2, "y": 1.8, "qz": 0.0, "qw": 1.0},
      "inspection": {"camera_topic": "/camera/color/image_raw", "model": "models/scan/best.pt", "confidence": 0.55},
    }
    # This object must exactly match the payload submitted to workflow/approval-service.
    # mission-service removes only approval_id and approved_payload_sha256 before hashing.
    AUTHORIZED_PAYLOAD = {
      "request_id": "colab-demo-001", "case_id": "demo-case-001",
      "kind": "panel_image", "requires_approval": True,
      "action": ACTION, "parameters": PARAMETERS,
    }
    canonical = json.dumps(AUTHORIZED_PAYLOAD, sort_keys=True, separators=(",", ":")).encode()
    mission = {**AUTHORIZED_PAYLOAD, "approved_payload_sha256": hashlib.sha256(canonical).hexdigest()}
    (ROOT / "bundle" / "mission.json").write_text(json.dumps(mission, indent=2))
    print(json.dumps(mission, indent=2))
    """),
    md("package-header", "## 7 — Package assets and submit to AWS"),
    code("submit", """
    for source in (ROOT / "input").iterdir():
        if source.suffix.lower() in {".urdf", ".xacro", ".srdf", ".yaml", ".yml", ".usd", ".usda", ".usdc", ".gltf", ".glb"}:
            shutil.copy2(source, ROOT / "bundle" / source.name)
    for source in (ROOT / "converted").iterdir():
        shutil.copy2(source, ROOT / "bundle" / source.name)
    archive = shutil.make_archive(str(ROOT / "pleuth_job"), "zip", ROOT / "bundle")
    headers = {"Authorization": f"Bearer {ISAAC_API_TOKEN}"}
    with open(archive, "rb") as handle:
        response = requests.post(f"{ISAAC_WORKER_URL}/v1/jobs", headers=headers, files={"bundle": handle}, timeout=120)
    response.raise_for_status()
    job = response.json()
    JOB_ID = job["job_id"]
    print(job)
    """),
    md("wait-header", "## 8 — Wait for qualification gates and download evidence"),
    code("wait", """
    deadline = time.time() + 3600
    while time.time() < deadline:
        status = requests.get(f"{ISAAC_WORKER_URL}/v1/jobs/{JOB_ID}", headers=headers, timeout=30).json()
        print(status.get("state"), status.get("phase"), status.get("progress"))
        if status.get("state") in {"succeeded", "failed"}:
            break
        time.sleep(10)
    if status.get("state") != "succeeded":
        raise RuntimeError(json.dumps(status, indent=2))
    artifact = requests.get(f"{ISAAC_WORKER_URL}/v1/jobs/{JOB_ID}/artifacts", headers=headers, timeout=120)
    artifact.raise_for_status()
    output = ROOT / "output" / f"{JOB_ID}.zip"
    output.write_bytes(artifact.content)
    print("Evidence bundle:", output)
    from google.colab import files
    files.download(str(output))
    """),
]

notebook = {
    "cells": cells,
    "metadata": {"colab": {"name": OUT.name, "provenance": []}, "kernelspec": {"display_name": "Python 3", "name": "python3"}, "language_info": {"name": "python", "version": "3"}},
    "nbformat": 4,
    "nbformat_minor": 5,
}
OUT.write_text(json.dumps(notebook, indent=2))
print(OUT)

