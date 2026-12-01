# Pleuth PlantCrawler — ROS 2 + Isaac Sim runtime

This repository is the robot-side runtime missing from the existing Pleuth repositories. It connects:

- `pleuth-platform`: approved `ExecuteEvidenceMission` requests and exact-payload SHA-256;
- `scan`: YOLO weights for inspection/perception;
- ROS 2 Jazzy: robot description, TF, controllers and lifecycle;
- Nav2: tracked-base navigation;
- MoveIt 2: manipulator planning and execution;
- NVIDIA Isaac Sim on an AWS GPU host: physics, sensors, ROS 2 bridge and rendering.

Google Colab is the build/control plane. Isaac Sim itself runs on the AWS GPU host; Colab packages CAD/configuration, submits a job and downloads the render/evidence bundle.

## What is and is not generated

The code can tessellate STEP/STP and copy glTF/GLB into a USD asset bundle. That produces visual/collision geometry only. A safe articulated robot still requires an explicit `config/robot_spec.yaml` containing joint names, parent/child links, axes, limits, track geometry, sensor frames and end-effector frames. SolidWorks mates are useful source data, but they are not treated as trustworthy control limits.

## Required asset layout

```text
assets/
  cad/                         # STEP/STP, GLB/glTF, SLDPRT/SLDASM exports
  meshes/visual/
  meshes/collision/            # simplified convex/VHACD meshes
  robot/plant_crawler.urdf.xacro
  robot/plant_crawler.srdf
  usd/plant_crawler.usd        # articulation, drives and sensors
  usd/factory.usd
config/robot_spec.yaml         # copy from robot_spec.example.yaml and complete
```

## Validate and convert

```bash
python3 scripts/validate_robot_spec.py config/robot_spec.yaml
python3 scripts/convert_assets.py --input assets/cad --output assets/converted
```

For production conversion, use Isaac Sim's Asset Importer/URDF Importer on the AWS host after CAD tessellation. The conversion script intentionally refuses native `.sldprt`/`.sldasm`; export them from SolidWorks as STEP while preserving one file per moving link.

## Launch on the AWS Isaac host

```bash
cp .env.example .env
docker compose up --build isaac-sim
docker compose exec ros2 bash -lc 'source /opt/ros/jazzy/setup.bash && colcon build --symlink-install'
docker compose exec ros2 bash -lc 'source install/setup.bash && ros2 launch pleuth_crawler_bringup factory_sim.launch.py'
```

Set `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` and use host networking so the Isaac ROS 2 bridge and ROS containers share DDS discovery. `mission-service` validates the exact canonical approved payload before dispatch. The ROS action interface carries that validated hash as audit provenance; because it does not carry the complete original approval preimage, the robot-side server validates its format/presence, the high-level action allow-list and live safety state rather than pretending it can recompute the platform hash.

## Completion criteria

A run is successful only when the report proves all of the following: articulation loaded, controller interfaces active, TF complete, Nav2 goal succeeded, MoveIt trajectory succeeded (for manipulation missions), perception evidence was recorded, no protective/e-stop occurred, and rendered frames plus evidence hashes were written.

