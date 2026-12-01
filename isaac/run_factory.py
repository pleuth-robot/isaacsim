#!/usr/bin/env python3
"""Open the factory and crawler USD stages and expose their ROS 2 graphs."""
import json
import os
from pathlib import Path

from isaacsim import SimulationApp


HEADLESS = os.environ.get("HEADLESS", "true").lower() == "true"
app = SimulationApp({"headless": HEADLESS, "renderer": "RaytracedLighting"})

from omni.isaac.core import SimulationContext
from omni.isaac.core.utils.extensions import enable_extension
from omni.isaac.core.utils.stage import add_reference_to_stage, create_new_stage
from pxr import UsdGeom, UsdPhysics


def require_asset(name: str) -> Path:
    path = Path(os.environ[name])
    if not path.is_file():
        raise FileNotFoundError(f"{name} does not exist: {path}")
    return path


def main() -> None:
    enable_extension("isaacsim.ros2.bridge")
    create_new_stage()
    factory = require_asset("FACTORY_USD")
    robot = require_asset("ROBOT_USD")
    add_reference_to_stage(str(factory), "/World/Factory")
    add_reference_to_stage(str(robot), "/World/PlantCrawler")
    stage = app.context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    prim = stage.GetPrimAtPath("/World/PlantCrawler")
    if not prim.IsValid():
        raise RuntimeError("crawler reference did not create /World/PlantCrawler")
    if not prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise RuntimeError("crawler USD lacks an ArticulationRootAPI")

    sim = SimulationContext(physics_dt=1.0 / 120.0, rendering_dt=1.0 / 30.0)
    sim.initialize_physics()
    sim.play()
    output = Path("/workspace/output")
    output.mkdir(parents=True, exist_ok=True)
    (output / "isaac-ready").write_text("ready\n")
    (output / "stage-report.json").write_text(json.dumps({
        "factory_usd": str(factory), "robot_usd": str(robot),
        "robot_prim": "/World/PlantCrawler", "articulation": True,
    }, indent=2))
    try:
        while app.is_running():
            sim.step(render=not HEADLESS)
    finally:
        sim.stop()
        app.close()


if __name__ == "__main__":
    main()

