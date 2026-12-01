#!/usr/bin/env python3
"""Tessellate exchange CAD to static USD/GLB; articulation is added by Isaac's importer."""
import argparse
from pathlib import Path
import shutil


def convert_step(source: Path, output: Path) -> None:
    import cadquery as cq
    import numpy as np
    import trimesh
    from pxr import Gf, Usd, UsdGeom

    shape = cq.importers.importStep(str(source)).val()
    vertices, triangles = shape.tessellate(0.1, 0.1)
    vertices_mm = np.asarray([[v.x, v.y, v.z] for v in vertices], dtype=np.float32)
    faces = np.asarray(triangles, dtype=np.int32)
    if not len(vertices_mm) or not len(faces):
        raise RuntimeError(f"no triangles produced from {source}")

    stage = Usd.Stage.CreateNew(str(output / f"{source.stem}.usda"))
    root = UsdGeom.Xform.Define(stage, "/Asset")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    mesh = UsdGeom.Mesh.Define(stage, "/Asset/Mesh")
    mesh.CreatePointsAttr([Gf.Vec3f(*map(float, p)) for p in vertices_mm])
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr(faces.reshape(-1).tolist())
    mesh.CreateSubdivisionSchemeAttr("none")
    stage.GetRootLayer().Save()
    tri_mesh = trimesh.Trimesh(vertices=vertices_mm * 0.001, faces=faces, process=True)
    tri_mesh.export(output / f"{source.stem}.glb")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    refused = []
    for source in sorted(args.input.iterdir()):
        suffix = source.suffix.lower()
        if suffix in {".step", ".stp"}:
            convert_step(source, args.output)
            print(f"converted {source.name}")
        elif suffix in {".gltf", ".glb", ".usd", ".usda", ".usdc"}:
            shutil.copy2(source, args.output / source.name)
        elif suffix in {".sldprt", ".sldasm"}:
            refused.append(source.name)
    if refused:
        raise SystemExit("Export native SolidWorks files to per-link STEP first: " + ", ".join(refused))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

