#!/usr/bin/env python3
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET


VALID_NAME = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def issue(severity, code, message, **evidence):
    return {"severity": severity, "code": code, "message": message, "evidence": evidence}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    root = ET.parse(args.urdf).getroot()
    links = root.findall("link")
    joints = root.findall("joint")
    findings = []

    link_names = [x.get("name", "") for x in links]
    joint_names = [x.get("name", "") for x in joints]
    for kind, names in (("link", link_names), ("joint", joint_names)):
        duplicates = sorted(name for name, count in Counter(names).items() if count > 1)
        if duplicates:
            findings.append(issue("error", f"duplicate_{kind}_names", f"Duplicate {kind} names make the URDF ambiguous", names=duplicates))
        invalid = sorted(name for name in names if not VALID_NAME.fullmatch(name))
        if invalid:
            findings.append(issue("error", f"invalid_{kind}_names", f"{kind.title()} names are not ROS-safe identifiers", names=invalid))

    link_set = set(link_names)
    children = set()
    for joint in joints:
        name = joint.get("name", "")
        parent = joint.find("parent")
        child = joint.find("child")
        parent_name = parent.get("link", "") if parent is not None else ""
        child_name = child.get("link", "") if child is not None else ""
        children.add(child_name)
        if parent_name not in link_set or child_name not in link_set:
            findings.append(issue("error", "broken_joint_reference", f"Joint {name} references a missing link", parent=parent_name, child=child_name))
        joint_type = joint.get("type")
        limit = joint.find("limit")
        if joint_type in {"revolute", "prismatic"}:
            if limit is None:
                findings.append(issue("error", "missing_joint_limit", f"Joint {name} has no limit"))
            else:
                values = {key: float(limit.get(key, "0")) for key in ("lower", "upper", "effort", "velocity")}
                if values["upper"] <= values["lower"] or values["effort"] <= 0 or values["velocity"] <= 0:
                    findings.append(issue("error", "non_operational_joint_limit", f"Joint {name} cannot be controlled", **values))
        if joint_type == "continuous" and (limit is None or float(limit.get("effort", "0")) <= 0 or float(limit.get("velocity", "0")) <= 0):
            findings.append(issue("error", "non_operational_continuous_joint", f"Joint {name} lacks positive effort/velocity limits"))

    roots = sorted(link_set - children)
    if len(roots) != 1:
        findings.append(issue("error", "invalid_root_count", "URDF must have exactly one root link", roots=roots))

    fixed_named_motion = [j.get("name", "") for j in joints if j.get("type") == "fixed" and any(token in j.get("name", "").lower() for token in ("revolute", "actuator"))]
    if fixed_named_motion:
        findings.append(issue("error", "motion_exported_fixed", "Likely actuated joints were exported as fixed", joints=fixed_named_motion))

    if not root.findall("ros2_control"):
        findings.append(issue("error", "missing_ros2_control", "No ros2_control hardware and command/state interfaces are defined"))
    if not root.findall("transmission"):
        findings.append(issue("warning", "missing_transmissions", "No transmissions are defined"))
    if not any("wheel" in name.lower() for name in link_names):
        findings.append(issue("error", "missing_wheels", "No wheel/track links were found"))
    wheel_links = [name for name in link_names if "wheel" in name.lower()]
    if len(wheel_links) < 2:
        findings.append(issue("error", "unsplittable_mobile_base", "Nav2 differential drive needs independent left/right command joints", wheel_links=wheel_links))
    if not any(token in name.lower() for name in link_names for token in ("camera", "lidar", "laser", "imu")):
        findings.append(issue("error", "missing_sensor_frames", "No camera, lidar or IMU frames are defined"))

    mesh_refs = []
    for mesh in root.findall(".//mesh"):
        mesh_refs.append(mesh.get("filename", ""))
    if not mesh_refs:
        findings.append(issue("error", "missing_meshes", "No visual/collision meshes are referenced"))

    report = {
        "schema_version": 1,
        "source": str(args.urdf),
        "robot_name": root.get("name"),
        "summary": {
            "links": len(links), "joints": len(joints), "meshes": len(set(mesh_refs)),
            "errors": sum(x["severity"] == "error" for x in findings),
            "warnings": sum(x["severity"] == "warning" for x in findings),
            "ready_for_motion": not any(x["severity"] == "error" for x in findings),
        },
        "findings": findings,
    }
    payload = json.dumps(report, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(payload + "\n")
    print(payload)
    return 0 if report["summary"]["ready_for_motion"] else 2


if __name__ == "__main__":
    raise SystemExit(main())

