#!/usr/bin/env python3
import argparse
from pathlib import Path
import sys
import yaml


REQUIRED_NUMBERS = (
    ("base", "wheel_separation_m"),
    ("base", "wheel_radius_m"),
    ("base", "max_linear_velocity_mps"),
    ("base", "max_angular_velocity_rps"),
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("spec", type=Path)
    args = parser.parse_args()
    data = yaml.safe_load(args.spec.read_text())
    errors = []
    if data.get("schema_version") != 1:
        errors.append("schema_version must be 1")
    for section, key in REQUIRED_NUMBERS:
        value = data.get(section, {}).get(key)
        if not isinstance(value, (int, float)) or value <= 0:
            errors.append(f"{section}.{key} must be a positive number")
    joints = data.get("manipulator", {}).get("joints", [])
    if not joints:
        errors.append("manipulator.joints must list the ordered actuated joints")
    if len(joints) != len(set(joints)):
        errors.append("manipulator.joints contains duplicates")
    if errors:
        print("Robot specification is incomplete:", file=sys.stderr)
        for error in errors:
            print(f"- {error}", file=sys.stderr)
        return 2
    print(f"OK: {data['robot_name']} ({len(joints)} manipulator joints)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

