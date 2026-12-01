# Robot assets

`source/` contains the supplied SolidWorks-to-URDF export and is not automatically treated as executable control configuration.

The qualification report is generated with:

```bash
python3 scripts/audit_urdf.py \
  "assets/source/URDF Files/Fuyu Robot (Main Assembly)/urdf/Fuyu Robot (Main Assembly).urdf" \
  --output output/fuyu_robot_urdf_audit.json
```

The original export can be imported into Isaac Sim as a fixed visual assembly for layout checks. Motion remains disabled until the errors in the report are resolved from authoritative mechanical/control data.

