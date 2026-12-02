# Mechanical Hardware, CAD & BOM

This directory is reserved for the mechanical design assets, URDF collision/visual meshes, and electrical/mechanical bills of materials for the BioRob 2026 surgical teleoperation platform.

## Directory Layout

| Subdirectory | Purpose | Expected Formats |
| :--- | :--- | :--- |
| [`cad/`](cad/) | Native and neutral 3D CAD assemblies (FR3 flange adapter, instrument shaft, differential wrist/grasper, trainer box & trocar) | `.step`, `.stp`, `.sldprt`, `.sldasm`, `.f3d` |
| [`meshes/`](meshes/) | Exported visual and collision meshes for ROS 2 URDF/Xacro integration | `.stl`, `.dae`, `.obj` |
| [`bom/`](bom/) | Bill of materials, fastener schedules, wiring harnesses, and assembly notes | `.csv`, `.xlsx`, `.pdf`, `.png` |

## Current Documented Mechanical Parameters

Until CAD files are added, physical dimensions used by the control stack and URDF xacros are documented in [`../docs/custom_end_effector_tool.md`](../docs/custom_end_effector_tool.md):

- **Flange Interface:** Direct mount to Franka FR3 `fr3_link8` (no Franka Hand installed).
- **Instrument Shaft:** `600 mm` flange-to-tool-tip length, `8 mm` outer diameter.
- **Trocar Registration Marker:** Circumferential alignment band located `545 mm` from `fr3_link8` (`55 mm` distal tip insertion at registration).
- **Distal Grasper:** Differential dual-STS3215 da Vinci-style jaw mechanism (`±80°` logical servo range, up to `160°` total jaw opening).

## Asset Management Note

Binary rules for CAD and mesh extensions are pre-configured in [`../.gitattributes`](../.gitattributes). Before committing large CAD/mesh files, enable Git LFS (`git lfs install`) and uncomment the `filter=lfs` rules in `.gitattributes`.
