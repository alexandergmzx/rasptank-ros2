# rasptank_description/meshes — provenance and policy

Source: the OWNER'S OWN CAD ("ENR Crawler MK1", SolidWorks, Nov 2023),
exported per-part binary STL in millimetres, all parts sharing ONE assembly
coordinate frame ("Assem1_X1": X longitudinal, Y vertical/up, Z lateral).
The 38 MB source snapshot stays in `mechanical_structure/` (gitignored);
only the exterior include-list below is committed. No vendor content — the
license question that blocks Yahboom/Adeept meshes (R-05) does not apply.

**These meshes are VISUAL ONLY and carry NO evidence tag.** The model is a
look-alike of the RaspTank's lower chassis, not the robot; it makes no
dimensional claim. Every number with a claim lives on the collision and
occluder primitives in the urdf. The meshes are fit-scaled per axis onto the
[measured] chassis envelope and must never cross the lidar scan plane —
gate G10 (mesh-intrusion, primitives-vs-mesh occlusion diff) enforces that.

| file | source part | placement |
|---|---|---|
| body.stl | Body-1 | red centre body |
| side_shield_l/r.stl | Side_shields-1/-3 | outer white plates (CAD low-Z → +y/left after the Rx(+90°) mirror) |
| track_l/r.stl | Tracks_aproxx.-1/-2 | simplified track loops |

Excluded: interior/invisible parts (batteries, breadboard(+tray), uno,
Runcam, motors, belts, wheels, pins, headlights). Union bbox of the
include-list: 212.5 × 80.0 × 197.8 mm (X×Y×Z).

Decimation policy: nothing here exceeds 8.3 k tris, so no decimation yet.
Any future part over 20 k tris — or this directory exceeding 5 MB — gets
decimated before commit, with the tool and ratio recorded in the fleet
research log.

Placement constants (scale + shared visual origin) live in
`urdf/properties.xacro`, tagged [derived: CAD union bbox → measured
envelope]. Regenerate them with the bbox scan if the include-list changes.
