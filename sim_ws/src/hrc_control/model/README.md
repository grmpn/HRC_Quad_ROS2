# MuJoCo model provenance

`quadruped.xml`, `scene.xml`, `convert.py` and the chassis OBJ were brought into
this standalone workspace from `HRC_Quad_RL/experiments/mujoco-gait` on 2026-11-29.
The source derives from the corrected `body_full_assembly` URDF and the existing
passive knee spring experiment. No sibling repository is needed at runtime.

The serialized baseline has 4.045104 kg total mass, four hips, four passive
knees, four spatial springs (4893.04 N/m, damping 0.05 N·s/m, rest band
[0, 0.0687909] m), and a provisional sliding friction coefficient 0.9. These
values have not been measured on the assembled hardware. The baseline mirrors
leg-3 geometry on leg 4, following the existing export; visual geometry is not
a new hardware calibration. All eight mechanical limits and axes match the URDF.

`sim.py` resolves meshes through installed ROS package shares, removes only the
free joint for fixed-base tests, selects a 2 ms step, and replaces the baseline
position servos with four torque motors. Joint-space PD and the configured torque
cap are evaluated every step; knees remain unactuated. The original 0.5 ms model
step is retained in the source XML for provenance. The passive viewer follows the
[MuJoCo Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html#passive-viewer).

URDF repairs belong in `body_full_assembly/tools/fix_export.py`. To regenerate
the baseline model after a deliberate URDF update, from the repository root:

```bash
.venv/bin/python sim_ws/src/hrc_control/model/convert.py
```

The converter writes the chassis OBJ to bypass MuJoCo's binary-STL face limit.
`scene.xml` holds the light and floor. Regeneration must be followed by checking
joint bounds, axes, masses, inertias, springs and contact behavior.
