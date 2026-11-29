# Fixes applied to the SolidWorks export (body_full_assembly)

Regenerate the cleaned URDF after any re-export:

    python3 tools/fix_export.py urdf/original/export.urdf urdf/body_full_assembly.urdf \
        body_full_assembly --global-meshes --body-leg-fixes --mesh-dir=meshes --foot-collisions

1. Spaces removed from link, joint and mesh names; package:// paths use `body_full_assembly`.
2. Joint position limits are set by `JOINT_LIMITS_DEG` in each package's `tools/fix_export.py`:
   hips -90 to +60 deg, except `Leg_2_Hip` uses -60 to +90 deg;
   knees 0 to +45 deg, except `Leg_3_Knee` and `Leg_4_Knee` use -45 to 0 deg.
   The per-leg sign reversals account for the exported joint axis directions.
   The standalone leg uses -90 to +60 deg for `Quad_Joint` (hip) and 0 to +45 deg for `Knee_Joint`.
   The zero-limit exports receive default effort/velocity values of 10 N*m and 5 rad/s;
   replace those with the motor specifications.
3. STLs were exported in the assembly (world) frame: each visual/collision origin is the inverse of the link's rest pose.
4. Legs 1 and 2: link frames were at the KNEE. Hip joints moved up 0.125 m to z=0.39464 (same as legs 3 and 4);
   knee joints now at (0, -0.125, 0) in the quad frame; quad COM shifted to match.
5. Leg 4: the export held a duplicate of leg 2 (mesh and inertia). Leg 4 is now a copy of leg 3 (same meshes
   `Leg_3_*.STL`, same inertials), mounted at leg 4's hip. The Leg_4_*.STL files are unused.
6. base_link collision is a box instead of the 12 MB STL.
7. Each shin has a 20 mm-radius foot sphere, with matching visual and collision geometry,
   copied from `leg_assembly/mujoco/leg.xml`. Centers in the shin frame are
   `(0.05, -0.11660254, 0.004)` m for legs 1/2 and `(-0.05, -0.11660254, 0.004)` m
   for the mirrored legs 3/4. Existing mesh collisions are retained.

Regenerate the standalone leg from its package directory with the same ball:

    python3 tools/fix_export.py urdf/original/export.urdf urdf/leg_assembly.urdf \
        leg_assembly --parent-frame-meshes=Shin_Link --mesh-dir=meshes --foot-collisions

Its shin mesh uses a different frame, so the ball center is transformed from the
MuJoCo mesh coordinates into the URDF link frame (approximately
`(-0.05, -0.11660254, 0.0105)` m). Enable RobotModel's `Collision Enabled` in RViz
to inspect collisions; the matching dark sphere is also visible in the normal view.

ASSUMPTIONS to confirm against the CAD: hips at z=0.39464 on all legs; leg 4 = leg 3 moved +0.30 m in x;
joint axis directions as exported (check the sliders).
