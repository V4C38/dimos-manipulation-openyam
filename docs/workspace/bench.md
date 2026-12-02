# OpenYAM bench setup

Select `docs/workspace/openyam_bench.json` through `OPENYAM_WORKSPACE_CONFIG`.
The profile holds camera and tag poses, joint offsets and home, workspace
geometry, and grasp settings. Run the [camera calibration check](../physical-tests.md)
before a physical batch. Use a run-local profile and resolve asset paths
relative to this directory when copying it.

- The AprilTag is 36h11 ID 0 with a 56 mm black square. Its center is 60 mm
  right of the arm axis. The bench surface is at Z = −20 mm in the arm frame.
- Keep `yam_collision.urdf`, its checksum manifest and `collision-meshes/`
  together. The planning and gravity models have separate roles.
- The calibrated TCP sits 120 mm from the gripper body. The manufacturer
  contact band and authored finger sweeps preserve the actual pad and
  clearance geometry.
- The physical procedure uses fresh measured feedback at every reset. See
  [arm safety](../safety.md) for support, torque shutdown, and thermal limits.
- The side Ready preset was selected offline using the 2026-12-02 batch
  `run-id-20261202T122906Z-retry-clearance-ten`. Its modeled arm is outside
  the camera-to-workspace view cone; this approximates the operator view from
  behind the camera. Checked return routes passed for recorded placements
  01, 02, and 08, and pickup routes passed for 35 Reset-reachable synthetic
  grid targets. Complete reconstructed placements 02 and 08 passed; the
  reconstructed grasp for 01 failed IK from both Reset and Ready. Placement
  04's oversized axis-aligned reconstructed object proxy put the recorded
  retreat in collision, so it could not validate the candidate. These are
  offline results, not physical validation or a guarantee of operator view.
- Ready uses the 30-second idle Reset; final shutdown always uses verified Reset.
  Camera visibility, motor temperatures, and timing require physical validation.
