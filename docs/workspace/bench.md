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
