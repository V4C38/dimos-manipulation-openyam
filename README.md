# OpenYAM agentic manipulation

External dimOS package for fixed-camera RGB-D perception, checked GraspGenX pick/place,
and exact-pose AR manipulation. Personal calibration and authored collision assets live
in `workspace-config/`. The updatable AR fork lives in `vendor/dimos-ar/`.

## Blueprints

| Name | Function |
| --- | --- |
| `openyam-coordinator-agentic.openyam-planner-coordinator-agent` | Native OpenYAM checked planner and agent |
| `openyam-coordinator-agentic.openyam-grasp-graspgenx-agent` | Fixed camera, GraspGenX pick/place and agent |
| `openyam-coordinator-agentic.openyam-ar-grasp-agent` | Task-bound AR manipulation and exact-pose placement |

Hardware starts only on explicit request. The existing `$run-grasp-blueprint` skill
starts the non-AR grasp blueprint on the Ubuntu bench. Do not run hardware-backed
blueprints as a development check.

## Development and ownership

Use the isolated Python 3.12 integration environment and Node 22 for the AR fork.
See [integration setup and upstream updates](integration/README.md) for reproducible
installation, LFS hydration, launcher commands and validation gates.
Use `uv` for Python dependency tooling. The adjacent `../dimos` installation and the
original `../spectacles-dimensional-os` checkout are read-only dependencies. Both the
Mac development checkout and Ubuntu deployment checkout are authorized; changes
belong in this package. Preserve the separately locked Ubuntu GPU environment for
GraspGenX; Mac development must not substitute CPU inference.

`OPENYAM_WORKSPACE_CONFIG` selects the measured bench profile. The planning model,
hardware model and gravity model have separate roles. The calibrated 120 mm TCP
and authored finger collision sweeps must remain intact. Camera calibration is an
explicit operation, never a startup side effect.

## AR behavior

A normal clone release stages an exact full-pose target. Place submits the staged
revision once. Robot motion requires retained checked native plans, automatic
presentation of each final trajectory, and native execution feedback. Task ownership
and held-object context persist between motion legs. Reconnection does not submit
or retry a placement. AR point clouds are reduced presentation data, separate from
the geometry used to select grasps.

The implementation and tests do not establish physical picking reliability.
Attended Ubuntu validation of registration, RGB-D geometry, unloaded TCP arrival,
and contact behavior remains separate. Historical measurements in bench notes are
not current hardware observations.
