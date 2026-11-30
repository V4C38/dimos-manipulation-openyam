---
name: run-test-physical
description: Run a requested number of physical OpenYAM WebXR pick-and-place tests for a specified object.
---

Read [the physical test procedure](../../../docs/physical-tests.md) and
[arm safety](../../../docs/safety.md). Use the requested count and object label.
The request authorizes bench testing. Inspect a fresh camera-only image if
clearance is uncertain. Aim the camera at the work area. The full arm may be
outside the camera frame. For routine torque shutdown, return the arm to the
supported reset position.

Capture the preflight image and calibrate directly from the RealSense while
the arm is unpowered. Start the passive CAN observer before startup.
Always start and stop the AR intent agentic blueprint through the
[browser launcher](../../../README.md#setup). Live startup enables the arm.
Use the launcher-provided WebXR session. Direct terminal starts of DimOS
or WebXR are prohibited for physical runs.

Use the bench profile at 75% arm speed.
Use the actual WebXR flow to detect, drag the box 10 cm, and Place.
Use the documented batch runner when its inputs are available. Score measured
resting error at 25 mm horizontally.
Connect and localize one WebXR client for the powered batch. Keep that same
client connected across all requested iterations, retries, and resets.
Reconnect only if the connection is lost and recovery requires it.
Before the first attempt and after every attempt, check the hottest motor.
At 62 °C or above or on a controller thermal derate, return
to Reset if needed and confirm the arm is at Reset before cooling. Keep the
same session open until fresh readings are 55 °C or lower and controller
protection is normal.

If the gripper closes fully during pickup and reopens successfully, make a
short checked upward move to clear the camera view. Capture fresh synchronized
RGB-D, run object detection, and plan a new grasp. If the jaws close fully
after the lift, rescan from the attained clearance. Move up only if more
clearance is needed. Reacquire a unique fresh detection regardless of how
far the dropped object rolled. Keep the original placement destination and
apply the normal workspace and collision checks from the new source. The
pickup workflow allows two grasp attempts per Place request. The runner
retries recoverable failures up to twice per iteration. After exhausted retries,
record one failure, use WebXR **Reset**, wait for completion and fresh home
feedback, then advance. If interrupting a run triggers a controlled
disconnect stop, reconnect and use **Resume** when the controller allows it,
then select **Reset**. WebXR Reset is the only arm reset command. Recovery is
remote. No on-site operator is available. Keep the blueprint and WebXR
recovery controls available until Reset completes.
Send WebXR Reset immediately after an interruption away from Reset. A stationary powered hold lasting one minute or
more requires explicit operator approval.
Save per-iteration evidence and verify torque off after supported shutdown.
