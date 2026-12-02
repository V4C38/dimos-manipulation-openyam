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
For a new calibrated run with an idle launcher, use
`node tools/run-physical-bench.mjs "$CONFIG"` to supervise the launcher,
passive evidence capture, the WebXR batch, and supported shutdown.

Use the bench profile at 75% arm speed.
Use the actual WebXR flow to detect, drag the box 10 cm, and Place.
Set each attempt's `scan_label` to the requested object's literal label and
keep `target` as its matching regex. The runner uses that label for initial
acquisition and resting placement verification.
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
checked upward move of up to 8 cm, capped by the configured lift distance,
then make a checked horizontal move of up to 8 cm away from the
camera-to-object sightline, without moving toward the camera. If that path
cannot be planned, try 5 cm; continue scanning from the attained pose if
neither plan moves. Capture fresh synchronized
RGB-D, run object detection, and plan a new grasp. If the jaws close fully
after the lift, rescan from the attained clearance. Move up only if more
clearance is needed. Reacquire a unique fresh detection regardless of how
far the dropped object rolled. Keep the original placement destination and
apply the normal workspace and collision checks from the new source. If
pregrasp planning exhausts its candidates from that clearance without
moving, try one checked 5 cm sightline-clearing move at the attained height and scan
again within the remaining grasp attempt. The
pickup workflow allows an initial grasp and two grasp retries per Place request.
Pregrasp planning has its own two retries before each grasp attempt. If the first
scan misses, make a short checked retraction at the attained height and rescan.
Detection, staging, pregrasp, grasp, loaded lift, preplace, placement approach,
release, and resting-position verification each allow up to two retries.
A recoverable loaded-lift arrival miss retries the same lift target from the
fresh attained pose while the grip remains established. Continue at
the failed substep from fresh feedback and keep the original destination.
After a substep exhausts its recoverable retries,
record one failure and begin recovery. When a run finishes or is stopped, immediately command WebXR **Reset**.
Reset opens the gripper in place, verifies open jaws, and requests the native
collision-checked return. An explicit Reset supersedes set-down planning.
Wait for fresh settled home feedback before advancing or shutting down.
Keep recovery controls available across disconnects and use **Resume** when
permitted if a protective stop blocks the pending Reset. An ordinary confirmed
Stop does not require Resume. WebXR Reset is the
only arm reset command. Recovery is
remote. No on-site operator is available. Keep the blueprint and WebXR
recovery controls available until Reset completes.
Start recovery immediately after an interruption away from Reset. A stationary powered hold lasting one minute or
more requires explicit operator approval.
Save per-iteration evidence and verify torque off after supported shutdown.
