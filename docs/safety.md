# Arm safety

Inspect the workspace before motion. If clearance is uncertain, use a fresh
camera-only image. Preserve collision checks and act on fresh joint, jaw,
and camera feedback. Honor the emergency stop and controller protection.

## Supported shutdown

The reset position is the bench's supported position. For routine shutdown,
send WebXR **Reset**, wait for completion, and stop the blueprint through
the launcher. **WebXR Reset is the only arm reset command.** Start recovery
immediately if a failed or interrupted run leaves the arm away from Reset.

Before beginning the routine return to Reset, the WebXR Reset handler uses
fresh jaw and scene feedback. If the gripper holds an object, the handler
moves it to the nearest reachable, collision-checked workbench location that
can support it. It opens at support and verifies release and gripper opening
before starting the return. When the gripper is empty, Reset confirms the
jaws are open before starting the return. If a supported set-down cannot be executed,
report blocked recovery immediately and keep the recovery controls available.
The routine sequence must not carry an object to Reset, open over an unsupported
location, or shut off torque as a way to release an object.

The backend uses that same checked recovery when the 30-second Ready or
verified-pickup hold expires. Reset stays powered after automatic return.
Manual motion accepted before expiry clears the idle deadline. Stop and
controller protection take precedence over a pending return.

If the arm is already at Reset, confirm it from fresh feedback and verify
the gripper is clear before routine shutdown. Use a fresh camera image if the
attained state needs inspection. Emergency stops and controller protection
take effect immediately. WebXR Reset remains available with a held or uncertain
payload and plans against the current collision scene.

If a runner disconnect triggers a controlled stop, reconnect and use
**Resume** when the controller allows it, then continue the supported release
and **Reset** sequence. If recovery
is blocked, stop dispatching placements and report the fault immediately.
Keep recovery controls available. Off-reset torque shutdown is reserved for
an emergency.

Recovery is remote. No on-site operator is available. Prioritize WebXR
recovery over diagnosis and bookkeeping while the arm is under load. If
WebXR Reset is rejected, record the rejection and retry as soon as the
controller permits it.

After shutdown, verify torque off and record the reset outcome and motor-disable
evidence in the run summary.

A failed or interrupted runner must leave the recovery controls and observer
available. A wrapper must not tie torque shutdown directly to runner exit,
including through an unconditional shell exit trap.

## Thermal protection

Monitor the controller's protection state and motor temperatures throughout
powered testing, including stationary holds. A hold can continue heating
the motors. Plan and start recovery promptly after an interruption. A
stationary powered hold lasting one minute or more requires explicit
operator approval. The between-iteration cooldown uses the supported reset
position. Honor controller protection before routine torque shutdown.

The batch runner reports an off-home stationary hold at 30 seconds. Start
WebXR recovery immediately after an off-Reset interruption and treat that
warning as an escalation signal. If a controller fault
prevents movement, report the actual arm position, power state, and fault.

On a thermal warning, begin the supported release and WebXR **Reset** sequence
if the controller permits movement. On a
protection stop, halt new motion and follow the controller's permitted recovery. Use the supported
shutdown procedure if recovery is blocked. Resume only after the controller
reports normal protection and fresh feedback confirms the attained state.
The default controller policy derates after 0.5 seconds at 60 °C and
pauses after five seconds at 60 °C or immediately at 70 °C. Thermal recovery
requires temperatures below 55 °C and the controller's other recovery checks.
Use the active controller policy if limits differ.
