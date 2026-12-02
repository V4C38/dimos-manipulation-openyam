# Arm safety

Inspect the workspace before motion. If clearance is uncertain, use a fresh
camera-only image. Preserve collision checks and act on fresh joint, jaw,
and camera feedback. Honor the emergency stop and controller protection.

## Supported shutdown

The reset position is the bench's supported position. For routine shutdown,
send WebXR **Reset**, wait for completion, and stop the blueprint through
the launcher. **WebXR Reset is the only arm reset command.** Start recovery
immediately if a failed or interrupted run leaves the arm away from Reset.

An explicit WebXR **Reset** interrupts active work, opens the gripper in
place, verifies open jaws, and requests the native collision-checked
return. It may drop the held object. Keep the area beneath the gripper clear.
Workbench coverage and set-down planning do not gate commanded Reset.
Emergency stops, motor protection, and native motion checks remain authoritative.

Automatic return uses a checked set-down before opening. The controller starts
recovery after a failed or interrupted task that moved the arm and left it away
from supported Reset. Ready and verified-pickup holds use the 30-second timer.
The last-client disconnect also starts that timer after native stop confirmation,
including after manual motion. If automatic recovery cannot find support,
keep the recovery controls available and report the failure. WebXR Reset
supersedes automatic recovery.
Reset stays powered after automatic return.
Manual motion accepted before expiry clears the idle deadline. Stop and
controller protection take precedence over a pending return.

If the arm is already at Reset, confirm it from fresh feedback and verify
the gripper is clear before routine shutdown. Use a fresh camera image if the
attained state needs inspection. Emergency stops and controller protection
take effect immediately. WebXR Reset remains available with a held or uncertain
payload and plans against the current collision scene.

An ordinary confirmed **Stop** cancels the current operation without latching
an emergency stop. A new command can be issued once cancellation completes;
an interrupted spatial task or Reset starts the 30-second idle Reset timer.
If a disconnect or protection has latched a stop, reconnect and use **Resume**
when the controller allows it, then continue the pending **Reset**. If recovery
is blocked, stop dispatching placements and report the fault immediately.
Keep recovery controls available. Off-reset torque shutdown is reserved for
an emergency.

If the native return route fails and the controller reports normal protection,
an operator can use **Stop**, wait for native stop confirmation, then make a
checked manual retreat before commanding **Reset** again.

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

On a thermal warning, command WebXR **Reset** if the controller permits
movement. On a
protection stop, halt new motion and follow the controller's permitted recovery. Use the supported
shutdown procedure if recovery is blocked. Resume only after the controller
reports normal protection and fresh feedback confirms the attained state.
The default controller policy derates after 0.5 seconds at 60 °C and
pauses after five seconds at 60 °C or immediately at 70 °C. Thermal recovery
requires temperatures below 55 °C and the controller's other recovery checks.
Use the active controller policy if limits differ.
