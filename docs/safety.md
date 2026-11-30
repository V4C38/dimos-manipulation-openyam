# Arm safety

Inspect the workspace before motion. If clearance is uncertain, use a fresh
camera-only image. Preserve collision checks and act on fresh joint, jaw,
and camera feedback. Honor the emergency stop and controller protection.

## Supported shutdown

The reset position is the bench's supported position. For routine shutdown,
send WebXR **Reset**, wait for completion, and stop the blueprint through
the launcher. **WebXR Reset is the only arm reset command.** Send it
immediately if a failed or interrupted run leaves the arm away from Reset.
If the arm has already returned to reset, confirm it from fresh feedback. Use a fresh
camera image if the attained position needs inspection. Emergency stops and
controller protection take effect immediately, including away from reset.
WebXR Reset remains available with a held or uncertain payload. Reset plans
against the current collision scene, including any attached payload model.

If a runner disconnect triggers a controlled stop, reconnect and use
**Resume** when the controller allows it, then send **Reset**. If recovery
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

On a thermal warning, send WebXR **Reset** if the controller permits it. On a
protection stop, halt new motion and follow the controller's permitted recovery. Use the supported
shutdown procedure if recovery is blocked. Resume only after the controller
reports normal protection and fresh feedback confirms the attained state.
The default controller policy derates after 0.5 seconds at 60 °C and
pauses after five seconds at 60 °C or immediately at 70 °C. Thermal recovery
requires temperatures below 55 °C and the controller's other recovery checks.
Use the active controller policy if limits differ.
