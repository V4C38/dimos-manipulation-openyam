# Main ARModule fixes

Use this tracker for shared changes developed or diagnosed in the OpenYAM integration. Verify each item against the main ARModule checkout before porting it. The local integration baseline is `0321406b`.

| Area | What to verify or port | Evidence in this integration |
| --- | --- | --- |
| Manipulation task leases | Use the latest renewed reservation when slow planning returns. Preserve cancellation, task identity, and the dispatch fence. | Native task regression tests and a physical WebXR lift. Before the fix the cold payload planner expired the original deadline despite live renewals. |
| Native endpoint completion | Prefer the native trajectory's final joint hold in task-bound execution. Bound the wait and allow an acknowledged near-pose stop when the remaining error is usable. | Ten of eleven recorded contacts ended in under 0.5 s after spline completion, with three joint-2 errors above the native arrival band. Vendor runtime tests reproduce early cancellation. |
| Planning worker startup | Send the worker the base AR manipulation config and explicit planner specification when its subprocess has no need for application-side config subclasses. Check serialization, model identity, and trajectory equivalence. | OpenYAM preview replay produced identical samples and fell from 6.10 s to 3.46 s. Main repo verification is pending. |
| Execute status and control | Keep Execute in Planning until dispatch and Executing between legs, even when presenting retained plans. Keep manual arm control and mini panels available in agent mode. | Live WebXR task trace and browser agent-mode regression. |
| Reset after grip loss | Surface the unresolved payload state instead of showing Idle. Clear the payload lock after verified empty-jaw feedback, while preserving the lock for ambiguous feedback or a genuinely held object. | Live native state showed Idle after Resume, while an uncertain apple attachment continued to reject Reset. |
| Jaw feedback freshness | Supply acquisition timestamps with jaw positions. Count advancing source samples for close, reopen, hold and lost-payload reconciliation. | An offline reproduction let one cached sample confirm a hold or clear a payload when polling supplied the timestamps. The local OpenYAM path now uses its connection acquisition stamp. |
| Emergency stop and thermal state | Keep the resume control available to explain the current state while allowing the controller to deny motion during true thermal protection. Treat a torque-enabled hold as an active load during hardware testing. | Joint 2 reached 65°C while holding after a thermal pause. The rest procedure belongs in the main repo hardware instructions if it maintains the same bench. |
| WebXR landing and menu | Verify the opt-in autoconnect toggle, its persisted setting and disconnect behavior, and the movement-speed slider layout. | Landing connection unit and browser coverage. |
| Launcher page lifecycle | Suspend the elapsed and connection clocks on pagehide and restore them from their existing time origins when the browser restores the page. | The full WebXR unit run exposed a timer callback against a retired launcher page. The local lifecycle regression exercises page-cache restoration. |
| Agent voice input | Verify that selecting the agent textbox starts capture after microphone permission is granted and that denial or capture failure is shown in the UI. | Browser permission coverage exists. Physical microphone capture still needs verification. |
| Shared spatial UI | Verify the Realsense d435i mini panel, selected and hovered depth, detect and clear, object action placement and animation, and restoring a moved draft from the original box. | Workbench camera and spatial placement browser coverage. |
| Spatial transport | Keep preview and execution identities bound to the correct bulk session, preserve replacement request ordering, and retain valid observations until updated or cleared. | Bulk transport and spatial intent regressions. |

The bench joint calibration, grasp ranking, and physical placement tolerances belong to the OpenYAM integration. The table records local evidence and leaves main-repo verification open.

Start comparisons in `dimos-ar/dimos/ar/manipulation/` and `dimos-ar/dimos/ar/replication/` for backend behavior, `clients/core/src/spatial/` for shared state, and `clients/webxr/src/` for browser controls. Keep protocol declarations and client regressions together when porting wire changes.

### CAN setup and spatial stop

- Launcher CAN setup is locally mirrored in the main ARModule checkout. The CAN action stays available with an installed interpreter when unrelated readiness checks fail. A missing adapter keeps the action visible and clicking it rechecks SocketCAN before requesting setup. Both launcher static suites passed.
- ARModule routes admitted arm cancellation through spatial retirement and dispatches emergency stop ahead of spatial retirement RPC. Core discards preview data for terminal tasks so cancelled trajectories cannot keep box editing locked. These spatial changes are in the integration checkout.
