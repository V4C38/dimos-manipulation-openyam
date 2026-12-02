# Main ARModule fixes

Use this tracker for shared changes developed or diagnosed in the OpenYAM integration. Verify each item against the main ARModule checkout before porting it. The local integration baseline is `0321406b`.

| Area | What to verify or port | Evidence in this integration |
| --- | --- | --- |
| Manipulation task leases | Use the latest renewed reservation when slow planning returns. Preserve cancellation, task identity, and the dispatch fence. | Native task regression tests and a physical WebXR lift. Before the fix the cold payload planner expired the original deadline despite live renewals. |
| Priority native recovery | Verify the opt-in Reset admission, final native dispatch fence, and reconnectable recovery receipt in the matching WebXR/Core protocol. Keep the hardware-specific support and retreat geometry in OpenYAM. | Native and Core regressions cover interruption, explicit Resume, lost clients, and preserved release contact. The 20 cm recording motivated the port. Main-repo validation is pending. |
| Commanded Reset admission | Route an explicit Reset through the open-first recovery hook and retry a blocked operation on a new Reset command. Use the same operation ID. The workbench runner should reconnect using current recovery state. | Native and workflow regressions cover open-first admission, repeated Reset with unchanged evidence, and explicit Resume after a stop. Physical verification is pending. |
| Recovery ownership | Isolate commanded recovery from the application worker so a stale worker cannot delay it after native motion has stopped. Make a failed automatic cooling return visible and retryable when relevant feedback changes. | The gate audit identified the shared workflow context and the automatic return failure latch as remaining risks. |
| Observed pickup collision scope | Support trusted task planning against a selected observed obstacle with exact finger links, retaining the current native scene for dispatch. | OpenYAM's 10 cm source-proxy replay rejects the strict finger-envelope overlap and passes 10/10 with instance-scoped pickup contact. Main ARModule validation is pending. |
| Checked withdrawal reuse | Retain a checked release withdrawal only for the same target, contact permit, scoped scene, and measured start. A no-effect start rejection preserves the live permit for one fresh plan. | Native planner and withdrawal admission tests cover matching evidence, stale scene and start, generation retirement, and no-effect retry. Main ARModule validation is pending. |
| Checked Ready return | Allow task-bound joint planning to consume the pre-release return trajectory for the same task, target, speed, unloaded scene, and measured start. A no-effect start rejection permits one fresh Ready plan. | Release preparation and native retained-plan tests exercise the evidence and admission checks. Main ARModule validation is pending. |
| Shared Reset target | Pass the native limit-clamped zero target and actual return speed to supported-release preparation so it checks the requested WebXR Reset route. | Supported-release tests exercise distinct Ready and native Reset targets and speeds. Main ARModule validation is pending. |
| Feedback freshness under controller fault | Keep cached joint values visible without publishing them as fresh or accepting them for motion while controller protection reports a non-resumable fault. Preserve the Reset receipt and protection reason. | Live SocketCAN counters stayed fixed while the coordinator repeatedly published the same positions with new aggregate timestamps. Runtime regression verifies unavailable measurement timestamps and rejects fresh-feedback admission. Main ARModule validation is pending. |
| Application preparation before routine Reset | Run application-specific supported-release preparation before native Reset, then recheck the release precondition at motion admission. Keep emergency stop independent. | OpenYAM reproduced a loaded-lift failure that returned with a partly closed gripper. The OpenYAM set-down and bench geometry stay in the integration. |
| Native endpoint completion | Prefer the native trajectory's final joint hold in task-bound execution. Bound the wait and allow an acknowledged near-pose stop when the remaining error is usable. | Ten of eleven recorded contacts ended in under 0.5 s after spline completion, with three joint-2 errors above the native arrival band. Vendor runtime tests reproduce early cancellation. |
| Task endpoint handoff | Reuse a 200 ms contiguous stationary encoder window for task-bound motion. Check the full joint position span and accept it for both active final hold and acknowledged native completion. | Offline runtime regressions cover both paths and reject gradual drift. The five-placement recording spent a median 4.10 s across endpoint handoffs per cycle before the change. |
| Planning worker startup | Send the worker the base AR manipulation config and explicit planner specification when its subprocess has no need for application-side config subclasses. Check serialization, model identity, and trajectory equivalence. | OpenYAM preview replay produced identical samples and fell from 6.10 s to 3.46 s. Main repo verification is pending. |
| Execute status and control | Keep Execute in Planning until dispatch and Executing between legs, even when presenting retained plans. Keep manual arm control and mini panels available in agent mode. | Live WebXR task trace and browser agent-mode regression. |
| Reset after grip loss | Keep WebXR Reset available with a held or uncertain payload. Include attached geometry in the Reset plan and track unconfirmed motion separately from grip confidence. | Live native state showed Idle after Resume, while an uncertain apple attachment continued to reject Reset. |
| Payload reconciliation after Reset | Allow a normal workbench scan to clear an interrupted attachment when fresh observations confirm the object on its support, separate from its modeled held position, and native jaw and joint feedback confirm the arm is stationary at Reset. | The field batch showed a resting apple and a stale uncertain attachment after WebXR Reset. Runtime and intent regressions cover accepted and rejected observations. |
| Jaw feedback freshness | Supply acquisition timestamps with jaw positions. Count advancing source samples for close, reopen, hold and lost-payload reconciliation. | An offline reproduction let one cached sample confirm a hold or clear a payload when polling supplied the timestamps. The local OpenYAM path now uses its connection acquisition stamp. |
| Emergency stop and thermal state | Keep the resume control available to explain the current state while allowing the controller to deny motion during true thermal protection. Treat a torque-enabled hold as an active load during hardware testing. | Joint 2 reached 65°C while holding after a thermal pause. The rest procedure belongs in the main repo hardware instructions if it maintains the same bench. |
| WebXR landing and menu | Verify the opt-in autoconnect toggle, its persisted setting and disconnect behavior, and the movement-speed slider layout. | Landing connection unit and browser coverage. |
| Launcher page lifecycle | Suspend the elapsed and connection clocks on pagehide and restore them from their existing time origins when the browser restores the page. | The full WebXR unit run exposed a timer callback against a retired launcher page. The local lifecycle regression exercises page-cache restoration. |
| Launcher WebXR startup | Prepare the WebXR production assets while the paired blueprint starts. Start serving only when the matching backend is ready, and cancel preparation when that backend stops or fails. | In the serial flow the WebXR client connected 16.4 seconds after a running OpenYAM blueprint. Launcher tests cover concurrent build, readiness, and cancellation. |
| Agent voice input | Verify that selecting the agent textbox starts capture after microphone permission is granted and that denial or capture failure is shown in the UI. | Browser permission coverage exists. Physical microphone capture still needs verification. |
| Shared spatial UI | Verify the Realsense d435i mini panel, selected and hovered depth, detect and clear, object action placement and animation, and restoring a moved draft from the original box. | Workbench camera and spatial placement browser coverage. |
| Workbench camera marker | Anchor the WebXR marker and frustum to the same RGB optical pose. Prefer the current live-depth pose over scan metadata. Keep the debug axes at the camera link and render depth points in robot coordinates. | The recorded bench calibration reconstructs the fiducial center to within 0.4 mm in arm coordinates. Renderer regression covers a live optical pose that differs from the scan pose. Headset verification is pending. |
| Spatial editing and Place lifecycle | Give box editing an independent lease. Keep the submitted target visible until terminal Place, even as the source leaves the scene. Publish updated arm admission state before terminal progress. | Backend authority and gateway regressions, Core drag tests, and WebXR placement browser coverage. |
| Place preview and native motion | Admit the checked native trajectory before publishing its visual preview. Give spatial execution exclusive hologram ownership across selection states. Run at 1.25× the planned motion and hold each endpoint until measured arrival. | Task dispatch ordering and WebXR preview lifecycle regressions. |
| Placement completion | Use the localization wizard's animated success glyph for the user and arm task notes. Keep terminal task outcomes separate from robot activity. | WebXR notification and arm presentation regression. |
| Spatial Stop and Reset | Confirm native cancellation before retiring the spatial workflow. Make Reset available once the controller reports the stop resumable and send it after confirmed Resume. | Native cancellation and Core recovery sequencing regressions. |
| Detection Clear | Publish only observed detections in the visible catalog. Keep held-object presentation and internal pickup retry geometry on their existing paths. | Catalog replay and Clear regressions include a retained apple snapshot. |
| Placement geometry preparation | Run optional observation preparation for any registered instance. Grasp geometry determines how the application uses the cache. | The bridge regression now uses a cup with no label override and verifies preparation, Reset cancellation, and immediate Place. |
| Focused workbench scan | Accept an optional literal label in a WebXR scan and preserve the original scan request correlation and clear fence. | Protocol, Core dispatch, and concurrent clear coverage. The per-label confidence and shape check belong to OpenYAM. |
| Workbench scan receipt | Include the observed instance revisions with the scan count so clients can match the response to the separately delivered scene. | Physical batches encountered stale source revisions after release. The runner regression rejects an intervening scene and accepts the matching observation. |
| Apple box height | Extend the displayed lower face when the measured apple surface supports a fit to the bench. Keep the placement center and collision proxy anchored to measured geometry. | Five RGB-D replays recover 12.8–23.2 mm of clipped height. Native RoboPlan reproduced bench contact with a full-height collision box. |
| Spatial transport | Keep preview and execution identities bound to the correct bulk session, preserve replacement request ordering, and retain valid observations until updated or cleared. | Bulk transport and spatial intent regressions. |

The bench joint calibration, grasp ranking, and physical placement tolerances belong to the OpenYAM integration. The table records local evidence and leaves main-repo verification open.

Start comparisons in `dimos-ar/dimos/ar/manipulation/` and `dimos-ar/dimos/ar/replication/` for backend behavior, `clients/core/src/spatial/` for shared state, and `clients/webxr/src/` for browser controls. Keep protocol declarations and client regressions together when porting wire changes.

### CAN setup and spatial stop

- Launcher CAN setup is locally mirrored in the main ARModule checkout. The CAN action stays available with an installed interpreter when unrelated readiness checks fail. A missing adapter keeps the action visible and clicking it rechecks SocketCAN before requesting setup. Both launcher static suites passed.
- ARModule routes admitted arm cancellation through spatial retirement and dispatches emergency stop ahead of spatial retirement RPC. Core discards preview data for terminal tasks so cancelled trajectories cannot keep box editing locked. These spatial changes are in the integration checkout.


### Calibrated arm display and advisory planning

- WebXR arm meshes follow the same root as the base and TCP controls. The bench
  integration applies encoder offsets to its display descriptor. Its nominal
  GLB signature remains stable because calibration changes only joint origins.
  The visual and picking group uses a 100 mm display offset in both checkouts.
  Arm selection resets the local EE marker to measured feedback, and both
  Relocalize buttons open the camera step of the existing Setup Wizard.
  Core and WebXR verification ran locally. Lens Studio package sync is pending.
- The advisory planning worker reuses its subprocess for an exact alternate
  payload model. The worker still checks each segment in the applicable scene.
  Integration replay verified the same candidate and sample count.
- Advisory pregrasp planning tries a bounded seed pass before the full IK
  search. Candidates deferred by the first pass retain the full budget if
  planning needs them. The worker and WebXR Preview path are verified in
  this integration. The main ARModule checkout still needs verification.
- The RoboPlan advisory worker can install an exact payload box in its
  existing scene instead of rebuilding the model. Keep the scoped collision
  pairs and retire the worker if a native scene edit fails partway.
  Native parity checks passed in this integration. Main ARModule verification
  is pending.
- Execution can also retain its worker on attachment and release. Each
  authoritative scene selects the exact carried geometry, and the planning
  generation and dispatch fence still retire stale plans. OpenYAM opts in
  to the RoboPlan overlay. A partial scene edit retires that worker and the
  next request starts a clean baked worker with fresh inputs.
  The archived OpenYAM lift reproduced all 273 samples while reducing
  first-attachment planning from 5.49 s to 0.73 s. Main ARModule
  verification is pending.
- The AR agent can use the native arm reset, cancel, and open or close
  gripper commands for the connected wearer who started the active turn.
  The manipulation service returns the native result and preserves manual
  cancellation while the agent is busy. Both checkouts carry this change.

### Follow-up from the five-run bench series

- Ready Preview work can start after the spatial box release, using a separate
  advisory planning lane. Require the same actor, staged revision, exact joint
  start, native scene, and generation before serving it. A foreground request
  skips a pending entry. Place still checks fresh geometry. Backend integration
  regressions cover invalidation. Main ARModule verification is pending.
- During a native task's confirmed endpoint hold, manipulation can reuse fresh
  continuous measured joint and FK feedback to settle sooner. Require the live
  operation owner and authoritative native completion receipt. Keep existing
  protection, watchdog and fallback behavior. The first bench series predates
  this change. Main ARModule verification is pending.
- An intervening scan can invalidate a client's advisory Preview and clear its
  status before the later stale-target rejection arrives. Examine Core's
  source invalidation and the server's target check around async asset
  preparation when hardening simultaneous scan and preview.

### Follow-up for the ten-attempt apple batch

- Spatial Preview now shares observation-bound geometry from the paired
  detection frame and avoids competing whole-path speculative work. Place
  still corroborates live depth before any motion. Port the spatial Preview
  bridge with its internal preparation hook and invalidation coverage.
- The native endpoint check reuses exact FK for repeated encoder positions
  while retaining distinct sample time and velocity. Forward that fresh
  same-task stillness evidence through the arm handoff.
- Confirmed E-stop retires pending admissions through its native authority
  watermark. Late results from those admissions cannot restore Executing.
  Resume reconciliation waits for fresh evidence for the same attachment,
  and rejected shutdown admission leaves Reset available. Main ARModule
  validation remains pending for these follow-ups.

### Ready and idle return

- The native manipulation runtime owns the monotonic idle deadline and checks
  it under the same lock as motion admission. The checked release and Reset
  path serves both explicit recovery and automatic return.
- The manipulation snapshot carries optional read-only `rest_phase` through
  the Python and Core protocol. Motor protection reports the monotonic time
  of its latest sample so native cooldown requires fresh telemetry.
- Fake-clock tests cover expiry, concurrent admission, manual takeover,
  disconnect, supported recovery and Stop. Main ARModule validation is pending.
