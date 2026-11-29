# Calibrated headset-path run on November 29

| Event | Observed result |
|---|---|
| WebXR localization | Live RealSense AprilTag, estimated translation about 2.9 mm |
| Hardware state before Preview | SocketCAN ready, motor protection normal |
| Observed apple and staged target | (53.7, −357.2, 17.9) mm to (103.7, −357.2, 17.9) mm in the staged frame |
| First proposal batch | 200 draws, 130 returned proposals, 2 retained. Cold proposal RPC took 4.35 s and preparation took 6.51 s |
| Preview | 1,070 samples through retreat |
| Execute path revalidation | 0.68 s |
| Attained contact | 7.6 mm position error, 1.85° orientation error, geometry check accepted |
| Jaw closure | Empty at normalized opening 0.004 |
| Retry | Retreated and returned home. Live depth refused the old source footprint |
| Shutdown | Explicit Reset confirmed within 0.020 rad, then launcher stopped the blueprint |

Local evidence includes the runtime log under
`.cache/state/dimos/logs/20261129-133837-9e0e-openyam-coordinator-agentic-openyam-ar-intent-agentic/main.jsonl`,
browser control trace `.cache/state/bench-calibrated-control.jsonl`, packed
aligned scan evidence under `.cache/bench-calibrated-staged-rgbd/`, and
passive synchronized frames under `.cache/bench-calibrated-motion-134118/`.
The visible red-surface median moved about 33 mm horizontally between
the scan and the resting frame. Image timestamps do not establish which
part of the approach or close caused it.

## Second image-recorded attempt

Runtime `20261129-135219-5de0` captured the entire approach and close.
The apple stayed within about 1 mm during insertion. At
13:54:10.591 local time the close request was sent. The major displacement
occurred between 13:54:11.801 and 13:54:12.135, before the empty-jaw
result. Depth tracking puts the displacement near (−32, −6, 0) mm, mostly
along the closing axis. The camera saw the jaws pinching the dome.

The fitted center at the attained pose was about 48 mm past the TCP.
The physical fingertips extend about 27 mm past it. The closing axis
had a vertical component of 0.318, placing the two open tips at different
heights. The visible modeled jaw surface was within 2.4 mm median of the
measured depth before closing. This points toward shallow, uneven contact
on the apple as the immediate failure mechanism.

The staged bounding-box move was +50 mm X. No lift or release occurred.
Reset was confirmed at 0.020 rad and the launcher stopped the blueprint.
Local synchronized frames are in `.cache/bench-centered-synchronized-135251/`.
The RGB-D tracking trace is `.cache/bench-135219-apple-track.json`.

## Third no-motion Preview

Run `20261129-140349-7a90` staged +50 mm X from the new observed apple
at (−30.7, −345.1, 31.0) mm. The fitted search evaluated three modeled contacts
in 0.23 s. Measured scene insertion checks rejected all three. The sampled
fallback did not establish a checked IK path, and no pickup motion ran.
Reset confirmed within 0.020 rad. A passive SocketCAN listener observed
the native disable frames for arm motor IDs 1–6 and gripper ID 8.

The open issue is distinguishing detached or unassigned points on the
apple's lower edge from other scene objects. Keep authored arm and bench
collision checks intact. Evidence includes
`.cache/state/bench-fitted-webxr.log` and
`.cache/state/bench-fitted-torque-off.log`.

## Fourth attempt after restoring measured apple depth

Run `20261129-141130-7c30` returned a checked Preview in 3.638 s
from the request, compared with 18.464 s in the earlier browser run.
Execute rechecked the warm path in 0.465 s. The first modeled contact
arrived 7.5 mm and 1.74° from the requested pose. The attained scene
check reported insertion collision, so the arm kept the jaws open and
reversed. The learned fallback reached 9.0 mm and 1.86° from its target
at preclose. Its capture reserve was 0.028, and it closed empty.
Live depth then rejected the previous object footprint after displacement.
No lift or placement occurred.

This attempt predates the deeper and balanced preclose check in
`b5f4c76d`. Replaying the measured approach residuals against that
revision will show which current candidates retain support, scene
clearance, and bilateral pad contact at the attained pose. The 5× live
Preview improvement still falls short of the 10× end-to-end goal.

Reset completed within 0.020 rad. The passive CAN capture recorded
disable commands for motors 1–6 and gripper 8. The blueprint was then
left stopped. Local traces include
`.cache/state/bench-owned-webxr.log`,
`.cache/state/bench-owned-control.jsonl`,
`.cache/state/bench-owned-torque-off.log`, and synchronized frames
in `.cache/bench-owned-synchronized-141200/`.

Offline timing on the fourth run's scan measured median costs of 125 ms
for projecting the captured depth, 92 ms for removing the source from
the collision scene, and 205 ms for voxelizing the remaining scene.
A repeated Preview now reuses that processed scan for the same observation.
Execute still verifies a new live snapshot. The learned fallback width
calculation also dropped from 2.695 s to 2.384 s for the slowest measured
archived batch of 226 proposals, with an identical filter report.

## Fifth, no-motion bench Preview

Run `20261129-143242-ec84` localized using live RealSense imagery.
The fitted search checked 18 candidate approaches and rejected all
18 for scene insertion collision in the newly observed apple position.
GraspGenX returned 33 sampled proposals. Its checked fallback completed
the +50 mm X Preview in 6.636 s from the browser request, with 1,087
trajectory samples through retreat. No Execute command was sent.
Reset was confirmed at 0.0192 rad and the passive listener saw all
seven motor disable commands when the blueprint stopped.

The local candidate search now adds two small horizontal alternatives
at the middle approach depth. Those offsets went first on the
`141130` archive and the top two fresh-depth candidates passed both
recorded tracking residuals. They also improved the `140349` replay.
The fresh bench result shows that this family still needs better coverage.
The `143242` control and shutdown traces are
`.cache/state/bench-radial-control.jsonl` and
`.cache/state/bench-radial-torque-off.log`.

Calibrated FK from the learned Preview's logged contact joints recovers
TCP (−15.44, −346.17, 61.81) mm. Its modeled bite depth was 47.87 mm
with 10.61 mm pad travel imbalance in the synchronized follow-up frame.
Both exceeded the measured close limits at the requested endpoint.
Preview and Execute now use the same bite calculation during candidate
selection and again on fresh settled feedback before closing.

The offline scene audit traced the main frozen obstruction to a voxel
averaging two raw 542 mm rays. Each ray had two cardinal neighbors
assigned solely to the apple at the same depth. The centroid projected
onto a 607 mm bench ray. Applying ownership to the individual raw rays
before voxelization recovered three checked frozen Preview paths and
left the actual bench ray in the scene. The synchronized live frame
contains a different boundary ray with only one owned neighbor.
All three candidates still failed at that ray. Of 21 frame replays,
only the original captured scan passed the nominal approach and both
recorded tracking offsets. Simply fetching another frame did not
consistently recover Execute.

The advisory worker can install the exact carried collision box directly
on the existing RoboPlan TCP frame. Twelve recorded scenarios retained
the same joint paths within 8e−15 rad, and two cold checked pickup
paths fell from 0.527 s to 0.149 s and from 0.540 s to 0.207 s.
The physical execution worker keeps the full baked model. These timings
exclude perception and the full browser request.

## Matched offline latency audit

Both versions used the same measured bench model, archived point clouds,
and +50 mm placement through retreat. The baseline was `c05723b9`.
It included archived measured GPU inference times. The current workflow
used fitted grasps and needed no inference in these three scenes.

| Archived scenario | First request baseline | First request current | Speedup |
|---|---:|---:|---:|
| Folded arm | 9.462 s | 1.010 s | 9.36× |
| Active constrained pose | 12.092 s | 0.814 s | 14.86× |
| Pregrasp after reset | 12.969 s | 0.854 s | 15.19× |

Repeated requests ranged from 9.68× to 14.74× over the corresponding
baseline. This audit starts with decoded point clouds and excludes the
browser, transport, and camera capture. The measured 6.636 s live
fallback Preview remains the contrasting unresolved case.
Locally retained inputs and outputs are under `.cache/perf-audit/`.

## Sixth, rejected no-motion Preview

Run `20261129-144726-9aab` selected the freshly detected apple at
(−23.6, −359.1, 23.4) mm and staged +50 mm X. The frozen scene still
rejected all 16 fitted contacts for insertion collision. The two learned
batches returned 3 and 4 geometrically retained candidates. None produced
a checked bite and path. No Execute command was sent. Reset confirmed
at 0.0192 rad and all seven CAN disable commands were observed.

A fresh instance mask is now accepted only after the original object
has been corroborated in live depth, the mask uniquely overlaps it, and
the lifted cloud matches in both directions. A mask that becomes stale
during inference is discarded and the source is corroborated again with
a newer depth frame. Neither catalog identity nor the user's placement
draft is changed. Two of three synchronized archived frames recovered
checked +50 mm routes that still passed both recorded tracking residuals.
The third correctly rejected every candidate. The same live corroboration
is now preferred for apple Preview, so key candidates are evaluated from
the current view before spending time on learned proposals.

## Seventh, physical Execute reached contact

Run `20261129-144935-8392` independently matched fresh masks for both
Preview and Execute. The browser completed Preview in about 4.55 s.
Execute rechecked the loaded path in 0.597 s. At actual preclose
the measured TCP error was 7.58 mm, the modeled bite was 43.70 mm, and
the pad travel imbalance was 4.13 mm. Both the measured scene and bite
checks passed. Jaw aperture settled at 0.551 after closure.

The lift took 14.37 s from request to final feedback. The log shows
about eight seconds between lift request and the first checked loaded
trajectory, including a cold execution planning subprocess and model.
The physical lift was dispatched 9.51 s after the request. After the
lift the jaws were confirmed empty at 0.002 and the workflow reported
a lost grip. The synchronized RGB-D frames show the apple remained on
the board. No placement claim was made. The visible apple surface did
shift during closure and the beginning of lift, so the grip geometry
remains a separate issue from loaded planning latency.

After confirming empty jaws and a clear bench, the native Reset
completed within 0.0199 rad. All seven torque-disable frames were
observed when the blueprint stopped. Local evidence includes
`.cache/state/bench-live-preview-control.jsonl`,
`.cache/state/bench-live-preview-apple-track.log`,
`.cache/bench-live-preview-contact-grid.jpg`, and
`.cache/state/bench-live-preview-torque-off.log`.

### Follow-up offline validation

The cold execution worker was rebuilt after attachment even though the
authoritative scene could select the exact baked model inside an existing
worker. Keeping that worker reduced planning for the same recorded lift
from 5.488 s to 0.733 s on first attachment and 0.088 s on repeat.
All 273 samples matched timing, joint positions, and velocities.
The planning generation and exact scene still fence physical dispatch.
The one-second WebXR presentation receipt was retained.

The failed real close met the travel-balance requirement but the
manufacturer CAD and fitted shell put its two first contacts 23.8 mm
apart vertically. The earlier physically sustained grasp had more
measured support on both sides and a 55.4 mm closing span. The failed
close had a 46.9 mm span. Current fitted candidates try pitching about
the closing axis so the two jaws stay level, then keep the existing
scene, support, and measured bite checks. A level 15° approach reproduced
two checked fresh-frame contacts with realized spans of 61–62 mm under
the recorded tracking offset. This is offline contact evidence.

## Operator WebXR run

Run `20261129-145226-0544` at 13:56 UTC reached a grasp endpoint
with insufficient measured capture. It reversed the insertion with open
jaws. That upward motion was the checked retreat, and no close or place
was dispatched. One later alternative failed pregrasp IK. At 14:04 UTC,
four validated placement candidates failed loaded Cartesian collision
post-validation. That request took 20.65 s to reject. At 14:06 UTC,
the first two candidates failed the joint margin and placement checks.
The third reached physical dispatch. The session log contains no verified
gripper close or placement for those operator requests.

Failed tasks now attempt checked reset while their task is current and
the payload state is known. Cancellation and uncertain contact preserve
the stop or held state. The original task error remains available.
Retained execution-segment previews now play in 0.4 s while requiring
the same completed playback receipt. Contact closure uses one continuous
stationary feedback window and validates the fresh attained geometry
once before closing. Full physical timing needs another bench run.

## Eighth, warm execution and automatic failure reset

Run `20261129-151354-e506` acquired an apple at (−21.0, −373.4, 31.3) mm
and staged +50 mm X. First scan timed out while the detector loaded its
weights. The warm retry prepared the current scene in 0.956 s. The fitted
search took 2.023 s and rejected 105 candidates for insertion collision,
so Preview retained a 20° banked grasp. The loaded execution path recheck
took 0.705 s. At measured preclose the estimated bite depth was 43.89 mm.
The jaws initially settled at 0.498, then read 0.002 at lift verification.
No placement occurred.

The warm loaded execution worker reached lift planning about 1.14 s
after closure, compared with over eight seconds in the previous run.
The failed task then went back to reset automatically. A read-only
fresh feedback check measured 0.0199 rad maximum home error with empty
jaws. All seven torque-disable frames were recorded when the blueprint
stopped.

The execution previews in this run still used the one-second module
configuration. The subsequent configuration change sets the retained
execution playback to 0.4 s. A separate advisory Preview remains
available before Place.
