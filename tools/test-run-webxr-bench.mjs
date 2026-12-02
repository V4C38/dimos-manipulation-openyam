import assert from "node:assert/strict";
import test from "node:test";
import { setTimeout as delay } from "node:timers/promises";
import {
  ExecutionTrace, PoweredHoldMonitor, ResetReceipt, ScanReceipt, canCorrectRestingPlacement, motorCooldown, placementVerification, poll,
  awaitPhysicalSlot, BenchPreflightMiss, requiresAdvisoryPreview, retryMeasuredPlacement, retryPreflight,
  placementForObservation, planDisplacementForObservation, reusableRestingObservation, selectFreshScanTarget,
  matchedVerifiedRestingObservation,
  selectPlacement, validateConfig, verifyStagedDestination,
  nonresumableProtectionReason, resetAdmissionAction, verifiedPhysicalAttempt, verifiedHome, verifiedPickupStart, verifiedRoutineHome,
} from "./run-webxr-bench.mjs";

test("Reset waits for the matching terminal controller reply", () => {
  const receipt = new ResetReceipt();
  const request = { action: "reset_joints", request_id: "reset-current" };
  receipt.observe("framesent", { ...request, type: "manipulation_request" }, 10);
  assert.equal(receipt.sentAt, 10);
  receipt.observe("framereceived", { ...request, type: "manipulation_result", status: "accepted" }, 11);
  receipt.observe("framereceived", {
    ...request, type: "manipulation_result", request_id: "reset-previous", status: "completed",
  }, 12);
  assert.equal(receipt.result, undefined);
  receipt.observe("framereceived", { ...request, type: "manipulation_result", status: "completed" }, 13);
  assert.equal(receipt.result.received_at, 13);
});

test("powered hold warns before a minute even when feedback stops", () => {
  const monitor = new PoweredHoldMonitor("arm", { joint: 0 });
  const events = [];
  const report = event => events.push(event);
  const sample = {
    protection: { state: "normal", motors: [{ enabled: true }] },
    observations: { arm: { measured_at: 10, joints: { joint: 1 }, joint_velocities: { joint: 0 } } },
  };
  for (const now of [10, 39.9, 40, 41]) monitor.observe(sample, now, report);
  assert.deepEqual(events.map(event => event.type), ["motor-protection", "powered-hold-warning"]);
  assert.equal(events.at(-1).seconds, 30);

  const home = { measured_at: 42, joints: { joint: 0 }, joint_velocities: { joint: 0 } };
  monitor.observe({ ...sample, observations: { arm: home } }, 42, report);
  assert.equal(monitor.stationarySince, null);
});

test("only the matched completed scan ends an empty detection", () => {
  const receipt = new ScanReceipt();
  const zero = { type: "spatial_scan_result", action: "scan", status: "completed", count: 0 };
  receipt.observe("framereceived", { ...zero, request_id: "scan-previous" });
  receipt.observe("framesent", { type: "spatial_scan_request", action: "scan", request_id: "scan-current" });
  receipt.observe("framereceived", { ...zero, request_id: "scan-previous" });
  assert.equal(receipt.failure, null);
  receipt.observe("framereceived", { ...zero, request_id: "scan-current" });
  assert.match(receipt.failure, /no detections/);
});

test("placement scoring checks horizontal error and height of the fresh resting object", () => {
  const target = [0, 0, .05];
  const source = { object_id: "one", observation_revision: 8 };
  const resting = { object_id: "one", position: [.015, .020, .03], observation_revision: 9 };
  assert.equal(placementVerification(target, resting, source).verified, true);
  assert.equal(placementVerification(target, resting, source).observation_revision, 9);
  assert.equal(placementVerification(target, { ...resting, position: [.015, .021, .03] }, source).verified, false);
  const wrongHeight = placementVerification(target, { ...resting, position: [.015, .020, .08] }, source);
  assert.equal(wrongHeight.verified, false);
  assert.match(wrongHeight.reason, /height missed the target support/);
  for (const mismatch of [{ object_id: "two" }, { observation_revision: 8 }]) {
    const result = placementVerification(target, { ...resting, ...mismatch }, source);
    assert.equal(result.verified, false);
    assert.equal(result.resting_m, undefined);
  }
});

test("the next step reuses only a fresh, unique resting observation still in the scene", () => {
  const resting = {
    object_id: "one", observation_revision: 3, label: "apple", state: "observed", timestamp: 100,
  };
  assert.equal(reusableRestingObservation(resting, [resting], "^apple$", 100.8), resting);
  assert.equal(reusableRestingObservation(resting, [resting], "^apple$", 101.6), null);
  assert.equal(reusableRestingObservation(resting, [resting], "^orange$", 100.8), null);
  assert.equal(reusableRestingObservation(resting, [{ ...resting, observation_revision: 4 }], "^apple$", 100.8), null);
  assert.equal(reusableRestingObservation(resting, [resting, { ...resting, object_id: "two" }], "^apple$", 100.8), null);
});

test("placement scoring reuses only the exact backend-verified resting revision", () => {
  const source = { object_id: "one", observation_revision: 3 };
  const resting = { object_id: "one", observation_revision: 5, label: "box", state: "observed",
    timestamp: 100, position: [.015, .020, .03] };
  const task = { placement_verified: true,
    resting_observation: { object_id: "one", observation_revision: 5 } };
  const match = matchedVerifiedRestingObservation(task, [resting], source, "^box$", 100.8);
  assert.equal(match, resting);
  assert.equal(placementVerification([0, 0, .05], match, source).verified, true);
  assert.equal(placementVerification([-.02, 0, .05], match, source).verified, false);
  assert.equal(matchedVerifiedRestingObservation(task, [{ ...resting, observation_revision: 4 }], source, "^box$", 100.8), null);
  assert.equal(matchedVerifiedRestingObservation(task, [resting], source, "^box$", 102), null);
  assert.equal(matchedVerifiedRestingObservation({ ...task, placement_verified: false }, [resting], source, "^box$", 100.8), null);
  assert.equal(matchedVerifiedRestingObservation(task, [resting, { ...resting, object_id: "two" }], source, "^box$", 100.8), null);
});

test("a completed scan retries a missing target only after its full fresh scene arrives", () => {
  const prior = { revision: 3, objects: { one: 3 } };
  const old = { object_id: "one", observation_revision: 3, label: "apple", state: "observed" };
  const next = { ...old, observation_revision: 4 };
  const other = { ...next, object_id: "two", label: "pear" };
  assert.equal(selectFreshScanTarget(prior, { revision: 3, objects: [old] }, 1, "^apple$"), null);
  assert.equal(selectFreshScanTarget(prior, { revision: 4, objects: [other] }, 2, "^apple$"), null);
  assert.throws(() => selectFreshScanTarget(prior, { revision: 4, objects: [other] }, 1, "^apple$"),
    /Fresh scan did not detect/);
  assert.equal(selectFreshScanTarget(prior, { revision: 4, objects: [next, other] }, 2, "^apple$"),
    next);
  assert.equal(selectFreshScanTarget(prior, { revision: 4, objects: [next] }, 1, "^apple$", { one: 5 }),
    null);
  const matched = { ...old, observation_revision: 5 };
  assert.equal(selectFreshScanTarget(prior, { revision: 5, objects: [matched] }, 1, "^apple$", { one: 5 }),
    matched);
});

test("a measured miss can retry the original target anywhere inside the checked workspace", () => {
  const target = [.05, -.30, .02];
  const policy = { mode: "workspace", min_m: [0, -.4, .01], max_m: [.1, -.2, .08] };
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.077, -.30, .02] },
    target, policy), true);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.082, -.30, .02] },
    target, policy), true);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.092, -.30, .02] },
    target, policy), true);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.105, -.30, .02] },
    target, policy), false);
  assert.equal(canCorrectRestingPlacement({ verified: false }, target, policy), false);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.077, -.30, .02] },
    target, { ...policy, mode: "permit" }), false);
});

test("bounded workspace uses each current detection and checks both 100 mm stations", () => {
  const authorization = { mode: "workspace", min_m: [-.02, -.44, .01], max_m: [.12, -.4, .05] };
  const attempt = {
    id: "first", target: "^apple$", shift_m: [.1, 0, 0], authorization,
    alternatives: [{ shift_m: [-.1, 0, 0], authorization }],
  };
  const config = {
    output: "evidence", webxr_url: "https://localhost:5173", live_color_file: "live.json",
    camera_pose_file: "pose.json", group: "arm", home_joints: { firstJoint: 0 },
    attempts: [attempt, { ...attempt, id: "second" }, { ...attempt, id: "third" }],
  };
  assert.doesNotThrow(() => validateConfig(config, "/tmp"));
  assert.doesNotThrow(() => validateConfig({ ...config, attempts: [{ ...attempt, scan_label: "apple" }] }, "/tmp"));
  assert.throws(() => validateConfig({ ...config, attempts: [{ ...attempt, scan_label: "^apple$" }] }, "/tmp"), /scan_label/);
  assert.throws(() => validateConfig({ ...config, attempts: [{ ...attempt, scan_label: "pear" }] }, "/tmp"), /scan_label/);
  assert.doesNotThrow(() => validateConfig({ ...config, attempts: [{ ...attempt, initial_try: 2 }] }, "/tmp"));
  assert.throws(() => validateConfig({ ...config, attempts: [{ ...attempt, initial_try: 4 }] }, "/tmp"), /initial_try/);
  assert.equal(selectPlacement(attempt, [-.009, -.425, .027]).index, 0);
  assert.equal(selectPlacement(attempt, [.108, -.425, .026]).index, 1);
  assert.throws(() => selectPlacement(attempt, [.121, -.425, .026]), /No checked placement/);
  assert.equal(requiresAdvisoryPreview(attempt, true), false);
  assert.equal(requiresAdvisoryPreview(attempt, false), true);

  const mixed = { ...attempt, alternatives: [{ ...attempt.alternatives[0],
    authorization: { mode: "permit", source_m: [.11, -.425, .026], destination_m: [.01, -.425, .026] },
  }] };
  assert.throws(() => validateConfig({ ...config, attempts: [mixed, ...config.attempts.slice(1)] }, "/tmp"),
    /one authorization mode/);
});

test("overlapping workspace choices follow configured order and permit choices remain unique", () => {
  const workspace = { mode: "workspace", min_m: [-1, -1, -1], max_m: [1, 1, 1] };
  const shift_m = [.1, 0, 0];
  const attempt = {
    shift_m, authorization: workspace, alternatives: [{ shift_m: [-.1, 0, 0], authorization: workspace }],
  };
  assert.equal(selectPlacement(attempt, [0, 0, 0]).index, 0);
  assert.equal(selectPlacement({ ...attempt, preferred_destination_m: [-.12, 0, 0] }, [0, 0, 0]).index, 1);

  const permit = { mode: "permit", source_m: [0, 0, 0], destination_m: shift_m };
  const exact = { shift_m, authorization: permit };
  assert.throws(() => selectPlacement({ ...exact, alternatives: [exact] }, [0, 0, 0]),
    /Multiple checked placements/);
});

test("a fresh observation after a failed pickup keeps the first destination", () => {
  const authorization = { mode: "workspace", min_m: [0, -.4, .01], max_m: [.12, -.2, .08] };
  const attempt = {
    authorization, shift_m: [.1, 0, 0],
    alternatives: [{ authorization, shift_m: [-.1, 0, 0] }],
  };
  const first = placementForObservation(attempt, {
    position: [.01, -.3, .03], orientation: [0, 0, 0, 1],
  });
  const moved = { position: [.11, -.31, .03], orientation: [0, 0, 1, 0] };
  assert.equal(placementForObservation(attempt, moved).index, 1);
  assert.equal(placementForObservation(attempt, moved, first), first);
  assert.throws(() => placementForObservation(attempt, { ...moved, position: [.13, -.31, .03] }, first),
    /left the checked workspace/);
});

test("a disconnect interrupts a blocked task read immediately", async () => {
  const control = new AbortController();
  let calls = 0;
  const blocked = poll(() => {
    calls++;
    return new Promise(() => {});
  }, "terminal task", 220_000, control.signal);

  await delay(10);
  control.abort(Error("WebXR control socket close"));
  await assert.rejects(blocked, /control socket close/);
  assert.equal(calls, 1);
});

test("a lost task receipt reconciles only through a matched status request", () => {
  const attempt = { outcome: "dispatched" };
  const target = { object_id: "apple", observation_revision: 14, target_revision: 3 };
  const trace = new ExecutionTrace(attempt, target);
  assert(trace.observe("framesent", {
    type: "spatial_intent_request", action: "execute", request_id: "execute", ...target,
  }));
  trace.observe("framereceived", {
    type: "spatial_intent_result", request_id: "prior", status: "accepted", task_id: "old",
  });
  trace.observe("framereceived", {
    type: "spatial_task", task_id: "old", outcome: "completed",
  });
  assert.equal(trace.result, null);
  trace.observe("framesent", {
    type: "spatial_intent_request", action: "status", request_id: "query", ...target,
  });
  trace.observe("framereceived", {
    type: "spatial_task", task_id: "new", outcome: "failed", reason: "Return blocked",
    object_release_verified: true, placement_verified: true, arm_recovery_verified: false,
  });
  assert(trace.observe("framereceived", {
    type: "spatial_intent_result", request_id: "query", status: "accepted", task_id: "new",
  }));
  assert.deepEqual(attempt, {
    request_id: "execute", task_id: "new", outcome: "failed",
    reason: "Return blocked", uncertain: false,
    object_release_verified: true, placement_verified: true, arm_recovery_verified: false,
  });
});

test("a contradictory receipt stops the batch with uncertain effect", () => {
  const attempt = { request_id: "execute", task_id: "active", outcome: "dispatched" };
  const trace = new ExecutionTrace(attempt, {});
  trace.observe("framereceived", {
    type: "spatial_intent_result", request_id: "execute", status: "accepted", task_id: "unexpected",
  });
  assert.equal(attempt.task_id, "active");
  assert.equal(attempt.outcome, "interrupted");
  assert.equal(attempt.uncertain, true);
});

test("matched uncertain terminal ends only its slot and does not qualify as a placement", async () => {
  for (const outcome of ["failed", "completed"]) {
    const active = { request_id: "execute", task_id: "slot", outcome, uncertain: true };
    const task = { outcome, task_id: "slot", uncertain: true };
    assert.equal(await awaitPhysicalSlot({ active, result: task }, read => read(),
      new AbortController().signal), task);
    assert.equal(active.outcome, outcome === "completed" ? "interrupted" : "failed");
    assert(active.uncertain);
    assert(!verifiedPhysicalAttempt(active));
    assert(!retryMeasuredPlacement(active, 1, {}));
  }
});

test("receipt timeout records a sent slot as uncertain while external interruptions stop the batch", async () => {
  const wait = (_read, description) => { throw Error(`Timed out: ${description}`); };
  const signal = new AbortController().signal;
  const active = { request_id: "execute", outcome: "dispatched" };
  const task = await awaitPhysicalSlot({ active }, wait, signal);
  assert.equal(task.outcome, "interrupted");
  assert(active.uncertain);
  await assert.rejects(awaitPhysicalSlot({ active: {} }, wait, signal), /Timed out/);
  await assert.rejects(awaitPhysicalSlot({ active }, wait, AbortSignal.abort(Error("user stopped"))),
    /user stopped/);
  for (const result of [{ outcome: "failed", task_id: "different" },
    { outcome: "cancelled", task_id: "slot" }]) {
    await assert.rejects(awaitPhysicalSlot({ active: { task_id: "slot", uncertain: true }, result },
      read => read(), signal), /cancelled or its identity changed/);
  }
});

test("verified task motion ignores reset, planning, and stale samples", () => {
  const active = { task_id: "pickup", arm_moved: false, execute_sent_at: 10 };
  const trace = new ExecutionTrace(active, {}, {
    group: "arm", before: 10, home: { elbow: .01 }, start: { elbow: .02 },
  });
  const sample = {
    execution: "executing", execution_phase: "motion", operation_id: "leg-1",
    observations: { arm: { measured_at: 10.1, joints: { elbow: .17 } } },
  };
  assert.equal(trace.observeMotion(sample, 10.2), null);
  trace.observe("framereceived", { type: "spatial_task", task_id: "pickup", phase: "executing" });
  assert.equal(trace.observeMotion({ ...sample, operation: "resetting" }, 10.2), null);
  assert.equal(trace.observeMotion({ ...sample, operation: "parking" }, 10.2), null);
  assert.equal(trace.observeMotion(sample, 10.5), null);
  assert.equal(trace.observeMotion({ ...sample,
    observations: { arm: { measured_at: 10.1, joints: { elbow: .03 } } },
  }, 10.2), null);
  assert.equal(trace.observeMotion(sample, 10.2).task_id, "pickup");
  assert.equal(active.arm_moved, true);
  assert(Math.abs(active.execute_to_first_motion_s - .2) < 1e-9);
  assert.equal(trace.observeMotion(sample, 10.2), null);
});

test("the batch can start pickup at verified Ready or Reset", () => {
  const observed = {
    measured_at: 10, gripper_measured_at: 10, joints: { elbow: .2 },
    joint_velocities: { elbow: 0 }, gripper: 1,
  };
  const state = {
    stopped: false, execution: "idle", protection: { state: "normal" },
    rest_phase: "ready", observations: { arm: observed },
  };
  const home = { elbow: 0 };
  const start = () => verifiedPickupStart(state, "arm", home, 10.1);
  assert.equal(start().position, "ready");
  assert.equal(start().joints.elbow, .2);
  assert.equal(verifiedPickupStart(state, "arm", home, 10.4), null);
  assert.equal(verifiedRoutineHome(state, "arm", home, 10.1), null);
  for (const phase of ["returning", "manual_idle", "holding", undefined]) {
    state.rest_phase = phase;
    assert.equal(start(), null);
  }
  state.rest_phase = "ready";
  observed.gripper = .5;
  assert.equal(start(), null);
  observed.gripper = 1;
  observed.joint_velocities.elbow = .05;
  assert.equal(start(), null);
  observed.joint_velocities.elbow = 0;
  observed.joints.elbow = 0;
  state.rest_phase = "returning";
  assert.equal(start(), null);
  state.rest_phase = "resting";
  assert.equal(start().position, "reset");
});

test("each recoverable preflight step gets two retries independently", async () => {
  const signal = new AbortController().signal;
  const detectionTries = [];
  const stagingTries = [];
  const value = await retryPreflight(scanTry => {
    if (scanTry < 3) throw new BenchPreflightMiss("No fresh target");
    return "detected";
  }, retry => detectionTries.push(retry.next_try), signal);
  assert.equal(value, "detected");
  await assert.rejects(retryPreflight(() => {
    throw new BenchPreflightMiss("Unable to stage");
  }, retry => stagingTries.push(retry.next_try), signal), /Unable to stage/);
  assert.deepEqual(detectionTries, [2, 3]);
  assert.deepEqual(stagingTries, [2, 3]);
});

test("preflight retries never consume fatal errors or run after interruption", async () => {
  const controller = new AbortController();
  let calls = 0;
  await assert.rejects(retryPreflight(() => {
    calls++;
    throw new Error("WebXR disconnected");
  }, () => assert.fail("Fatal failure retried"), controller.signal), /WebXR disconnected/);
  assert.equal(calls, 1);

  await assert.rejects(retryPreflight(() => {
    calls++;
    throw new BenchPreflightMiss("No fresh target");
  }, () => controller.abort(Error("Runner interrupted")), controller.signal), /Runner interrupted/);
  assert.equal(calls, 2);
});

test("physical batch success requires motion, verified placement, and settled recovery", () => {
  const complete = {
    outcome: "completed", arm_moved: true, ready_verified: true, placement: { verified: true },
  };
  assert(verifiedPhysicalAttempt(complete));
  assert(verifiedPhysicalAttempt({ ...complete, ready_verified: false, home_verified: true }));
  for (const incomplete of [
    undefined, { ...complete, outcome: "failed" }, { ...complete, arm_moved: false },
    { ...complete, ready_verified: false }, { ...complete, uncertain: true },
    { ...complete, placement: { verified: false }, placement_verified: true },
  ]) assert.equal(verifiedPhysicalAttempt(incomplete), false);
});

test("outer Place repeats only a measured miss after a confirmed completion and Reset", () => {
  const policy = { mode: "workspace", min_m: [-0.1, -0.4, 0.01], max_m: [0.1, -0.2, 0.05] };
  const locked = { choice: { authorization: policy }, target: { position: [0, -0.3, 0.02] } };
  const attempt = { controller_outcome: "completed", outcome: "failed", home_verified: true,
    placement: { verified: false, resting_m: [0.04, -0.3, 0.02] } };
  assert(retryMeasuredPlacement(attempt, 1, locked));
  assert(retryMeasuredPlacement(attempt, 2, locked));
  assert(!retryMeasuredPlacement(attempt, 3, locked));
  assert(!retryMeasuredPlacement({ ...attempt, uncertain: true }, 1, locked));
  assert(!retryMeasuredPlacement({ ...attempt, home_verified: false }, 1, locked));
  assert(!retryMeasuredPlacement({ ...attempt, controller_outcome: "failed" }, 1, locked));
  assert(!retryMeasuredPlacement({ ...attempt, placement: { verified: false } }, 1, locked));
});

test("bench cooldown uses fresh hottest motor feedback and resumes at 55 degrees", () => {
  const group = "manipulator";
  const state = {
    observations: { [group]: { measured_at: 10 } },
    protection: { motors: [
      { temperature_mos: 40, temperature_rotor: 61 },
      { temperature_mos: 51, temperature_rotor: 49 },
    ] },
  };
  const now = 10.1;
  assert.deepEqual(motorCooldown(state, group, now), { temperature_c: 61, wait: false });
  state.protection.state = "derated";
  state.protection.reason = "Motor temperature";
  assert.deepEqual(motorCooldown(state, group, now), { temperature_c: 61, wait: true });
  state.protection.reason = "Tracking stall";
  assert.deepEqual(motorCooldown(state, group, now), { temperature_c: 61, wait: false });
  state.protection.motors[1].temperature_mos = 62;
  assert.deepEqual(motorCooldown(state, group, now), { temperature_c: 62, wait: true });
  assert.equal(motorCooldown(state, group, 10.5), null);
  state.protection.motors[1].temperature_mos = 54;
  state.protection.motors[0].temperature_rotor = 56;
  assert.deepEqual(motorCooldown(state, group, now, true), { temperature_c: 56, wait: true });
  state.protection.motors[0].temperature_rotor = 55;
  assert.deepEqual(motorCooldown(state, group, now, true), { temperature_c: 55, wait: false });
});

test("priority Reset admission can record a blocker when Resume is unavailable", () => {
  assert.equal(resetAdmissionAction({ stopped: true, canReset: true, canResume: false }), "reset");
  assert.equal(resetAdmissionAction({ stopped: true, canReset: true, canResume: true }), "resume");
  assert.equal(resetAdmissionAction({ stopped: true, canReset: true, canResume: true }, true), "reset");
  assert.equal(resetAdmissionAction({ stopped: true, canReset: false, canResume: false }), null);
  assert.equal(resetAdmissionAction({ stopped: false, canReset: true, canResume: false }), "reset");
});

test("pickup polling can stop on explicit nonresumable protection", () => {
  const reason = "OpenYAM feedback failed: send buffer full after retries";
  assert.equal(nonresumableProtectionReason({
    protection: { state: "fault", reason, resumable: false },
  }), reason);
  for (const protection of [{ state: "paused", resumable: true }, { state: "normal" }, undefined])
    assert.equal(nonresumableProtectionReason({ protection }), null);
});

test("only a thermal derate can qualify as reset while cooling", () => {
  const group = "manipulator";
  const joints = { "arm/yam_joint1": 0 };
  const state = {
    execution: "completed",
    observations: { [group]: {
      measured_at: 10, joints, joint_velocities: joints, gripper: 0.6,
    } },
    protection: { state: "derated", reason: "Motor temperature" },
  };
  assert.equal(verifiedHome(state, group, joints, 10.1), null);
  assert(verifiedHome(state, group, joints, 10.1, true));
  state.protection.reason = "Tracking stall";
  assert.equal(verifiedHome(state, group, joints, 10.1, true), null);
  state.protection = { state: "paused", reason: "Motor temperature" };
  assert.equal(verifiedHome(state, group, joints, 10.1, true), null);
});

test("routine Reset requires a fresh open jaw observation alongside home joints", () => {
  const joints = { joint: 0 };
  const state = {
    stopped: false, execution: "idle", protection: { state: "normal" },
    observations: { arm: {
      measured_at: 10, gripper_measured_at: 10, joints, joint_velocities: joints,
      gripper: 0.6243331164606377,
    } },
  };
  assert(verifiedHome(state, "arm", joints, 10.1));
  assert.equal(verifiedRoutineHome(state, "arm", joints, 10.1), null);
  const observation = state.observations.arm;
  observation.gripper = undefined;
  assert.equal(verifiedRoutineHome(state, "arm", joints, 10.1), null);
  observation.gripper = 1;
  assert.equal(verifiedRoutineHome(state, "arm", joints, 10.1, false, 10.05), null);
  observation.gripper_measured_at = undefined;
  assert.equal(verifiedRoutineHome(state, "arm", joints, 10.1, false, 10), null);
  observation.gripper_measured_at = 9.5;
  assert.equal(verifiedRoutineHome(state, "arm", joints, 10.1, false, 10), null);
  observation.gripper_measured_at = 10;
  assert(verifiedRoutineHome(state, "arm", joints, 10.1, false, 10));
});

test("the placement margin rejects edge targets while admitting a safe pickup outside it", () => {
  const authorization = {
    mode: "workspace", min_m: [-.14, -.53, .009], max_m: [.14, -.15, .08],
    destination_bounds: { min_m: [-.11, -.505, .009], max_m: [.11, -.175, .08] },
  };
  const makeAttempt = shift_m => ({ authorization, shift_m });
  const inward = placementForObservation(makeAttempt([-.2, 0, 0]), {
    position: [.114, -.213, .017], orientation: [0, 0, 0, 1],
  });
  assert.equal(inward.target.position[0], .114 - .2);
  assert.throws(() => placementForObservation(makeAttempt([.2, 0, 0]), {
    position: [-.086, -.213, .017], orientation: [0, 0, 0, 1],
  }), /Destination left the checked placement area/);
});

test("a batch preserves one metric displacement and optional bearing or range per object attempt", () => {
  const authorization = { mode: "workspace", min_m: [-1, -1, -1], max_m: [1, 1, 1] };
  const input = {
    output: "output", group: "arm", home_joints: { joint: 0 },
    webxr_url: "https://127.0.0.1:8080", live_color_file: "live.json", camera_pose_file: "pose.json",
    batch: { object: "wood block", count: 2, distance_m: .2, bearing_deg: 90, speed_scale: .75, authorization },
  };
  const config = validateConfig(input, "/tmp");
  assert.deepEqual(config.attempts.map(attempt => attempt.id), ["01", "02"]);
  assert.equal(config.attempts[0].target, "^wood block$");
  assert.equal(config.attempts[0].scan_label, "wood block");
  assert.equal(config.attempts[0].displacement.distance_m, .2);
  assert.equal(config.attempts[0].displacement.bearing_deg, 90);
  assert.equal(config.attempts[0].speed_scale, .75);
  assert.equal(config.attempts[0].shift_m, undefined);
  const ranged = validateConfig({
    ...input, batch: { ...input.batch, bearing_deg: undefined, range_m: [.18, .22] },
  }, "/tmp");
  assert.deepEqual(ranged.attempts[0].displacement.range_m, [.18, .22]);
  assert.equal(ranged.attempts[0].displacement.bearing_deg, undefined);
  assert.deepEqual(validateConfig(ranged, "/tmp"), ranged);
  assert.throws(() => validateConfig({
    ...input, batch: { ...input.batch, range_m: [.21, .22] },
  }, "/tmp"), /range_m containing distance_m/);
  assert.throws(() => validateConfig({ ...input, attempts: [] }, "/tmp"),
    /Specify a batch or explicit attempts/);
});

test("metric placement rejects a staged pose that differs from its checked destination", () => {
  const attempt = { displacement: { distance_m: .1 } };
  const target = [.1, -.4, .04];
  assert.doesNotThrow(() => verifyStagedDestination(attempt, target, [.10005, -.4, .04], false));
  assert.throws(() => verifyStagedDestination(attempt, target, [.11, -.4, .04], false),
    BenchPreflightMiss);
  assert.throws(() => verifyStagedDestination({}, target, [.11, -.4, .04], true),
    BenchPreflightMiss);
});

test("batch displacement uses the advisory tool and stages in the observation frame", async () => {
  const displacement = { distance_m: .2, bearing_deg: 0, range_m: [.18, .22] };
  const authorization = { mode: "workspace", min_m: [-1, -1, -1], max_m: [1, 1, 1] };
  const attempt = { displacement, authorization, speed_scale: .75 };
  const observed = {
    object_id: "cube", observation_revision: 3, position: [.1, -.4, .04],
    orientation: [0, 0, Math.SQRT1_2, Math.SQRT1_2],
  };
  const signal = new AbortController().signal;
  const makeRequest = overrides => async (url, options) => {
    assert.equal(url, "http://127.0.0.1:9990/mcp");
    const packet = JSON.parse(options.body);
    assert.deepEqual(packet.params, {
      name: "preview_object_displacement",
      arguments: {
        ...displacement, object_id: "cube", observation_revision: 3,
        placement_bounds: [authorization.min_m, authorization.max_m],
        localized_source_position: observed.position,
        localized_source_orientation: observed.orientation,
      },
    });
    return new Response(JSON.stringify({
      jsonrpc: "2.0", id: packet.id,
      result: { structuredContent: { message: "no supported route", metadata: {
        success: true, object_id: "cube", observation_revision: 3,
        object_offset_m: [.19, 0, 0], workbench_offset_m: [.19, 0, 0], speed_scale: .75,
        ...overrides,
      } } },
    }));
  };

  const placement = await planDisplacementForObservation(attempt, observed, signal, makeRequest({}));
  assert(Math.abs(placement.target.position[0] - .1) < 1e-10);
  assert(Math.abs(placement.target.position[1] + .21) < 1e-10);
  assert.deepEqual(placement.target.orientation, observed.orientation);
  await assert.rejects(planDisplacementForObservation(attempt, observed, signal,
    makeRequest({ success: false, closest_feasible_m: [.2, -.3, .04] })), error => {
    assert(error instanceof BenchPreflightMiss);
    assert.match(error.message, /no supported route/);
    assert.deepEqual(error.closestFeasible, [.2, -.3, .04]);
    return true;
  });
  await assert.rejects(planDisplacementForObservation(attempt, observed, signal,
    makeRequest({ observation_revision: 4 })), /Source observation changed/);
  await assert.rejects(planDisplacementForObservation(attempt, observed, signal,
    makeRequest({ object_offset_m: [.15, 0, 0] })), /does not match.*displacement/);
  await assert.rejects(planDisplacementForObservation(attempt, observed, signal,
    makeRequest({ workbench_offset_m: [0, .19, 0] })), /does not match.*bearing/);
  await assert.rejects(planDisplacementForObservation(attempt, observed, signal,
    makeRequest({ speed_scale: 1 })), /profile does not match.*speed/);
});

test("Reset matches the native operation and retains the reason when recovery remains blocked", () => {
  const receipt = new ResetReceipt();
  const request = { action: "reset_joints", request_id: "reset-current" };
  receipt.observe("framesent", { ...request, type: "manipulation_request" }, 10);
  receipt.observe("framereceived", {
    ...request, type: "manipulation_result", status: "accepted",
    reset_operation: { id: "reset-op", stage: "interrupt" },
  }, 11);
  const state = { type: "manipulation_state" };
  receipt.observe("framereceived", {
    ...state, reset_operation: { id: "previous-op", stage: "completed" },
  }, 12);
  assert.equal(receipt.result, undefined);
  const operation = { id: "reset-op", stage: "blocked", reason: "Bench support occupied" };
  receipt.observe("framereceived", { ...state, reset_operation: operation }, 13);
  assert.equal(receipt.result.status, "blocked");
  assert.equal(receipt.result.message, operation.reason);
  assert.equal(receipt.result.reset_operation.id, "reset-op");
  receipt.observe("framereceived", { ...state, reset_operation: { ...operation, stage: "return" } }, 14);
  assert.equal(receipt.result, undefined);
  receipt.observe("framereceived", { ...state, reset_operation: { ...operation, stage: "completed" } }, 15);
  assert.equal(receipt.result.status, "completed");
});
