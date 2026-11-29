import assert from "node:assert/strict";
import test from "node:test";
import { setTimeout as delay } from "node:timers/promises";
import {
  ExecutionTrace, ScanReceipt, canCorrectRestingPlacement, placementVerification, poll,
  requiresAdvisoryPreview, retryBenchTry,
  retryWithAlternateDestination, selectPlacement, validateConfig,
} from "./run-webxr-bench.mjs";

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

test("placement scoring uses the fresh resting object's horizontal error", () => {
  const target = [0, 0, .05];
  const resting = { position: [.006, .006, .03], observation_revision: 9 };
  assert.equal(placementVerification(target, resting).verified, true);
  assert.equal(placementVerification(target, resting).observation_revision, 9);
  assert.equal(placementVerification(target, { ...resting, position: [.008, .008, .03] }).verified, false);
});

test("a measured near miss can retry the original target inside the checked workspace", () => {
  const target = [.05, -.30, .02];
  const policy = { mode: "workspace", min_m: [0, -.4, .01], max_m: [.1, -.2, .08] };
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.062, -.30, .02] },
    target, policy), true);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.082, -.30, .02] },
    target, policy), false);
  assert.equal(canCorrectRestingPlacement({ verified: false }, target, policy), false);
  assert.equal(canCorrectRestingPlacement({ verified: false, resting_m: [.062, -.30, .02] },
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
  assert.equal(selectPlacement(attempt, [0, 0, 0], new Set([0])).index, 1);
  assert.equal(selectPlacement(attempt, [0, 0, 0], new Set([0, 1])).index, 0);

  const permit = { mode: "permit", source_m: [0, 0, 0], destination_m: shift_m };
  const exact = { shift_m, authorization: permit };
  assert.throws(() => selectPlacement({ ...exact, alternatives: [exact] }, [0, 0, 0]),
    /Multiple checked placements/);
});

test("only a pre-motion loaded path failure warrants switching destinations", () => {
  const failure = { outcome: "failed", arm_moved: false, reason: "No reachable loaded lift path" };
  assert.equal(retryWithAlternateDestination(failure), true);
  assert.equal(retryWithAlternateDestination({ ...failure, arm_moved: true }), false);
  assert.equal(retryWithAlternateDestination({ ...failure, reason: "No clear grasp found" }), false);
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
    type: "spatial_task", task_id: "new", outcome: "failed", reason: "Grasp did not fit",
  });
  assert(trace.observe("framereceived", {
    type: "spatial_intent_result", request_id: "query", status: "accepted", task_id: "new",
  }));
  assert.deepEqual(attempt, {
    request_id: "execute", task_id: "new", outcome: "failed",
    reason: "Grasp did not fit", uncertain: false,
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

test("verified task motion ignores reset, planning, and stale samples", () => {
  const active = { task_id: "pickup", arm_moved: false };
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
  assert.equal(trace.observeMotion(sample, 10.2), null);
});

test("recoverable planning or motion failures retry at most twice after verified home", () => {
  assert(retryBenchTry({ outcome: "rejected", home_verified: true, arm_moved: false }, 1));
  assert(retryBenchTry({ outcome: "failed", home_verified: true, arm_moved: true }, 2));
  assert(!retryBenchTry({ outcome: "failed", home_verified: true }, 3));
  assert(!retryBenchTry({ outcome: "failed", home_verified: false }, 1));
  assert(!retryBenchTry({ outcome: "failed", home_verified: true, uncertain: true }, 1));
  assert(!retryBenchTry({ outcome: "completed", home_verified: true }, 1));
});
