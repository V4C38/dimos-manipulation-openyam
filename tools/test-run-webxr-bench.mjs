import assert from "node:assert/strict";
import test from "node:test";
import { setTimeout as delay } from "node:timers/promises";
import {
  ExecutionTrace, poll, requiresAdvisoryPreview, selectPlacement, validateConfig,
} from "./run-webxr-bench.mjs";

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

  const permit = { mode: "permit", source_m: [0, 0, 0], destination_m: shift_m };
  const exact = { shift_m, authorization: permit };
  assert.throws(() => selectPlacement({ ...exact, alternatives: [exact] }, [0, 0, 0]),
    /Multiple checked placements/);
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
