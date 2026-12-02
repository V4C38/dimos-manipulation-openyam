import assert from "node:assert/strict";
import fs from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";
import {
  canShutdownEvidence, launcherLossRecoveryTarget, nativeSessionIdentity, resetProof,
} from "./run-physical-bench.mjs";

import { recordRestSample, verifiedRoutineHome } from "./run-webxr-bench.mjs";

function logFixture(t, lines) {
  const directory = fs.mkdtempSync(join(tmpdir(), "openyam-supervisor-"));
  t.after(() => fs.rmSync(directory, { recursive: true }));
  const path = join(directory, "events.jsonl");
  fs.writeFileSync(path, lines.map(line => JSON.stringify(line)).join("\n"));
  return path;
}

test("launcher-loss recovery requires one previously observed native session", t => {
  const identity = odom_reference_id => ({ type: "native-session", odom_reference_id });
  assert.equal(nativeSessionIdentity(logFixture(t, [{type: "runner-started"}])), null);
  assert.equal(nativeSessionIdentity(logFixture(t, [identity("")])), null);
  assert.equal(nativeSessionIdentity(logFixture(t, [identity("original"), identity("replacement")])), null);
  assert.equal(nativeSessionIdentity(logFixture(t, [identity("original"), identity("original")])), "original");
  assert.equal(launcherLossRecoveryTarget(null, logFixture(t, [identity("original")])), null);
  assert.equal(launcherLossRecoveryTarget("https://localhost:5173/", logFixture(t, [])), null);
  assert.deepEqual(launcherLossRecoveryTarget("https://localhost:5173/", logFixture(t, [identity("original")])), {
    webxrUrl: "https://localhost:5173/", expectedOdom: "original",
  });
});

test("only fresh explicit WebXR Reset proof authorizes launcher stop", t => {
  const identity = { type: "native-session", odom_reference_id: "original" };
  const ready = recovered => ({ type: "shutdown-ready", odom_reference_id: "original", recovered });
  const recovered = {
    ts: 100, feedback_age_s: .1, error_rad: .02, speed_rad_s: .01, jaws: .95, execution: "idle",
    joint_measured_at: 99.9, gripper_measured_at: 99.92,
    protection: { state: "normal" },
  };
  const log = logFixture(t, [
    identity,
    { type: "verified-home", at: 99000 },
    ready(recovered),
    { type: "runner-exited" },
  ]);
  assert.deepEqual(resetProof(log, 100000), { ...recovered, odom_reference_id: "original" });
  assert.equal(resetProof(log, 100000, "replacement"), null);
  assert.equal(resetProof(logFixture(t, [
    identity, { ...ready(recovered), odom_reference_id: "replacement" },
  ]), 100000), null);
  assert.equal(resetProof(log, 102901), null);
  assert.equal(resetProof(log, 99899), null);
  assert.equal(resetProof(logFixture(t, [identity, { type: "verified-home", recovered }]), 100000), null);
  assert.equal(resetProof(logFixture(t, [identity, ready(undefined)]), 100000), null);
  for (const patch of [
    { protection: { state: "paused", reason: "Motor temperature" } },
    { gripper_measured_at: undefined }, { gripper_measured_at: 99.5 }, { joint_measured_at: 99.5 },
    { reset_operation: { stage: "blocked" } },
  ]) {
    assert.equal(resetProof(logFixture(t, [identity, ready({ ...recovered, ...patch })]), 100000), null);
  }
  for (const jaws of [undefined, .6243331164606377, 1.1]) {
    const closedJawLog = logFixture(t, [identity, ready({ ...recovered, jaws })]);
    assert.equal(resetProof(closedJawLog, 100000), null);
  }
  const blocked = logFixture(t, [
    identity, ready(recovered),
    { type: "routine-reset-blocked", reason: "No checked supported set-down" },
  ]);
  assert.equal(resetProof(blocked, 100000), null);
});

test("WebXR and supervisor corroborate noisy wrist velocity with continuous encoder travel", t => {
  const identity = { type: "native-session", odom_reference_id: "original" };
  const expected = { j6: 0 };
  const base = { execution: "idle", protection: { state: "normal" } };
  function proof(positions, rates, stamps) {
    const history = [];
    let state;
    for (let i = 0; i < stamps.length; i++) {
      const observed = { measured_at: stamps[i], gripper_measured_at: stamps[i], gripper: 1,
        joints: { j6: positions[i] }, joint_velocities: { j6: rates[i] } };
      state = { ...base, observations: { arm: observed } };
      recordRestSample(history, state, "arm");
    }
    const now = stamps.at(-1) + .01;
    return verifiedRoutineHome(state, "arm", expected, now, false, -Infinity, history);
  }
  const stamps = [10, 10.05, 10.1, 10.15, 10.21];
  const positions = [.00858, .01087, .00858, .01087, .00858];
  const rates = [-.21245, .22711, -.1832, .22711, -.21245];
  const supported = proof(positions, rates, stamps);
  assert(supported);
  const stop = recovered => resetProof(logFixture(t, [
    identity, { type: "shutdown-ready", odom_reference_id: "original", recovered },
  ]), 10220);
  assert(stop(supported));
  assert.equal(stop({ ...supported, stationary_window: undefined }), null);
  assert.equal(stop({ ...supported, joints: { j6: 0 } }), null);
  assert.equal(stop({ ...supported, speed_rad_s: .4 }), null);
  assert.equal(proof(positions.map((p, i) => p + .003 * i), rates, stamps), null);
  assert.equal(proof(positions, rates.map(() => .2), stamps), null);
  assert.equal(proof(positions, rates, [10, 10, 10, 10.15, 10.21]), null);
  assert.equal(proof(positions, rates, [10, 10.05, 10.1, 10.3, 10.35]), null);
  assert.equal(proof(positions.map(p => p + .1), rates, stamps), null);
  assert.equal(proof([.042, .041, .04, .0395, .039], rates, stamps), null);
});

test("CAN shutdown evidence lists missing motor IDs", t => {
  const monitoring = { event: "monitoring", expected_motor_ids: [1, 2, 8] };
  const disabled = (motor_id, at = 2) => ({ event: "disable_command", motor_id, at });
  const partial = logFixture(t, [monitoring, disabled(8, 1), disabled(2), disabled(2), disabled(1)]);
  assert.deepEqual(canShutdownEvidence(partial, 1.5), {
    observed: [1, 2], missing: [8], verified: false,
  });
  const verified = logFixture(t, [monitoring, disabled(1), disabled(8), disabled(2)]);
  assert.deepEqual(canShutdownEvidence(verified), {
    observed: [1, 2, 8], missing: [], verified: true,
  });
});
