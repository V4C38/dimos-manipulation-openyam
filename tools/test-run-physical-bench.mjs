import assert from "node:assert/strict";
import fs from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";
import { canShutdownEvidence, nativeSessionIdentity, resetProof } from "./run-physical-bench.mjs";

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
});

test("only fresh explicit WebXR Reset proof authorizes launcher stop", t => {
  const recovered = {
    ts: 100, feedback_age_s: .1, error_rad: .02, speed_rad_s: .01, jaws: .95, execution: "idle",
    protection: { state: "normal" },
  };
  const log = logFixture(t, [
    { type: "verified-home", at: 99000 },
    { type: "shutdown-ready", recovered },
    { type: "runner-exited" },
  ]);
  assert.deepEqual(resetProof(log, 100000), recovered);
  assert.equal(resetProof(log, 102901), null);
  assert.equal(resetProof(log, 99899), null);
  assert.equal(resetProof(logFixture(t, [{ type: "verified-home", recovered }]), 100000), null);
  assert.equal(resetProof(logFixture(t, [{ type: "recovery-reset" }]), 100000), null);
  const stopped = { ...recovered, protection: { state: "paused", reason: "Motor temperature" } };
  assert.equal(resetProof(logFixture(t, [{ type: "recovery-reset", recovered: stopped }]), 100000), null);
  for (const jaws of [undefined, .6243331164606377, 1.1]) {
    const closedJawLog = logFixture(t, [{ type: "shutdown-ready", recovered: { ...recovered, jaws } }]);
    assert.equal(resetProof(closedJawLog, 100000), null);
  }
  const blocked = logFixture(t, [
    { type: "shutdown-ready", recovered },
    { type: "routine-reset-blocked", reason: "No checked supported set-down" },
  ]);
  assert.equal(resetProof(blocked, 100000), null);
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
