// Run an authorized WebXR bench batch using one browser and control session.
import fs from "node:fs";
import { dirname, join, resolve } from "node:path";
import { randomUUID } from "node:crypto";
import { fileURLToPath, pathToFileURL } from "node:url";
import { setTimeout as delay } from "node:timers/promises";

const readJson = path => JSON.parse(fs.readFileSync(path, "utf8"));
const vector = value => Array.isArray(value) && value.length === 3 && value.every(Number.isFinite);
const distance = (a, b) => Math.hypot(...a.map((value, axis) => value - b[axis]));
const finiteNumbers = value => value && typeof value === "object" &&
  Object.keys(value).length > 0 && Object.values(value).every(Number.isFinite);
const validBounds = policy => vector(policy.min_m) && vector(policy.max_m) &&
  policy.min_m.every((value, axis) => value <= policy.max_m[axis]);

function validateChoice(choice, id, mode) {
  if (choice.speed_scale !== undefined && (!choice.displacement ||
      !Number.isFinite(choice.speed_scale) || choice.speed_scale <= 0 || choice.speed_scale > 1))
    throw Error(`Set speed_scale in (0, 1] for the displacement request in ${id}`);
  if (choice.displacement) {
    validateDisplacement(choice.displacement);
    if (choice.shift_m !== undefined || mode !== "workspace")
      throw Error(`Use a workspace policy for the displacement request in ${id}`);
  } else if (!vector(choice.shift_m)) {
    throw Error(`Set an XYZ shift_m for ${id}`);
  }
  const policy = choice.authorization;
  if (policy?.mode !== mode) throw Error(`Use one authorization mode for all choices in ${id}`);
  if ("destination_bounds" in (policy ?? {}) && !validBounds(policy.destination_bounds ?? {}))
    throw Error(`Set verified destination bounds for ${id}`);
  if (policy?.mode === "permit") {
    if (!vector(policy.source_m) || !vector(policy.destination_m))
      throw Error(`Set verified source_m and destination_m for ${id}`);
    const tolerance = policy.tolerance_m ?? .002;
    if (!Number.isFinite(tolerance) || tolerance <= 0 ||
        (tolerance > .002 && !validBounds(policy)) ||
        (("min_m" in policy || "max_m" in policy) && !validBounds(policy)))
      throw Error(`Set a positive permit tolerance and verified bounds when exceeding 2 mm for ${id}`);
    validatePlacement(policy, policy.source_m, policy.destination_m);
  } else if (policy?.mode !== "workspace" || !validBounds(policy)) {
    throw Error(`Set a verified workspace or permit policy for ${id}`);
  }
}

function validateDisplacement({ distance_m, bearing_deg, range_m }) {
  if (!Number.isFinite(distance_m) || distance_m <= 0)
    throw Error("Set a positive distance_m");
  if (bearing_deg !== undefined && !Number.isFinite(bearing_deg))
    throw Error("Set a finite bearing_deg when supplied");
  if (range_m !== undefined && (!Array.isArray(range_m) || range_m.length !== 2 ||
      !range_m.every(Number.isFinite) || !(0 < range_m[0] && range_m[0] <= distance_m &&
      distance_m <= range_m[1])))
    throw Error("Set a positive range_m containing distance_m");
}

function displacementBatchAttempts(batch) {
  const { object, count, distance_m, bearing_deg, range_m, speed_scale, authorization, preview } = batch;
  if (typeof object !== "string" ||
      !/^[\p{L}\p{N}][\p{L}\p{N} _-]{0,63}$/u.test(object) || object !== object.trim())
    throw Error("Set a literal batch object label");
  if (!Number.isSafeInteger(count) || count < 1)
    throw Error("Set a positive batch count");
  const displacement = { distance_m, bearing_deg, range_m };
  validateDisplacement(displacement);
  return Array.from({ length: count }, (_, index) => ({
    id: String(index + 1).padStart(2, "0"), target: `^${object}$`, scan_label: object,
    displacement, speed_scale, authorization, preview,
  }));
}

export function validateConfig(input, base) {
  const required = ["output", "webxr_url", "live_color_file", "camera_pose_file", "group"];
  for (const name of required)
    if (typeof input[name] !== "string" || !input[name]) throw Error(`Set ${name}`);
  const webxr = new URL(input.webxr_url);
  if (webxr.protocol !== "https:" || !["localhost", "127.0.0.1", "[::1]"].includes(webxr.hostname))
    throw Error("Use the bench's loopback HTTPS WebXR URL");
  if (!finiteNumbers(input.home_joints)) throw Error("Provide the calibrated home joints");
  if (input.batch !== undefined && input.attempts !== undefined)
    throw Error("Specify a batch or explicit attempts");
  const { batch, ...config } = input;
  const attempts = batch === undefined ? input.attempts : displacementBatchAttempts(batch);
  if (!Array.isArray(attempts) || attempts.length < 1)
    throw Error("Configure at least one attempt");
  const attemptIds = new Set();
  for (const attempt of attempts) {
    if (typeof attempt.id !== "string" || !/^[a-zA-Z0-9_-]+$/.test(attempt.id) ||
        attemptIds.has(attempt.id)) throw Error("Use unique, filesystem-safe attempt IDs");
    attemptIds.add(attempt.id);
    if (typeof attempt.target !== "string" || !attempt.target)
      throw Error(`Set a target regex for ${attempt.id}`);
    if (attempt.scan_label !== undefined && (typeof attempt.scan_label !== "string" ||
        !/^[\p{L}\p{N}][\p{L}\p{N} _-]{0,63}$/u.test(attempt.scan_label) ||
        attempt.scan_label !== attempt.scan_label.trim() ||
        !new RegExp(attempt.target, "i").test(attempt.scan_label)))
      throw Error(`Set a literal scan_label matching target for ${attempt.id}`);
    if (attempt.initial_try !== undefined && (!Number.isInteger(attempt.initial_try) ||
        attempt.initial_try < 1 || attempt.initial_try > MAX_STEP_TRIES))
      throw Error(`Set initial_try between 1 and ${MAX_STEP_TRIES} for ${attempt.id}`);
    if (attempt.preferred_destination_m !== undefined &&
        (!vector(attempt.preferred_destination_m) || attempt.authorization?.mode !== "workspace"))
      throw Error(`Set a workspace preferred_destination_m for ${attempt.id}`);
    new RegExp(attempt.target, "i");
    const alternatives = attempt.alternatives ?? [];
    if (!Array.isArray(alternatives)) throw Error(`Set an alternatives array for ${attempt.id}`);
    if (alternatives.some(choice => choice.displacement) ||
        (attempt.displacement && (alternatives.length || attempt.preferred_destination_m !== undefined)))
      throw Error(`Supply a single displacement request for ${attempt.id}`);
    for (const choice of [attempt, ...alternatives])
      validateChoice(choice, attempt.id, attempt.authorization?.mode);
  }
  return {
    ...config,
    attempts,
    output: resolve(base, input.output),
    live_color_file: resolve(base, input.live_color_file),
    camera_pose_file: resolve(base, input.camera_pose_file),
  };
}

export function selectPlacement(attempt, source) {
  if (!vector(source)) throw Error("Missing source pose");
  const fits = [];
  for (const [index, choice] of [attempt, ...(attempt.alternatives ?? [])].entries()) {
    const destination = source.map((value, axis) => value + choice.shift_m[axis]);
    try {
      validatePlacement(choice.authorization, source, destination);
      fits.push({ index, choice, destination });
    } catch (error) {
      if (!(attempt.alternatives?.length > 0)) throw error;
    }
  }
  if (attempt.authorization.mode === "workspace" && fits.length) {
    if (attempt.preferred_destination_m) {
      fits.sort((a, b) => distance(a.destination, attempt.preferred_destination_m) -
        distance(b.destination, attempt.preferred_destination_m));
    }
    const { index, choice } = fits[0];
    return { index, choice };
  }
  if (fits.length !== 1)
    throw Error(fits.length ? "Multiple checked placements match the fresh detection" :
      "No checked placement matches the fresh detection");
  const { index, choice } = fits[0];
  return { index, choice };
}

export function requiresAdvisoryPreview(attempt, execute) {
  return !execute || attempt.authorization.mode === "permit" || attempt.preview === true;
}

export function validatePlacement(policy, source, destination) {
  if (!vector(source) || !vector(destination)) throw Error("Missing source or destination pose");
  if (policy.mode === "permit") {
    const tolerance = policy.tolerance_m ?? .002;
    if (distance(source, policy.source_m) > tolerance ||
        distance(destination, policy.destination_m) > tolerance)
      throw Error("Source or destination differs from the verified position");
  }
  const within = (point, bounds) => point.every((value, axis) =>
    value >= bounds.min_m[axis] && value <= bounds.max_m[axis]
  );
  if (validBounds(policy) && (!within(source, policy) || !within(destination, policy)))
    throw Error("Source or destination left the checked workspace");
  if (policy.destination_bounds !== undefined && (
    !validBounds(policy.destination_bounds ?? {}) || !within(destination, policy.destination_bounds)
  )) throw Error("Destination left the checked placement area");
}

export function recordRestSample(history, state, group) {
  const obs = state?.observations?.[group];
  if (!obs || !Number.isFinite(obs.measured_at) || !finiteNumbers(obs.joints) ||
      !finiteNumbers(obs.joint_velocities) || state.operation || state.stopped || state.following ||
      state.following_tail || state.rest_phase === "returning" ||
      !["idle", "completed"].includes(state.execution) ||
      (state.reset_operation && state.reset_operation.stage !== "completed")) {
    history.length = 0;
    return;
  }
  const last = history.at(-1);
  if (last && last.ts === obs.measured_at) return;
  if (last && (obs.measured_at < last.ts || obs.measured_at - last.ts > .1)) history.length = 0;
  history.push({ ts: obs.measured_at, joints: obs.joints, velocities: obs.joint_velocities });
  while (history.length > 2 && obs.measured_at - history[1].ts >= .2) history.shift();
}

export function stationaryRestEvidence(history, measuredAt, joints, speed, notBefore = -Infinity) {
  if (!Array.isArray(history) || history.length < 3 || !finiteNumbers(joints) ||
      history.at(-1)?.ts !== measuredAt || !(history[0]?.ts >= notBefore) ||
      !(measuredAt - history[0].ts >= .2)) return false;
  const names = Object.keys(joints);
  let previous;
  for (const sample of history) {
    if (!Number.isFinite(sample?.ts) || (previous !== undefined &&
        (sample.ts <= previous || sample.ts - previous > .1)) ||
        !finiteNumbers(sample.joints) || !finiteNumbers(sample.velocities) ||
        [sample.joints, sample.velocities].some(values =>
          Object.keys(values).length !== names.length ||
          names.some(name => !Object.hasOwn(values, name)))) return false;
    previous = sample.ts;
  }
  const end = history.at(-1);
  if (Math.max(...names.map(name => Math.abs(end.velocities[name]))) !== speed) return false;
  return names.every(name => {
    const positions = history.map(sample => sample.joints[name]);
    const rates = history.map(sample => sample.velocities[name]);
    return end.joints[name] === joints[name] && Math.max(...positions) - Math.min(...positions) <= .004 &&
      Math.min(...rates) < .04 && Math.max(...rates) > -.04;
  });
}

function settledSample(state, group, names, now, allowThermalDerate, history, notBefore) {
  const observed = state?.observations?.[group];
  if (!observed || !Number.isFinite(observed.measured_at) ||
      !finiteNumbers(observed.joints) || !finiteNumbers(observed.joint_velocities) ||
      Object.keys(observed.joints).length !== names.length ||
      Object.keys(observed.joint_velocities).length !== names.length) return null;
  if (!names.every(name => Object.hasOwn(observed.joints, name) &&
                          Object.hasOwn(observed.joint_velocities, name))) return null;
  const age = now - observed.measured_at;
  const speed = Math.max(...names.map(name => Math.abs(observed.joint_velocities[name])));
  const jaws = observed.gripper;
  const protection = state.protection;
  const thermallyDerated = allowThermalDerate && protection?.state === "derated" &&
    protection.reason === "Motor temperature";
  if (age < 0 || age >= .3 ||
      (speed >= .04 && !stationaryRestEvidence(history, observed.measured_at,
        observed.joints, speed, notBefore)) ||
      !["idle", "completed"].includes(state.execution) || state.operation ||
      (state.reset_operation && state.reset_operation.stage !== "completed") ||
      state.rest_phase === "returning" || state.following || state.following_tail ||
      state.stopped || (protection?.state !== "normal" && !thermallyDerated)) return null;
  return {
    ts: now, speed_rad_s: speed, feedback_age_s: age, jaws,
    ...(speed >= .04 && { stationary_window: history.slice() }),
    execution: state.execution, operation: state.operation, protection: state.protection,
    stopped: state.stopped, joints: observed.joints,
  };
}

export function verifiedHome(state, group, joints, now, allowThermalDerate = false, history, notBefore) {
  const names = Object.keys(joints);
  const pose = settledSample(state, group, names, now, allowThermalDerate, history, notBefore);
  if (!pose) return null;
  const error = positions => Math.max(...names.map(name => Math.abs(positions[name] - joints[name])));
  const error_rad = error(pose.joints);
  return error_rad < .04 && !pose.stationary_window?.some(sample => error(sample.joints) >= .04)
    ? { ...pose, error_rad } : null;
}

export const gripperIsOpen = jaws => Number.isFinite(jaws) && jaws >= .95 && jaws <= 1;

export function verifiedReady(state, group, joints, now, history) {
  if (state?.rest_phase !== "ready") return null;
  const pose = settledSample(state, group, Object.keys(joints), now, false, history);
  return pose && gripperIsOpen(pose.jaws) && freshJawTime(state, group, now) !== null ? pose : null;
}

function freshJawTime(state, group, now, feedbackNotBefore = -Infinity) {
  const measured_at = state.observations?.[group]?.gripper_measured_at;
  return Number.isFinite(measured_at) && measured_at >= feedbackNotBefore &&
    now - measured_at >= 0 && now - measured_at < .3
    ? measured_at : null;
}

export function resetAdmissionAction(state, priority = false) {
  if (priority && state.canReset) return "reset";
  if (state.stopped && state.canResume) return "resume";
  return state.canReset ? "reset" : null;
}

export function nonresumableProtectionReason(state) {
  const protection = state?.protection;
  if (protection?.resumable !== false || !["paused", "fault"].includes(protection.state)) return null;
  return protection.reason || `Controller protection ${protection.state}`;
}

export function verifiedPickupStart(state, group, joints, now, history) {
  const ready = verifiedReady(state, group, joints, now, history);
  if (ready) return { ...ready, position: "ready" };
  const reset = verifiedRoutineHome(state, group, joints, now, false, -Infinity, history);
  return reset && { ...reset, position: "reset" };
}

export function verifiedRoutineHome(state, group, joints, now, allowThermalDerate = false,
  feedbackNotBefore = -Infinity, history) {
  const pose = verifiedHome(state, group, joints, now, allowThermalDerate, history, feedbackNotBefore);
  if (!pose || !gripperIsOpen(pose.jaws)) return null;
  const joint_measured_at = state.observations[group].measured_at;
  const gripper_measured_at = freshJawTime(state, group, now, feedbackNotBefore);
  if (joint_measured_at < feedbackNotBefore || gripper_measured_at === null) return null;
  return { ...pose, joint_measured_at, gripper_measured_at, reset_operation: state.reset_operation };
}

export function motorCooldown(state, group, now, cooling = false) {
  const age = now - state?.observations?.[group]?.measured_at;
  const motors = state?.protection?.motors;
  if (!(age >= 0 && age < .3) || !motors?.length) return null;
  const temperatures = motors.flatMap(motor => [motor.temperature_mos, motor.temperature_rotor]);
  if (!temperatures.every(Number.isFinite)) return null;
  const temperature_c = Math.max(...temperatures);
  const thermalWarning = state.protection.state === "derated" &&
    state.protection.reason === "Motor temperature";
  return { temperature_c, wait: cooling ? temperature_c > 55 : temperature_c >= 62 || thermalWarning };
}

export class PoweredHoldMonitor {
  constructor(group, home) {
    this.group = group;
    this.home = home;
    this.stationarySince = null;
    this.warned = false;
    this.protection = null;
  }

  observe(state, now, report) {
    const protection = state.protection;
    if (protection?.state && protection.state !== this.protection) {
      this.protection = protection.state;
      report({ type: "motor-protection", protection });
    }
    const observed = state.observations?.[this.group];
    const age = now - observed?.measured_at;
    const names = Object.keys(this.home);
    const powered = protection?.motors?.some(motor => motor.enabled);
    const stationaryAway = powered && age >= 0 && age < .3 &&
      names.every(name => Math.abs(observed.joint_velocities?.[name]) < .04) &&
      names.some(name => Math.abs(observed.joints?.[name] - this.home[name]) >= .04);
    if (stationaryAway) {
      this.stationarySince ??= now;
    } else if (age >= 0 && age < .3) {
      this.stationarySince = null;
      this.warned = false;
    }
    // Feedback loss cannot confirm that an observed powered hold ended.
    if (this.stationarySince === null) return;
    if (!this.warned && now - this.stationarySince >= 30) {
      this.warned = true;
      report({ type: "powered-hold-warning", seconds: now - this.stationarySince, protection });
    }
  }
}

export class ResetReceipt {
  observe(direction, record, now) {
    if (this.result && this.result.status !== "blocked") return;
    if (direction === "framereceived" && record.type === "manipulation_state") {
      const operation = record.reset_operation;
      if (this.operationId && operation?.id === this.operationId)
        this.observeOperation(operation, now);
      return;
    }
    if (record.action !== "reset_joints") return;
    if (direction === "framesent" && record.type === "manipulation_request") {
      this.requestId = record.request_id;
      this.sentAt = now;
      return;
    }
    if (direction !== "framereceived" || record.type !== "manipulation_result" ||
        !this.requestId || record.request_id !== this.requestId) return;
    if (record.reset_operation) {
      this.operationId = record.reset_operation.id;
      this.observeOperation(record.reset_operation, now);
    }
    if (!this.result && record.status !== "accepted")
      this.result = { ...record, received_at: now };
  }

  observeOperation(operation, now) {
    if (this.result?.status === "blocked") this.result = undefined;
    if (operation.stage === "completed" || operation.stage === "blocked") {
      this.result = {
        status: operation.stage, message: operation.reason, reset_operation: operation,
        received_at: now,
      };
    }
  }
}

export function interruptible(action, signal) {
  signal.throwIfAborted();
  return new Promise((resolve, reject) => {
    const abort = () => reject(signal.reason);
    signal.addEventListener("abort", abort, { once: true });
    Promise.resolve().then(() => {
      signal.throwIfAborted();
      return action();
    }).then(resolve, reject).finally(() => signal.removeEventListener("abort", abort));
  });
}

export async function poll(fn, description, timeout, signal) {
  const deadline = timeout === null ? null : AbortSignal.timeout(timeout);
  const active = deadline ? AbortSignal.any([signal, deadline]) : signal;
  try {
    while (!active.aborted) {
      const result = await interruptible(fn, active);
      if (result) return result;
      await delay(125, null, { signal: active });
    }
  } catch (error) {
    signal.throwIfAborted();
    if (!deadline?.aborted) throw error;
  }
  signal.throwIfAborted();
  throw Error(`Timed out: ${description}`);
}

function controllerVerification(receipt) {
  return Object.fromEntries(
    ["object_release_verified", "placement_verified", "arm_recovery_verified"]
      .filter(key => typeof receipt[key] === "boolean")
      .map(key => [key, receipt[key]]),
  );
}

export class ExecutionTrace {
  constructor(active, target, motion) {
    this.active = active;
    this.target = target;
    this.queries = new Set();
    this.terminals = new Map();
    this.executingTasks = new Set();
    this.motion = motion;
    this.result = null;
  }

  observeMotion(record, now) {
    const { active, motion } = this;
    if (!motion || active.arm_moved || !this.executingTasks.has(active.task_id) ||
        record.operation || record.stopped || record.following ||
        record.execution !== "executing" || record.execution_phase !== "motion") return null;
    const sample = record.observations?.[motion.group];
    if (!Number.isFinite(sample?.measured_at) || sample.measured_at <= motion.before ||
        now - sample.measured_at < -.1 || now - sample.measured_at >= .3 ||
        !finiteNumbers(sample.joints)) return null;
    const names = Object.keys(motion.home);
    if (!names.every(name => Object.hasOwn(sample.joints, name))) return null;
    const away = Math.max(...names.map(name => Math.abs(sample.joints[name] - motion.home[name])));
    const delta = Math.max(...names.map(name => Math.abs(sample.joints[name] - motion.start[name])));
    // Ignore encoder noise and a reset inside the verified home envelope.
    if (away <= .04 || delta <= .02) return null;
    active.arm_moved = true;
    if (Number.isFinite(active.execute_sent_at)) {
      active.execute_to_first_motion_s = now - active.execute_sent_at;
    }
    return { task_id: active.task_id, operation_id: record.operation_id, measured_at: sample.measured_at,
      joint_delta_rad: delta, home_error_rad: away,
      execute_to_first_motion_s: active.execute_to_first_motion_s };
  }

  observe(direction, record, now) {
    const active = this.active;
    if (direction === "framesent" && record.type === "spatial_intent_request" &&
        Object.entries(this.target).every(([key, value]) => record[key] === value)) {
      if (record.action === "execute" && !active.request_id) {
        active.request_id = record.request_id;
        if (Number.isFinite(now)) active.execute_sent_at = now;
        return true;
      }
      if (record.action === "status") this.queries.add(record.request_id);
    }
    if (direction !== "framereceived" || this.result) return false;
    if (record.type === "spatial_task" && record.phase === "executing" && !record.outcome)
      this.executingTasks.add(record.task_id);
    if (record.type === "spatial_task" && record.outcome) {
      this.terminals.set(record.task_id, record);
      if (record.task_id === active.task_id) this.result = record;
    }
    if (record.type === "spatial_intent_result" &&
        (record.request_id === active.request_id || this.queries.has(record.request_id))) {
      if (record.status === "accepted" && record.task_id) {
        if (active.task_id && active.task_id !== record.task_id) {
          this.result = {
            outcome: "interrupted", uncertain: true,
            reason: "Matched Place receipt changed its task identity",
          };
        } else {
          active.task_id = record.task_id;
          this.result = this.terminals.get(active.task_id) ?? null;
          if (!this.result) return true;
        }
      } else if (record.status !== "accepted" && !active.task_id) {
        this.result = { outcome: "rejected", reason: record.reason || record.status };
      }
    }
    if (!this.result) return false;
    active.outcome = this.result.outcome;
    active.reason = this.result.reason;
    active.uncertain = this.result.uncertain ?? false;
    Object.assign(active, controllerVerification(this.result));
    if (this.result.resting_observation != null)
      active.resting_observation = this.result.resting_observation;
    return true;
  }
}

export async function awaitPhysicalSlot(trace, wait, signal) {
  const active = trace.active;
  const description = "physical placement task";
  let task;
  try {
    task = await wait(() => trace.result, description, 220_000);
  } catch (error) {
    signal.throwIfAborted();
    if (error.message !== `Timed out: ${description}` || !active.request_id) throw error;
    // The effect may still be running. A commanded Reset must retire its
    // native ownership before this batch can advance to an independent slot.
    active.outcome = "interrupted";
    active.reason = error.message;
    active.uncertain = true;
    return { outcome: active.outcome, reason: active.reason };
  }
  if (active.uncertain &&
      (task.outcome === "cancelled" || !active.task_id || task.task_id !== active.task_id))
    throw Error(task.reason || "Place task was cancelled or its identity changed");
  if (active.uncertain && active.outcome === "completed") {
    active.controller_outcome = active.outcome;
    active.outcome = "interrupted";
    active.reason ||= "Place motion outcome uncertain";
  }
  return task;
}

export const MAX_STEP_TRIES = 3;

export function verifyStagedDestination(attempt, requested, staged, correction) {
  if ((attempt.displacement || correction) && (!vector(staged) || distance(staged, requested) > .0001))
    throw new BenchPreflightMiss("Staged destination changed from the checked placement target");
}

export function placementForObservation(attempt, observed, lockedPlacement) {
  if (lockedPlacement) {
    if (lockedPlacement.object_id !== undefined && observed.object_id !== lockedPlacement.object_id)
      throw Error("Checked placement belongs to a different object instance");
    validatePlacement(lockedPlacement.choice.authorization, observed.position, lockedPlacement.target.position);
    return lockedPlacement;
  }
  const { index, choice } = selectPlacement(attempt, observed.position);
  return {
    index,
    choice,
    target: {
      position: observed.position.map((value, axis) => value + choice.shift_m[axis]),
      orientation: observed.orientation,
    },
  };
}

export async function planDisplacementForObservation(attempt, observed, signal, request = fetch) {
  const id = randomUUID();
  const policy = attempt.authorization;
  const destination = policy.destination_bounds;
  const region = policy.mode === "workspace" ? {
    placement_bounds: [
      policy.min_m.map((value, axis) => Math.max(value, destination?.min_m[axis] ?? value)),
      policy.max_m.map((value, axis) => Math.min(value, destination?.max_m[axis] ?? value)),
    ],
    localized_source_position: observed.position,
    localized_source_orientation: observed.orientation,
  } : {};
  const response = await request("http://127.0.0.1:9990/mcp", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    redirect: "error",
    signal: AbortSignal.any([signal, AbortSignal.timeout(180_000)]),
    body: JSON.stringify({
      jsonrpc: "2.0", id, method: "tools/call",
      params: {
        name: "preview_object_displacement",
        arguments: {
          ...attempt.displacement, ...region, object_id: observed.object_id,
          observation_revision: observed.observation_revision,
        },
      },
    }),
  });
  if (!response.ok) throw Error(`Placement preview service returned HTTP ${response.status}`);
  const packet = await response.json();
  if (packet.id !== id || packet.jsonrpc !== "2.0")
    throw Error("Placement preview receipt did not match the request");
  const receipt = packet.result?.structuredContent;
  const evidence = receipt?.metadata;
  if (!evidence || evidence.success !== true)
    throw new BenchPreflightMiss(
      receipt?.message || "Placement preview was rejected",
      vector(evidence?.closest_feasible_m) ? evidence.closest_feasible_m : undefined,
    );
  if (evidence.object_id !== observed.object_id ||
      evidence.observation_revision !== observed.observation_revision)
    throw Error("Source observation changed during displacement preview");

  if (attempt.speed_scale !== undefined && (!Number.isFinite(evidence.speed_scale) ||
      Math.abs(evidence.speed_scale - attempt.speed_scale) > 1e-6))
    throw Error("The running workspace profile does not match the requested arm speed");
  const offset = evidence.object_offset_m;
  const q = observed.orientation;
  if (!vector(offset) || !Array.isArray(q) || q.length !== 4 || !q.every(Number.isFinite) ||
      Math.abs(Math.hypot(...q) - 1) > .001)
    throw Error("Placement preview returned an invalid source-relative pose");
  // Rotate the frozen source-relative offset through the published shared pose.
  const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
  const twice = cross(q, offset).map(value => value * 2);
  const correction = cross(q, twice);
  const shift = offset.map((value, axis) => value + q[3] * twice[axis] + correction[axis]);
  const travel = Math.hypot(...shift.slice(0, 2));
  const [low, high] = attempt.displacement.range_m ??
    [attempt.displacement.distance_m, attempt.displacement.distance_m];
  if (Math.abs(shift[2]) > .001 || travel < low - .0001 || travel > high + .0001)
    throw Error("Checked destination does not match the requested horizontal displacement");
  const bearing = attempt.displacement.bearing_deg;
  if (bearing !== undefined) {
    const workbench = evidence.workbench_offset_m;
    const angle = bearing * Math.PI / 180;
    if (!vector(workbench) ||
        distance(workbench, [travel * Math.cos(angle), travel * Math.sin(angle), 0]) > .0001)
      throw Error("Checked destination does not match the requested workbench bearing");
  }
  const position = observed.position.map((value, axis) => value + shift[axis]);
  validatePlacement(attempt.authorization, observed.position, position);
  return { index: 0, choice: attempt, target: { position, orientation: q } };
}

export function placementVerification(destination, resting, source) {
  if (resting.object_id !== source.object_id ||
      resting.observation_revision <= source.observation_revision) {
    return { verified: false, reason: "Released instance has no fresh resting observation" };
  }
  const horizontalError = Math.hypot(
    resting.position[0] - destination[0], resting.position[1] - destination[1],
  );
  const verticalError = Math.abs(resting.position[2] - destination[2]);
  return {
    verified: horizontalError <= 0.025 && verticalError <= 0.025,
    ...(verticalError > 0.025 && { reason: "Resting object height missed the target support" }),
    object_id: resting.object_id,
    resting_m: resting.position,
    horizontal_error_m: horizontalError,
    vertical_error_m: verticalError,
    observation_revision: resting.observation_revision,
  };
}

export function matchedVerifiedRestingObservation(task, objects, source, pattern, now) {
  const identity = task?.resting_observation;
  if (task?.placement_verified !== true || !identity ||
      identity.object_id !== source.object_id ||
      !Number.isInteger(identity.observation_revision) ||
      identity.observation_revision <= source.observation_revision) return null;
  const matches = objects.filter(box => box.object_id === identity.object_id &&
    box.observation_revision === identity.observation_revision);
  if (matches.length !== 1 || !vector(matches[0].position)) return null;
  return reusableRestingObservation(matches[0], objects, pattern, now);
}

export function reusableRestingObservation(resting, objects, pattern, now) {
  if (!resting) return null;
  const age = now - resting.timestamp;
  if (!(age >= 0 && age <= 1.5)) return null;
  const label = new RegExp(pattern, "i");
  const matches = objects.filter(box => box.state === "observed" && label.test(box.label));
  const current = matches[0];
  return matches.length === 1 && current.object_id === resting.object_id &&
    current.observation_revision === resting.observation_revision ? current : null;
}

export function canCorrectRestingPlacement(placement, destination, policy) {
  if (placement?.verified !== false || policy.mode !== "workspace" ||
      !vector(placement.resting_m)) return false;
  try {
    validatePlacement(policy, placement.resting_m, destination);
    return true;
  } catch {
    return false;
  }
}

export function retryMeasuredPlacement(attempt, tryNumber, lockedPlacement) {
  return attempt.controller_outcome === "completed" && attempt.home_verified &&
    !attempt.uncertain && tryNumber < MAX_STEP_TRIES && canCorrectRestingPlacement(
      attempt.placement, lockedPlacement.target.position, lockedPlacement.choice.authorization,
    );
}

export class BenchPreflightMiss extends Error {
  constructor(reason, closestFeasible) {
    super(reason);
    this.closestFeasible = closestFeasible;
  }
}

export async function retryPreflight(action, reportRetry, signal) {
  for (let attempt = 1; ; attempt++) {
    signal.throwIfAborted();
    try {
      return await action(attempt);
    } catch (error) {
      if (!(error instanceof BenchPreflightMiss) || attempt === MAX_STEP_TRIES) throw error;
      signal.throwIfAborted();
      await reportRetry({ next_try: attempt + 1, reason: error.message });
    }
  }
}

export class ScanReceipt {
  requestId;
  result;

  observe(direction, record) {
    if (record.action !== "scan") return;
    if (direction === "framesent" && record.type === "spatial_scan_request")
      this.requestId ??= record.request_id;
    if (direction === "framereceived" && record.type === "spatial_scan_result" &&
        this.requestId && record.request_id === this.requestId) this.result = record;
  }

  get failure() {
    if (this.result?.status === "failed") return this.result.reason || "Object scan failed";
    if (this.result?.status === "completed" && this.result.count === 0)
      return "Object scan completed with no detections";
    return null;
  }
}

export function selectFreshScanTarget(prior, received, count, pattern, observations) {
  if (!(received.revision > prior.revision) || !Number.isInteger(count) || count < 1)
    return null;
  const fresh = received.objects.filter(box => box.state === "observed" &&
    box.observation_revision > (prior.objects[box.object_id] ?? 0) &&
    (observations === undefined ||
      observations[box.object_id] === box.observation_revision));
  // The scene arrives over the bulk channel, independently of the scan result.
  if (fresh.length !== count) return null;
  const label = new RegExp(pattern, "i");
  const matches = fresh.filter(box => label.test(box.label));
  if (matches.length > 1) throw new BenchPreflightMiss("Object scan matched multiple fresh targets");
  if (!matches.length) throw new BenchPreflightMiss("Fresh scan did not detect the requested target");
  return matches[0];
}

export function verifiedPhysicalAttempt(result) {
  return result?.outcome === "completed" && result.arm_moved === true &&
    (result.ready_verified === true || result.home_verified === true) &&
    result.placement?.verified === true && !result.uncertain;
}

async function run(config, execute, resetOnly) {
  const { chromium } = await import("../vendor/dimos-ar/clients/webxr/node_modules/playwright/index.mjs");
  fs.mkdirSync(dirname(config.output), { recursive: true });
  fs.mkdirSync(config.output);
  const batchLog = join(config.output, "batch.jsonl");
  const attempts = config.attempts.map(({ id }) => ({ id, tries: [] }));
  let active;
  let batchError;
  let stop = new AbortController();
  let interruptReset;
  let resetBlocked = false;
  const interrupt = reason => stop.abort(Error(reason));
  const interrupts = new Map(["SIGINT", "SIGTERM"].map(signal => [
    signal, () => interrupt(`Runner received ${signal}`),
  ]));
  const wait = (fn, description, timeout = 20_000) => poll(fn, description, timeout, stop.signal);
  const checkpoint = () => {
    const path = join(config.output, "summary.json");
    fs.writeFileSync(path + ".tmp", JSON.stringify({
      planned_attempts: config.attempts.length, execute,
      verified_physical_attempts: attempts.filter(slot => verifiedPhysicalAttempt(slot.tries.at(-1))).length,
      physical_runs: attempts.filter(slot => slot.tries.some(attempt => attempt.arm_moved)).length,
      motion_tries: attempts.flatMap(slot => slot.tries).filter(attempt => attempt.arm_moved).length,
      results: attempts.map(slot => ({
        ...slot.tries.at(-1), ...slot,
        outcome: slot.tries.at(-1)?.outcome ?? "not_started",
        arm_moved: slot.tries.some(attempt => attempt.arm_moved),
      })),
      ...(batchError && { reason: batchError }),
    }, null, 2) + "\n");
    fs.renameSync(path + ".tmp", path);
  };
  let prefix = config.output;
  let attemptId;
  let tryNumber;
  const report = entry => {
    const record = { at: Date.now(), ...(attemptId && { attempt_id: attemptId, try_number: tryNumber }), ...entry };
    const line = JSON.stringify(record) + "\n";
    fs.appendFileSync(join(prefix, "control.jsonl"), line);
    if (!entry.direction) {
      fs.appendFileSync(batchLog, line);
      process.stdout.write(line);
    }
  };
  const snapshotColor = (label, frame = readJson(config.live_color_file)) => {
    fs.writeFileSync(join(prefix, `${label}.jpg`), Buffer.from(frame.jpeg, "base64"));
  };
  for (const [signal, handle] of interrupts) process.on(signal, handle);
  let browser;
  let ending = false;
  const holdMonitor = execute ? new PoweredHoldMonitor(config.group, config.home_joints) : null;
  let lastArmState;
  const restSamples = [];
  let observedRestPhase;
  let returningAt;
  let latestReady;
  const holdTimer = holdMonitor && setInterval(() => {
    if (lastArmState) holdMonitor.observe(lastArmState, Date.now() / 1000, report);
  }, 1000);
  checkpoint();
  try {
    report({ type: "runner-started", pid: process.pid, parent_pid: process.ppid });
    browser = await chromium.launch({
      headless: true, handleSIGINT: false, handleSIGTERM: false,
      args: ["--ignore-certificate-errors", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
        "--disable-background-timer-throttling", "--disable-renderer-backgrounding"],
    });
    stop.signal.throwIfAborted();
    browser.on("disconnected", () => {
      if (!ending) interrupt("WebXR browser disconnected");
    });
    const context = await browser.newContext({ ignoreHTTPSErrors: true });
    const page = await context.newPage();
    const get = (action, arg = null) => interruptible(() => page.evaluate(({ fn, arg }) => {
      const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
      return (0, eval)(fn)(c, arg);
    }, { fn: action.toString(), arg }), stop.signal);

    let controlCount = 0;
    let execution;
    let scan;
    let reset;
    page.on("close", () => {
      if (!ending) interrupt("WebXR page closed");
    });
    page.on("pageerror", error => console.warn("Browser exception:", error.message));
    page.on("websocket", socket => {
      if (!new URL(socket.url()).pathname.endsWith("/ar")) return;
      controlCount++;
      if (controlCount !== 1) interrupt("WebXR control socket changed");
      for (const event of ["close", "socketerror"]) {
        socket.on(event, () => {
          if (!ending) interrupt(`WebXR control socket ${event}`);
        });
      }
      const tracked = new Set([
        "localization_result", "spatial_scan_request", "spatial_scan_result", "spatial_scene", "spatial_intent_request",
        "spatial_intent_result", "spatial_held_object", "spatial_task", "motion_preview",
        "motion_preview_receipt_request", "manipulation_request", "manipulation_result",
      ]);
      for (const direction of ["framesent", "framereceived"]) {
        socket.on(direction, ({ payload }) => {
          if (typeof payload !== "string") return;
          for (const line of payload.trim().split("\n")) {
            try {
              const record = JSON.parse(line);
              const now = Date.now() / 1000;
              if (direction === "framereceived" && record.type === "manipulation_state") {
                lastArmState = record;
                recordRestSample(restSamples, record, config.group);
                reset?.observe(direction, record, now);
                holdMonitor?.observe(record, now, report);
                if (execute && observedRestPhase !== record.rest_phase) {
                  observedRestPhase = record.rest_phase;
                  if (observedRestPhase === "returning") returningAt = now;
                  const resetAfter = observedRestPhase === "resting" && returningAt !== undefined
                    ? now - returningAt : undefined;
                  if (observedRestPhase !== "returning") returningAt = undefined;
                  const ready = verifiedReady(record, config.group, config.home_joints, now, restSamples);
                  if (ready) latestReady = ready;
                  report({ type: "rest-phase", rest_phase: observedRestPhase ?? null,
                    measured_at: record.observations?.[config.group]?.measured_at,
                    reset_after_s: resetAfter, motors: record.protection?.motors });
                }
                const motion = execution?.observeMotion(record, now);
                if (motion) {
                  report({ type: "arm-motion-verified", ...motion });
                  checkpoint();
                }
                continue;
              }
              if (!tracked.has(record.type)) continue;
              reset?.observe(direction, record, now);
              scan?.observe(direction, record);
              delete record.trajectory;
              if (record.type === "spatial_held_object") {
                report({ direction, type: record.type, held: record.held_object?.state });
                continue;
              }
              report({ direction, ...record });
              if (execution?.observe(direction, record, now)) {
                checkpoint();
                if (execution.result?.task_id) snapshotColor("terminal");
              }
              if (record.type === "motion_preview" && /^[a-zA-Z0-9_-]+$/.test(record.preview_id))
                snapshotColor(`${record.preview_id}-before`);
            } catch (error) {
              console.warn("Trace/camera:", error.message);
            }
          }
        });
      }
    });
    await page.addInitScript({ path: fileURLToPath(new URL("../vendor/dimos-ar/clients/webxr/node_modules/iwer/build/iwer.js", import.meta.url)) });
    await page.addInitScript(() => {
      const w = window;
      const originalCapture = navigator.mediaDevices.getUserMedia.bind(navigator.mediaDevices);
      const originalPermissionQuery = navigator.permissions.query.bind(navigator.permissions);
      let microphoneGranted = false;
      navigator.permissions.query = async descriptor =>
        descriptor.name === "microphone" ? { state: microphoneGranted ? "granted" : "prompt" }
          : originalPermissionQuery(descriptor);
      navigator.mediaDevices.getUserMedia = async constraints => {
        if (!constraints?.audio || constraints.video) return originalCapture(constraints);
        microphoneGranted = true;
        return { getTracks: () => [{ stop() {} }] };
      };
      w.questDevice = new w.IWER.XRDevice(w.IWER.metaQuest3);
      w.questDevice.primaryInputMode = "controller";
      w.questDevice.installRuntime({ forceInstall: true });
    });
    const cameraUrl = new URL("/__bench_rgbd_live", config.webxr_url).href;
    await page.route(cameraUrl, async route => {
      await route.fulfill({ path: config.live_color_file, contentType: "application/json" });
    });

    const url = new URL(config.webxr_url);
    url.searchParams.set("debug", "1");
    url.searchParams.set("connection", "local");
    await wait(async () => {
      try {
        const response = await context.request.get(url.href, { timeout: 800, maxRedirects: 0 });
        const ready = response.ok();
        await response.dispose();
        return ready;
      } catch {
        return false;
      }
    }, "bench WebXR landing page", 60_000);
    report({ type: "landing-ready" });
    await page.goto(url.href);
    if (new URL(page.url()).origin !== url.origin) throw Error("WebXR left the bench origin");
    await page.selectOption("#hmd", "quest3");
    await page.getByRole("button", { name: "Connect", exact: true }).click();
    const fixedCamera = resetOnly ? null : readJson(config.camera_pose_file);
    await page.evaluate(fixed => {
      // Fixed RealSense optical pose and gravity-aligned bench camera reference.
      const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
      const camera = c.camera;
      camera.samplePose = () => {};
      camera.cameraOptical = () => fixed;
      camera.trackingPosition = () => fixed?.position ?? null;
      camera.availabilityError = () => null;
      camera.start = async () => {};
      camera.stop = () => {};
      camera.previewFrame = () => null;
      camera.requestPermission = async () => {
        if (!fixed) return;
        const response = await fetch("/__bench_rgbd_live", {cache: "no-store"});
        if (!response.ok) throw Error("Bench camera closed");
      };
      camera.capture = async () => {
        if (!fixed) throw Error("Camera capture is unavailable in Reset mode");
        const wire = await (await fetch("/__bench_rgbd_live", {cache: "no-store"})).json();
        const age = Date.now() / 1000 - wire.ts_capture;
        if (Math.abs(age) > 0.75) throw Error("RGB-D frame missed its capture window");
        return { ...wire, ts_capture: c.clock.now() - age, jpeg: Uint8Array.from(atob(wire.jpeg), letter => letter.charCodeAt(0)),
          camera_position: fixed.position, camera_orientation: fixed.orientation };
      };
    }, fixedCamera);
    await page.getByRole("button", { name: "Grant Permissions" }).click();
    await page.getByRole("button", { name: "Enter AR", exact: true }).click();
    await wait(() => get(c => c.session.view().connection === "ready"), "AR control socket");
    const odomReference = await get(c => c.session.view().hello?.odom_reference_id);
    if (config.expected_odom_reference_id !== undefined &&
        config.expected_odom_reference_id !== odomReference) {
      throw Error("WebXR recovery connected to a different native runtime");
    }
    if (typeof odomReference === "string" && odomReference)
      report({ type: "native-session", odom_reference_id: odomReference });
    if (!resetOnly) {
      await get(c => c.ui.nextSetup());
      const origin = await wait(() => get(c => c.ui.setupCompleted && c.session.view().hasTrackingOrigin
                                              && c.originStore.T_map_tracking), "live fiducial localization", 35000);
      report({ type: "localized", origin, execute });
    }
    const readArm = () => get(c => c.session.view().manipulation);
    const home = async (allowThermalDerate = false, feedbackNotBefore) => {
      const state = lastArmState ?? await readArm();
      const now = Date.now() / 1000;
      return execute
        ? verifiedRoutineHome(state, config.group, config.home_joints, now,
            allowThermalDerate, feedbackNotBefore, restSamples)
        : verifiedHome(state, config.group, config.home_joints, now, allowThermalDerate, restSamples);
    };
    const pickupStart = async () => {
      const state = lastArmState ?? await readArm();
      const blocker = nonresumableProtectionReason(state);
      if (execute && blocker) throw Error(blocker);
      return verifiedPickupStart(state, config.group, config.home_joints, Date.now() / 1000, restSamples);
    };
    const waitForAutomaticReturn = () => wait(async () => (await readArm())?.rest_phase !== "returning",
      "backend supported return to settle", 90_000);
    const ensureHome = async (commandReset = false) => {
      const state = execute ? await readArm() : null;
      if (state?.rest_phase === "returning" && !state.priority_reset) await waitForAutomaticReturn();
      const verified = await home(true);
      if (!execute || (verified && !commandReset)) return verified;
      reset = new ResetReceipt();
      try {
        const action = await wait(async () => {
          const state = await get(c => c.manipulation.interaction.snapshot());
          const next = resetAdmissionAction(state, (await readArm())?.priority_reset);
          if (next) return next;
          const reason = nonresumableProtectionReason(await readArm());
          if (reason) {
            resetBlocked = true;
            report({ type: "routine-reset-blocked", reason });
            throw Error(reason);
          }
          return null;
        }, "WebXR Reset or Resume available", 7000);
        if (action === "resume") {
          await get(c => c.manipulation.action("resume"));
          await wait(() => get(c => {
            const state = c.manipulation.interaction.snapshot();
            return !state.stopped && state.canReset;
          }), "WebXR Reset available after Resume", 20_000);
        }
        await get(c => {
          c.manipulation.interaction.setSpeedScale(0.75);
          c.manipulation.action("reset");
        });
        await wait(() => reset.requestId, "WebXR to send Reset", 3000);
        report({ type: "webxr-reset-requested", request_id: reset.requestId });
        let resumed = false;
        const result = await wait(async () => {
          if (reset.operationId && !resumed && reset.result?.status !== "completed") {
            const interaction = await get(c => c.manipulation.interaction.snapshot());
            if (interaction.stopped && interaction.canResume) {
              resumed = true;
              reset.result = undefined;
              await get(c => c.manipulation.action("resume"));
              return null;
            }
          }
          if (resumed && reset.result?.status === "blocked" &&
              await get(c => c.manipulation.interaction.snapshot().stopped)) return null;
          return reset.result;
        }, "WebXR Reset reply", 90_000);
        if (result.status !== "completed") {
          if (result.code === "busy" && (await readArm())?.rest_phase === "returning") {
            await waitForAutomaticReturn();
            const recovered = await home(true);
            if (recovered) return recovered;
          }
          const reason = result.message || result.reason || `WebXR Reset ${result.status}`;
          if (result.status === "blocked" || result.code === "supported_release_blocked") {
            resetBlocked = true;
            report({ type: "routine-reset-blocked", reason, request_id: reset.requestId,
              operation_id: reset.operationId });
          }
          throw Error(reason);
        }
        const reached = await wait(() => home(true, reset.sentAt),
          "fresh Reset feedback with gripper open", 3000);
        report({ type: "reset-settled", request_id: reset.requestId,
          reset_to_settled_s: reached.ts - reset.sentAt, motors: reached.protection.motors });
        if (!resetOnly) {
          try {
            const latest = readJson(config.live_color_file);
            if (latest.ts_capture >= result.received_at) snapshotColor("after-reset-command", latest);
          } catch (error) {
            report({ type: "reset-camera-unavailable", reason: error.message });
          }
        }
        return reached;
      } finally {
        reset = undefined;
      }
    };
    const readyOrReset = async description => {
      try {
        return await wait(pickupStart, description, 1000);
      } catch (error) {
        stop.signal.throwIfAborted();
        if (error.message !== `Timed out: ${description}`) throw error;
        const recovered = await ensureHome(true);
        return { ...recovered, position: "reset" };
      }
    };
    if (execute) interruptReset = async () => {
      let recovered = await home(true);
      if (!recovered) {
        recovered = await ensureHome();
        report({ type: "interruption-reset-completed", error_rad: recovered.error_rad });
      }
      if (active) {
        fs.writeFileSync(join(prefix, "home-after.json"), JSON.stringify(recovered) + "\n");
        active.home_verified = true;
      }
      report({ type: "shutdown-ready", odom_reference_id: odomReference, recovered });
    };
    if (execute) {
      const recovered = await ensureHome();
      if (resetOnly) {
        report({ type: "recovery-reset", odom_reference_id: odomReference, recovered });
        return true;
      }
    }
    const coolAtReset = async () => {
      const current = await wait(() => motorCooldown(lastArmState, config.group, Date.now() / 1000),
        "fresh motor temperatures", 3000);
      report({ type: "thermal-check", temperature_c: current.temperature_c });
      if (!current.wait) return;
      await ensureHome();
      if (!await home(true)) throw Error("Reset feedback unavailable for cooldown");
      report({ type: "thermal-cooldown-started", temperature_c: current.temperature_c });
      const cooled = await wait(async () => {
        const protection = lastArmState?.protection;
        if (["paused", "fault"].includes(protection?.state))
          throw Error(`Controller protection ${protection.state} during cooldown: ${protection.reason}`);
        const reset = await home(true);
        if (!reset) throw Error("Reset position no longer verified during cooldown");
        const sample = motorCooldown(lastArmState, config.group, Date.now() / 1000, true);
        return sample && !sample.wait && reset.protection.state === "normal" ? sample : null;
      }, "motors cooling at reset", null);
      report({ type: "thermal-cooldown-completed", temperature_c: cooled.temperature_c });
    };
    if (execute) await coolAtReset();
    const scanOnce = async (pattern, label, timeout, scanTry, step) => {
      const readScene = () => get(c => ({
        revision: c.session.spatial.scene?.scene_revision ?? -1,
        objects: c.session.spatial.objects,
      }));
      const before = await readScene();
      const prior = {
        revision: before.revision,
        objects: Object.fromEntries(before.objects.map(box => [box.object_id, box.observation_revision])),
      };
      report({ type: "detection-requested", scan_try: scanTry, step, label });
      const receipt = scan = new ScanReceipt();
      try {
        await get((c, targetLabel) => c.session.scanObjects(targetLabel ?? undefined), label ?? null);
        return await wait(async () => {
          if (receipt.failure) throw new BenchPreflightMiss(receipt.failure);
          if (receipt.result?.status !== "completed") return null;
          return selectFreshScanTarget(
            prior, await readScene(), receipt.result.count, pattern, receipt.result.observations,
          );
        }, "one newly detected target", timeout);
      } catch (error) {
        if (error.message === "Timed out: one newly detected target") throw new BenchPreflightMiss(error.message);
        throw error;
      } finally {
        scan = undefined;
      }
    };
    const detect = ({ target, scan_label }, { timeout = 35_000, step = "detection" } = {}) => retryPreflight(
      scanTry => scanOnce(target, scan_label, timeout, scanTry, step),
      retry => report({ type: "step-retry", step, ...retry }),
      stop.signal,
    );
    const stage = async (observed, placement, attempt, correction, stagingTry) => {
      const { index, choice, target } = placement;
      const waitForStage = async (predicate, description, timeout) => {
        try {
          return await wait(predicate, description, timeout);
        } catch (error) {
          if (error.message === `Timed out: ${description}`)
            throw new BenchPreflightMiss(error.message);
          throw error;
        }
      };
      const started = await page.evaluate(({ observed, frame }) => {
        const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
        if (frame) {
          const box = c.objects.find(value => value.object_id === observed.object_id);
          if (!box || box.observation_revision !== observed.observation_revision ||
              c.scene?.shared_frame_id !== frame.shared_frame_id ||
              c.scene?.odom_reference_id !== frame.odom_reference_id ||
              JSON.stringify(box.position) !== JSON.stringify(observed.position) ||
              JSON.stringify(box.orientation) !== JSON.stringify(observed.orientation)) return false;
        }
        return c.begin(observed.object_id);
      }, { observed, frame: placement.frame });
      if (!started) throw new BenchPreflightMiss("Bounding box refused acquisition");
      await waitForStage(() => get(c => c.session.spatial.owns()), "server box lease");
      await page.evaluate(target => {
        const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
        c.aim(target);
        c.end(true);
      }, target);
      const staged = await waitForStage(() => get(c => c.session.spatial.canPlaceAction("preview") &&
        c.session.spatial.draft), "server staged revision");
      report({
        type: "staged", choice: index, destination_m: staged.position, correction,
        target_revision: staged.target_revision, staging_try: stagingTry,
      });
      try {
        validatePlacement(choice.authorization, observed.position, staged.position);
      } catch (error) {
        throw new BenchPreflightMiss(error.message);
      }
      verifyStagedDestination(attempt, target.position, staged.position, correction);

      if (requiresAdvisoryPreview(attempt, execute)) {
        const previewSent = await get(c => c.session.spatial.previewPlacement());
        if (!previewSent) throw new BenchPreflightMiss("Staged preview did not submit");
        const result = await waitForStage(() => get(c => c.session.spatial.status?.terminal &&
          c.session.spatial.status), "no-motion placement preview", 120_000);
        if (result.tone !== "success") throw new BenchPreflightMiss(result.text);
        report({ type: "preview_complete", status: result.text });
        if (!execute) await page.screenshot({ path: join(prefix, "preview.png") });
      }
      return staged;
    };
    let lastResting;
    for (const [attemptIndex, attempt] of config.attempts.entries()) {
      const slot = attempts[attemptIndex];
      let cycleStartedAt;
      let lockedPlacement;
      let correction = false;
      for (tryNumber = attempt.initial_try ?? 1; tryNumber <= MAX_STEP_TRIES; tryNumber++) {
        stop.signal.throwIfAborted();
        attemptId = attempt.id;
        const evidenceId = tryNumber === 1 ? attempt.id : `${attempt.id}.try-${tryNumber}`;
        prefix = join(config.output, "attempts", evidenceId);
        fs.mkdirSync(prefix, { recursive: true });
        active = undefined;
        const before = execute
          ? await readyOrReset("Ready or Reset before attempt")
          : await wait(home, "Reset before preview", 5000);
        active = { evidence_id: evidenceId, try_number: tryNumber, outcome: "started",
          home_verified: false, ready_verified: false, arm_moved: false };
        slot.tries.push(active);
        execution = undefined;
        checkpoint();
        cycleStartedAt ??= performance.now();
        report({ type: "bench-test", execute });
        const beforeFile = before.position === "ready" ? "ready-before.json" : "home-before.json";
        fs.writeFileSync(join(prefix, beforeFile), JSON.stringify(before) + "\n");

        try {
          const carriedObservation = lastResting;
          lastResting = undefined;
          const reused = carriedObservation ? reusableRestingObservation(
            carriedObservation, await get(c => c.session.spatial.objects), attempt.target,
            Date.now() / 1000,
          ) : null;
          if (reused) report({ type: "resting-observation-reused", revision: reused.observation_revision });
          let observed = reused ?? await detect(attempt);
          const recordObservation = () => {
            active.object_id = observed.object_id;
            active.observation_revision = observed.observation_revision;
            snapshotColor("fresh-detection");
            report({
              type: "observed", source_m: observed.position, revision: observed.observation_revision,
              source_orientation: observed.orientation, source_size_m: observed.size,
            });
          };
          recordObservation();
          let placement;
          try {
            if (attempt.displacement && !lockedPlacement) {
              placement = await retryPreflight(async previewTry => {
                if (previewTry > 1) {
                  observed = await detect(attempt, { step: "displacement-detection" });
                  recordObservation();
                }
                const frame = await get(c => {
                  const scene = c.session.spatial.scene;
                  return scene ? {
                    shared_frame_id: scene.shared_frame_id, odom_reference_id: scene.odom_reference_id,
                  } : null;
                });
                if (!frame) throw Error("Shared frame unavailable for distance placement");
                return {
                  ...await planDisplacementForObservation(attempt, observed, stop.signal), frame,
                };
              }, retry => report({ type: "step-retry", step: "displacement-preview", ...retry }), stop.signal);
            } else {
              placement = placementForObservation(attempt, observed, lockedPlacement);
            }
            if (correction && !canCorrectRestingPlacement({ verified: false, resting_m: observed.position },
              placement.target.position, placement.choice.authorization))
              throw Error("Fresh object no longer qualifies for the checked placement correction");
          } catch (error) {
            if (error instanceof BenchPreflightMiss) throw error;
            throw new BenchPreflightMiss(error.message);
          }
          const { index, choice } = placement;
          const staged = await retryPreflight(
            stageTry => stage(observed, placement, attempt, correction, stageTry),
            async retry => {
              report({ type: "step-retry", step: "staging", ...retry });
              await get(c => c.session.spatial.resetPlacement());
            },
            stop.signal,
          );
          lockedPlacement ??= {
            index, choice, object_id: observed.object_id,
            target: { position: staged.position, orientation: staged.orientation },
            frame: placement.frame,
          };
          active.destination_m = lockedPlacement.target.position;
          const requirePermit = choice.authorization.mode === "permit";

          if (execute) {
            const token = requirePermit ? randomUUID() : undefined;
            report({
              type: "ready", policy: choice.authorization.mode, choice: index, token,
              evidence_id: evidenceId,
              source_m: observed.position, destination_m: staged.position,
              observation_revision: observed.observation_revision, target_revision: staged.target_revision,
            });
            if (requirePermit) {
              const permit = join(prefix, "execute.permit");
              await wait(() => fs.existsSync(permit) && fs.readFileSync(permit, "utf8").trim() === token,
                "operator acceptance of this exact preview", 40_000);
              fs.unlinkSync(permit);
            }
            if (controlCount !== 1) throw Error("Bench client connection changed");
            await coolAtReset();
            const dispatchStart = await readyOrReset("Ready or Reset before physical Execute");
            active.execute_start_position = dispatchStart.position;
            execution = new ExecutionTrace(active, {
              object_id: observed.object_id, observation_revision: observed.observation_revision,
              target_revision: staged.target_revision,
            }, {
              group: config.group, home: config.home_joints, start: dispatchStart.joints,
              before: dispatchStart.ts - dispatchStart.feedback_age_s,
            });
            active.outcome = "dispatched";
            checkpoint();
            const blocker = await interruptible(() => page.evaluate(({ observed, staged }) => {
              const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
              const view = c.session.view();
              const state = c.session.collaboration.raw();
              const spatial = c.session.spatial;
              const currentSource = spatial.objects.find(box => box.object_id === observed.object_id);
              if (view.connection !== "ready") return "WebXR disconnected";
              if (!view.hasTrackingOrigin) return "localization lost";
              if (view.manipulation?.stopped !== false) return "arm stopped";
              if (view.manipulation?.protection?.state !== "normal")
                return `motor protection ${view.manipulation?.protection?.state ?? "unavailable"}`;
              if (state?.mode !== "manual" || state.motion_busy || state.authority)
                return "manual motion authority unavailable";
              if (spatial.heldObject) return `payload state ${spatial.heldObject.state}`;
              if (currentSource?.state !== "observed" ||
                  currentSource.observation_revision !== observed.observation_revision)
                return "source observation changed";
              if (spatial.draft?.target_revision !== staged.target_revision ||
                  JSON.stringify(spatial.draft.position) !== JSON.stringify(staged.position))
                return "staged destination changed";
              return spatial.execute() ? null : "Place did not submit";
            }, { observed, staged }), stop.signal);
            if (blocker) {
              execution = undefined;
              report({ type: "dispatch-rejected", reason: blocker });
              throw new BenchPreflightMiss(blocker);
            }
            const task = await awaitPhysicalSlot(execution, wait, stop.signal);
            execution = undefined;
            report({
              type: "attempt_result", request_id: active.request_id, task_id: active.task_id,
              outcome: active.outcome, reason: active.reason, uncertain: active.uncertain, arm_moved: active.arm_moved,
              controller_verification: controllerVerification(task),
            });
            checkpoint();
          } else {
            active.outcome = "previewed";
          }
        } catch (error) {
          if (!(error instanceof BenchPreflightMiss)) throw error;
          active.outcome = "rejected";
          active.reason = error.message;
          if (error.closestFeasible) active.closest_feasible_m = error.closestFeasible;
          report({
            type: "attempt_result", outcome: active.outcome, reason: active.reason, arm_moved: false,
            ...(active.closest_feasible_m && { closest_feasible_m: active.closest_feasible_m }),
          });
        }

        const recordHome = async () => {
          const after = execute ? await ensureHome(active.uncertain === true)
            : await wait(home, "verified Reset after preview", 5000);
          fs.writeFileSync(join(prefix, "home-after.json"), JSON.stringify(after) + "\n");
          active.home_verified = true;
          checkpoint();
          report({ type: "verified-home", error_rad: after.error_rad, jaws: after.jaws });
          if (execute) snapshotColor("after-reset");
        };
        if (execute && active.outcome === "completed") {
          const after = await readyOrReset("settled Ready or Reset after placement");
          if (after.position === "ready") {
            const arrival = latestReady?.ts >= active.execute_sent_at ? latestReady : after;
            active.ready_verified = true;
            active.execute_to_ready_s = arrival.ts - active.execute_sent_at;
            fs.writeFileSync(join(prefix, "ready-after.json"), JSON.stringify(arrival) + "\n");
            report({ type: "verified-ready", jaws: arrival.jaws, motors: arrival.protection.motors,
              execute_to_ready_s: active.execute_to_ready_s });
            snapshotColor("after-ready");
          } else {
            await recordHome();
          }
        } else {
          await recordHome();
        }
        if (active.outcome === "completed") {
          try {
            let resting;
            if (active.placement_verified && active.resting_observation) {
              try {
                resting = await wait(async () => matchedVerifiedRestingObservation(
                  active, await get(c => c.session.spatial.objects), active,
                  attempt.target, Date.now() / 1000,
                ), "verified resting observation", 500);
                report({ type: "backend-resting-observation-reused",
                  revision: resting.observation_revision });
              } catch (error) {
                stop.signal.throwIfAborted();
                if (error.message !== "Timed out: verified resting observation") throw error;
              }
            }
            resting ??= await detect(attempt, { timeout: 8_000, step: "resting-detection" });
            active.placement = placementVerification(lockedPlacement.target.position, resting, active);
            if (active.placement.object_id) lastResting = resting;
          } catch (error) {
            if (!(error instanceof BenchPreflightMiss)) throw error;
            active.placement = { verified: false, reason: error.message };
          }
          report({ type: "placement-verification", ...active.placement });
          if (!active.placement.verified) {
            active.controller_outcome = active.outcome;
            active.outcome = "failed";
            active.reason = active.placement.reason || "Resting position missed the target";
            if (!active.home_verified) await recordHome();
          }
          checkpoint();
        }
        stop.signal.throwIfAborted();
        const retry = retryMeasuredPlacement(active, tryNumber, lockedPlacement);
        if (["failed", "rejected", "interrupted"].includes(active.outcome))
          await get(c => c.session.spatial.resetPlacement());
        if (execute) await coolAtReset();
        if (!retry) break;
        correction = true;
        report({ type: "step-retry", step: "resting-placement", next_try: tryNumber + 1,
          reason: active.reason });
      }
      slot.cycle_s = (performance.now() - cycleStartedAt) / 1000;
      report({ type: "iteration-completed", cycle_s: slot.cycle_s, outcome: active.outcome,
        placement_verified: active.placement?.verified ?? false,
        controller_verification: controllerVerification(active) });
      checkpoint();
    }
    if (execute) {
      await ensureHome();
      const recovered = await wait(() => home(true), "fresh Reset feedback with gripper open at batch end", 3000);
      fs.writeFileSync(join(config.output, "final-reset.json"), JSON.stringify(recovered) + "\n");
      report({ type: "shutdown-ready", odom_reference_id: odomReference, recovered });
    }
  } catch (error) {
    batchError = error.message;
    if (interruptReset && !resetBlocked && browser?.isConnected()) {
      stop = new AbortController();
      try {
        await interruptReset();
      } catch (recoveryError) {
        report({ type: "interruption-reset-failed", reason: recoveryError.message });
      }
    }
    const stationarySince = holdMonitor?.stationarySince;
    if (typeof stationarySince === "number" || (active?.arm_moved && !active.home_verified)) {
      report({ type: "powered-hold-recovery-required",
        ...(typeof stationarySince === "number" && { seconds: Date.now() / 1000 - stationarySince }),
        protection: lastArmState?.protection });
    }
    if (active && ["started", "dispatched"].includes(active.outcome)) {
      active.uncertain = active.outcome === "dispatched";
      active.outcome = "interrupted";
      active.reason = batchError;
    }
    report({
      type: "batch_stopped", reason: batchError,
      request_id: active?.request_id, task_id: active?.task_id,
    });
    throw error;
  } finally {
    ending = true;
    if (holdTimer) clearInterval(holdTimer);
    checkpoint();
    for (const [signal, handle] of interrupts) process.removeListener(signal, handle);
    await browser?.close();
  }
  return attempts.every(slot => {
    const result = slot.tries.at(-1);
    return execute ? verifiedPhysicalAttempt(result) : result?.outcome === "previewed";
  });
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  const [path, flag, ...extra] = process.argv.slice(2);
  if (!path || (flag && !["--execute", "--reset"].includes(flag)) || extra.length) {
    console.error("Usage: node tools/run-webxr-bench.mjs CONFIG.json [--execute|--reset]");
    process.exitCode = 2;
  } else {
    try {
      const config = validateConfig(readJson(path), dirname(resolve(path)));
      if (!await run(config, Boolean(flag), flag === "--reset")) process.exitCode = 1;
    } catch (error) {
      console.error(error.message);
      process.exitCode = 1;
    }
  }
}
