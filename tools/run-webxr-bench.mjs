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
  if (!vector(choice.shift_m)) throw Error(`Set an XYZ shift_m for ${id}`);
  const policy = choice.authorization;
  if (policy?.mode !== mode) throw Error(`Use one authorization mode for all choices in ${id}`);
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

export function validateConfig(input, base) {
  const required = ["output", "webxr_url", "live_color_file", "camera_pose_file", "group"];
  for (const name of required)
    if (typeof input[name] !== "string" || !input[name]) throw Error(`Set ${name}`);
  const webxr = new URL(input.webxr_url);
  if (webxr.protocol !== "https:" || !["localhost", "127.0.0.1", "[::1]"].includes(webxr.hostname))
    throw Error("Use the bench's loopback HTTPS WebXR URL");
  if (!finiteNumbers(input.home_joints)) throw Error("Provide the calibrated home joints");
  if (!Array.isArray(input.attempts) || input.attempts.length < 1)
    throw Error("Configure at least one attempt");
  const attemptIds = new Set();
  for (const attempt of input.attempts) {
    if (typeof attempt.id !== "string" || !/^[a-zA-Z0-9_-]+$/.test(attempt.id) ||
        attemptIds.has(attempt.id)) throw Error("Use unique, filesystem-safe attempt IDs");
    attemptIds.add(attempt.id);
    if (typeof attempt.target !== "string" || !attempt.target)
      throw Error(`Set a target regex for ${attempt.id}`);
    if (attempt.initial_try !== undefined && (!Number.isInteger(attempt.initial_try) ||
        attempt.initial_try < 1 || attempt.initial_try > MAX_TRIES))
      throw Error(`Set initial_try between 1 and ${MAX_TRIES} for ${attempt.id}`);
    if (attempt.preferred_destination_m !== undefined &&
        (!vector(attempt.preferred_destination_m) || attempt.authorization?.mode !== "workspace"))
      throw Error(`Set a workspace preferred_destination_m for ${attempt.id}`);
    new RegExp(attempt.target, "i");
    const alternatives = attempt.alternatives ?? [];
    if (!Array.isArray(alternatives)) throw Error(`Set an alternatives array for ${attempt.id}`);
    for (const choice of [attempt, ...alternatives])
      validateChoice(choice, attempt.id, attempt.authorization?.mode);
  }
  return {
    ...input,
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
  if (validBounds(policy)) {
    const within = point => point.every((value, axis) =>
      value >= policy.min_m[axis] && value <= policy.max_m[axis]
    );
    if (!within(source) || !within(destination)) throw Error("Source or destination left the checked workspace");
  }
}

export function verifiedHome(state, group, joints, now, allowThermalDerate = false) {
  const observed = state?.observations?.[group];
  if (!observed || !Number.isFinite(observed.measured_at) ||
      !finiteNumbers(observed.joints) || !finiteNumbers(observed.joint_velocities) ||
      Object.keys(observed.joints).length !== Object.keys(joints).length ||
      Object.keys(observed.joint_velocities).length !== Object.keys(joints).length) return null;
  const names = Object.keys(joints);
  if (!names.every(name => Object.hasOwn(observed.joints, name) &&
                          Object.hasOwn(observed.joint_velocities, name))) return null;
  const age = now - observed.measured_at;
  const error = Math.max(...names.map(name => Math.abs(observed.joints[name] - joints[name])));
  const speed = Math.max(...names.map(name => Math.abs(observed.joint_velocities[name])));
  const jaws = observed.gripper;
  const protection = state.protection;
  const thermallyDerated = allowThermalDerate && protection?.state === "derated" &&
    protection.reason === "Motor temperature";
  if (age < 0 || age >= .3 || error >= .04 || speed >= .04 ||
      !["idle", "completed"].includes(state.execution) || state.operation ||
      state.stopped || (protection?.state !== "normal" && !thermallyDerated)) return null;
  return {
    ts: now, error_rad: error, speed_rad_s: speed, feedback_age_s: age, jaws,
    execution: state.execution, operation: state.operation, protection: state.protection,
    stopped: state.stopped, joints: observed.joints,
  };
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
    if (record.action !== "reset_joints") return;
    if (direction === "framesent" && record.type === "manipulation_request")
      this.requestId = record.request_id;
    if (direction === "framereceived" && record.type === "manipulation_result" &&
        this.requestId && record.request_id === this.requestId && record.status !== "accepted")
      this.result = { ...record, received_at: now };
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
    return { task_id: active.task_id, operation_id: record.operation_id, measured_at: sample.measured_at,
      joint_delta_rad: delta, home_error_rad: away };
  }

  observe(direction, record) {
    const active = this.active;
    if (direction === "framesent" && record.type === "spatial_intent_request" &&
        Object.entries(this.target).every(([key, value]) => record[key] === value)) {
      if (record.action === "execute" && !active.request_id) {
        active.request_id = record.request_id;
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
    return true;
  }
}

export const MAX_TRIES = 3;

export function retryBenchTry(attempt, tryNumber) {
  return tryNumber < MAX_TRIES && attempt.home_verified &&
    ["failed", "rejected", "interrupted"].includes(attempt.outcome);
}

export function placementForObservation(attempt, observed, lockedPlacement) {
  if (lockedPlacement) {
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

export function placementVerification(destination, resting) {
  const horizontalError = Math.hypot(
    resting.position[0] - destination[0], resting.position[1] - destination[1],
  );
  return {
    verified: horizontalError <= 0.025,
    resting_m: resting.position,
    horizontal_error_m: horizontalError,
    observation_revision: resting.observation_revision,
  };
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

class BenchPreflightMiss extends Error {}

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

async function run(config, execute) {
  const { chromium } = await import("../vendor/dimos-ar/clients/webxr/node_modules/playwright/index.mjs");
  fs.mkdirSync(dirname(config.output), { recursive: true });
  fs.mkdirSync(config.output);
  const batchLog = join(config.output, "batch.jsonl");
  const attempts = config.attempts.map(({ id }) => ({ id, tries: [] }));
  let active;
  let batchError;
  const stop = new AbortController();
  const interrupt = reason => stop.abort(Error(reason));
  const interrupts = new Map(["SIGINT", "SIGTERM"].map(signal => [
    signal, () => interrupt(`Runner received ${signal}`),
  ]));
  const wait = (fn, description, timeout = 20_000) => poll(fn, description, timeout, stop.signal);
  const checkpoint = () => {
    const path = join(config.output, "summary.json");
    fs.writeFileSync(path + ".tmp", JSON.stringify({
      planned_attempts: config.attempts.length, execute,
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
  const holdTimer = holdMonitor && setInterval(() => {
    if (lastArmState) holdMonitor.observe(lastArmState, Date.now() / 1000, report);
  }, 1000);
  checkpoint();
  try {
    report({ type: "runner-started" });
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
    const get = action => interruptible(() => page.evaluate(fn => {
      const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
      return (0, eval)(fn)(c);
    }, action.toString()), stop.signal);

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
              if (direction === "framereceived" && record.type === "manipulation_state") {
                lastArmState = record;
                holdMonitor?.observe(record, Date.now() / 1000, report);
                const motion = execution?.observeMotion(record, Date.now() / 1000);
                if (motion) {
                  report({ type: "arm-motion-verified", ...motion });
                  checkpoint();
                }
                continue;
              }
              if (!tracked.has(record.type)) continue;
              reset?.observe(direction, record, Date.now() / 1000);
              scan?.observe(direction, record);
              delete record.trajectory;
              if (record.type === "spatial_held_object") {
                report({ direction, type: record.type, held: record.held_object?.state });
                continue;
              }
              report({ direction, ...record });
              if (execution?.observe(direction, record)) {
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
    const fixedCamera = readJson(config.camera_pose_file);
    await page.evaluate(fixed => {
      // Fixed RealSense optical pose and gravity-aligned bench camera reference.
      const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
      const camera = c.camera;
      camera.samplePose = () => {};
      camera.cameraOptical = () => fixed;
      camera.trackingPosition = () => fixed.position;
      camera.availabilityError = () => null;
      camera.start = async () => {};
      camera.stop = () => {};
      camera.previewFrame = () => null;
      camera.requestPermission = async () => {
        const response = await fetch("/__bench_rgbd_live", {cache: "no-store"});
        if (!response.ok) throw Error("Bench camera closed");
      };
      camera.capture = async () => {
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
    await get(c => c.ui.nextSetup());
    const origin = await wait(() => get(c => c.ui.setupCompleted && c.session.view().hasTrackingOrigin
                                            && c.originStore.T_map_tracking), "live fiducial localization", 35000);
    report({ type: "localized", origin, execute });
    const home = async (allowThermalDerate = false) => verifiedHome(
      await get(c => c.session.view().manipulation),
      config.group, config.home_joints, Date.now() / 1000, allowThermalDerate,
    );
    const ensureHome = async () => {
      const verified = await home(true);
      if (verified || !execute) return verified;
      reset = new ResetReceipt();
      try {
        await get(c => {
          c.manipulation.interaction.setSpeedScale(0.75);
          c.manipulation.action("reset");
        });
        await wait(() => reset.requestId, "WebXR to send Reset", 3000);
        report({ type: "webxr-reset-requested", request_id: reset.requestId });
        const result = await wait(() => reset.result, "WebXR Reset reply", 60_000);
        if (result.status !== "completed")
          throw Error(result.message || result.reason || `WebXR Reset ${result.status}`);
        const frame = await wait(() => {
          const latest = readJson(config.live_color_file);
          return latest.ts_capture >= result.received_at ? latest : null;
        }, "camera frame after Reset", 3000);
        snapshotColor("after-reset-command", frame);
        return await home(true) ?? { ts: result.received_at, reset_status: result.status };
      } finally {
        reset = undefined;
      }
    };
    if (execute) await ensureHome();
    const coolAtReset = async () => {
      const current = motorCooldown(lastArmState, config.group, Date.now() / 1000);
      report({ type: "thermal-check", temperature_c: current?.temperature_c ?? null });
      if (!current?.wait) return;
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
    const detect = async (pattern, timeout = 35_000) => {
      const prior = Object.fromEntries(await get(c => c.session.spatial.objects.map(
        box => [box.object_id, box.observation_revision],
      )));
      report({ type: "detection-requested" });
      const receipt = scan = new ScanReceipt();
      try {
        await get(c => c.session.scanObjects());
        return await wait(async () => {
          if (receipt.failure) throw new BenchPreflightMiss(receipt.failure);
          if (receipt.result?.status !== "completed") return null;
          const matches = await page.evaluate(({ prior, pattern }) => {
            const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
            return c.session.spatial.objects.filter(box =>
              new RegExp(pattern, "i").test(box.label) && box.state === "observed" &&
              box.observation_revision > (prior[box.object_id] ?? 0)
            );
          }, { prior, pattern });
          if (matches.length > 1) throw new BenchPreflightMiss("Object scan matched multiple fresh targets");
          return matches[0] ?? null;
        }, "one newly detected target", timeout);
      } catch (error) {
        if (error.message === "Timed out: one newly detected target") throw new BenchPreflightMiss(error.message);
        throw error;
      } finally {
        scan = undefined;
      }
    };
    for (const [attemptIndex, attempt] of config.attempts.entries()) {
      const slot = attempts[attemptIndex];
      let lockedPlacement;
      let correction = false;
      for (tryNumber = attempt.initial_try ?? 1; tryNumber <= MAX_TRIES; tryNumber++) {
        stop.signal.throwIfAborted();
        attemptId = attempt.id;
        const evidenceId = tryNumber === 1 ? attempt.id : `${attempt.id}.try-${tryNumber}`;
        prefix = join(config.output, "attempts", evidenceId);
        fs.mkdirSync(prefix, { recursive: true });
        active = undefined;
        const before = await wait(() => home(execute), "reset before attempt", 5000);
        active = { evidence_id: evidenceId, try_number: tryNumber, outcome: "started",
          home_verified: false, arm_moved: false };
        slot.tries.push(active);
        execution = undefined;
        checkpoint();
        report({ type: "bench-test", execute });
        fs.writeFileSync(join(prefix, "home-before.json"), JSON.stringify(before) + "\n");

        try {
          const observed = await detect(attempt.target);
          snapshotColor("fresh-detection");
          report({ type: "observed", source_m: observed.position, revision: observed.observation_revision });
          let placement;
          try {
            placement = placementForObservation(attempt, observed, lockedPlacement);
            if (correction && !canCorrectRestingPlacement({ verified: false, resting_m: observed.position },
              placement.target.position, placement.choice.authorization))
              throw Error("Fresh object no longer qualifies for the checked placement correction");
          } catch (error) {
            throw new BenchPreflightMiss(error.message);
          }
          const { index, choice, target } = placement;

          await page.evaluate(id => {
            const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
            if (!c.begin(id)) throw Error("Bounding box refused acquisition");
          }, observed.object_id);
          await wait(() => get(c => c.session.spatial.owns()), "server box lease");
          await page.evaluate(target => {
            const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
            c.aim(target);
            c.end(true);
          }, target);
          const staged = await wait(() => get(c => c.session.spatial.canPlaceAction("preview") &&
            c.session.spatial.draft), "server staged revision");
          report({
            type: "staged", choice: index, destination_m: staged.position, correction,
            target_revision: staged.target_revision,
          });
          validatePlacement(choice.authorization, observed.position, staged.position);
          if (lockedPlacement && distance(staged.position, target.position) > .0001)
            throw new BenchPreflightMiss("Staged destination changed from the trial target");
          lockedPlacement ??= {
            index, choice, target: { position: staged.position, orientation: staged.orientation },
          };
          active.destination_m = lockedPlacement.target.position;

          const requirePermit = choice.authorization.mode === "permit";
          if (requiresAdvisoryPreview(attempt, execute)) {
            await get(c => {
              if (!c.session.spatial.previewPlacement()) throw Error("Staged preview did not submit");
            });
            const result = await wait(() => get(c => c.session.spatial.status?.terminal &&
              c.session.spatial.status), "no-motion placement preview", 120_000);
            if (result.tone !== "success") throw new BenchPreflightMiss(result.text);
            report({ type: "preview_complete", status: result.text });
            if (!execute) await page.screenshot({ path: join(prefix, "preview.png") });
          }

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
            const dispatchHome = await wait(home, "verified home before physical Execute", 5000);
            execution = new ExecutionTrace(active, {
              object_id: observed.object_id, observation_revision: observed.observation_revision,
              target_revision: staged.target_revision,
            }, {
              group: config.group, home: config.home_joints, start: dispatchHome.joints,
              before: dispatchHome.ts - dispatchHome.feedback_age_s,
            });
            active.outcome = "dispatched";
            checkpoint();
            await interruptible(() => page.evaluate(({ observed, staged }) => {
              const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
              const view = c.session.view();
              const state = c.session.collaboration.raw();
              const spatial = c.session.spatial;
              const currentSource = spatial.objects.find(box => box.object_id === observed.object_id);
              if (view.connection !== "ready" || !view.hasTrackingOrigin ||
                  view.manipulation?.stopped !== false || view.manipulation?.protection?.state !== "normal" ||
                  state?.mode !== "manual" || state?.motion_busy || state?.authority || spatial.heldObject ||
                  currentSource?.state !== "observed" ||
                  currentSource.observation_revision !== observed.observation_revision ||
                  spatial.draft?.target_revision !== staged.target_revision ||
                  JSON.stringify(spatial.draft.position) !== JSON.stringify(staged.position))
                throw Error("Arm, localization or staged target changed before physical Execute");
              if (!spatial.execute()) throw Error("Staged Execute did not submit");
            }, { observed, staged }), stop.signal);
            const task = await wait(() => execution.result, "physical placement task", 220_000);
            execution = undefined;
            report({
              type: "attempt_result", request_id: active.request_id, task_id: active.task_id,
              outcome: task.outcome, reason: task.reason, uncertain: active.uncertain, arm_moved: active.arm_moved,
            });
          } else {
            active.outcome = "previewed";
          }
        } catch (error) {
          if (!(error instanceof BenchPreflightMiss)) throw error;
          active.outcome = "rejected";
          active.reason = error.message;
          report({ type: "attempt_result", outcome: active.outcome, reason: active.reason, arm_moved: false });
        }

        const after = execute ? await ensureHome() : await wait(home, "verified home after attempt", 5000);
        fs.writeFileSync(join(prefix, "home-after.json"), JSON.stringify(after) + "\n");
        active.home_verified = true;
        checkpoint();
        report({ type: "verified-home", error_rad: after.error_rad, jaws: after.jaws });
        if (execute) snapshotColor("after-reset");
        if (active.outcome === "completed") {
          try {
            const resting = await detect(attempt.target, 8_000);
            active.placement = placementVerification(lockedPlacement.target.position, resting);
          } catch (error) {
            if (!(error instanceof BenchPreflightMiss)) throw error;
            active.placement = { verified: false, reason: error.message };
          }
          report({ type: "placement-verification", ...active.placement });
          if (tryNumber < MAX_TRIES && canCorrectRestingPlacement(active.placement,
            lockedPlacement.target.position, lockedPlacement.choice.authorization)) {
            active.controller_outcome = active.outcome;
            active.outcome = "failed";
            active.reason = "Resting position missed the target";
            correction = true;
          }
          checkpoint();
        }
        stop.signal.throwIfAborted();
        const retry = retryBenchTry(active, tryNumber);
        if (["failed", "rejected", "interrupted"].includes(active.outcome))
          await get(c => c.session.spatial.resetPlacement());
        if (execute) await coolAtReset();
        if (!retry) break;
        report({ type: "retry", next_try: tryNumber + 1, arm_moved: active.arm_moved, reason: active.reason });
      }
    }
  } catch (error) {
    batchError = error.message;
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
    return execute ? result?.outcome === "completed" && result.home_verified &&
        result.arm_moved && result.placement?.verified
      : result?.outcome === "previewed";
  });
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  const [path, flag, ...extra] = process.argv.slice(2);
  if (!path || (flag && flag !== "--execute") || extra.length) {
    console.error("Usage: node tools/run-webxr-bench.mjs CONFIG.json [--execute]");
    process.exitCode = 2;
  } else {
    try {
      const config = validateConfig(readJson(path), dirname(resolve(path)));
      if (!await run(config, flag === "--execute")) process.exitCode = 1;
    } catch (error) {
      console.error(error.message);
      process.exitCode = 1;
    }
  }
}
