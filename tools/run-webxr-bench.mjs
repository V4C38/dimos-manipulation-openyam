// Run an authorized WebXR bench batch using one browser and control session.
import fs from "node:fs";
import { dirname, join, resolve } from "node:path";
import { randomUUID } from "node:crypto";
import { fileURLToPath, pathToFileURL } from "node:url";

const readJson = path => JSON.parse(fs.readFileSync(path, "utf8"));
const vector = value => Array.isArray(value) && value.length === 3 && value.every(Number.isFinite);
const distance = (a, b) => Math.hypot(...a.map((value, axis) => value - b[axis]));
const finiteNumbers = value => value && typeof value === "object" &&
  Object.keys(value).length > 0 && Object.values(value).every(Number.isFinite);
const validBounds = policy => vector(policy.min_m) && vector(policy.max_m) &&
  policy.min_m.every((value, axis) => value <= policy.max_m[axis]);

function validateChoice(choice, id, requiresPermit) {
  if (!vector(choice.shift_m)) throw Error(`Set an XYZ shift_m for ${id}`);
  const policy = choice.authorization;
  if (policy?.mode === "permit") {
    if (!vector(policy.source_m) || !vector(policy.destination_m))
      throw Error(`Set verified source_m and destination_m for ${id}`);
    const tolerance = policy.tolerance_m ?? .002;
    if (!Number.isFinite(tolerance) || tolerance <= 0 ||
        (tolerance > .002 && !validBounds(policy)) ||
        (("min_m" in policy || "max_m" in policy) && !validBounds(policy)))
      throw Error(`Set a positive permit tolerance and verified bounds when exceeding 2 mm for ${id}`);
    validatePlacement(policy, policy.source_m, policy.destination_m);
  } else if (requiresPermit || policy?.mode !== "workspace" || !validBounds(policy)) {
    throw Error(`Set a verified ${requiresPermit ? "permit" : "workspace or permit"} policy for ${id}`);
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
  if (!Array.isArray(input.attempts) || input.attempts.length < 3)
    throw Error("Configure at least three attempts");
  const attemptIds = new Set();
  for (const attempt of input.attempts) {
    if (typeof attempt.id !== "string" || !/^[a-zA-Z0-9_-]+$/.test(attempt.id) ||
        attemptIds.has(attempt.id)) throw Error("Use unique, filesystem-safe attempt IDs");
    attemptIds.add(attempt.id);
    if (typeof attempt.target !== "string" || !attempt.target)
      throw Error(`Set a target regex for ${attempt.id}`);
    new RegExp(attempt.target, "i");
    const alternatives = attempt.alternatives ?? [];
    if (!Array.isArray(alternatives)) throw Error(`Set an alternatives array for ${attempt.id}`);
    for (const choice of [attempt, ...alternatives])
      validateChoice(choice, attempt.id, alternatives.length > 0);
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
      fits.push({ index, choice });
    } catch (error) {
      if (!(attempt.alternatives?.length > 0)) throw error;
    }
  }
  if (fits.length !== 1)
    throw Error(fits.length ? "Multiple checked placements match the fresh detection" :
      "No checked placement matches the fresh detection");
  return fits[0];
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

export function verifiedHome(state, group, joints, now) {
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
  if (age < 0 || age >= .3 || error >= .04 || speed >= .04 ||
      !Number.isFinite(jaws) || !(jaws >= 0 && (jaws > .9 || jaws < .01)) ||
      !["idle", "completed"].includes(state.execution) || state.operation ||
      state.stopped || state.protection?.state !== "normal") return null;
  return {
    ts: now, error_rad: error, speed_rad_s: speed, feedback_age_s: age, jaws,
    execution: state.execution, operation: state.operation, protection: state.protection,
    stopped: state.stopped, joints: observed.joints,
  };
}

async function poll(fn, description, timeout = 20_000) {
  const deadline = performance.now() + timeout;
  while (performance.now() < deadline) {
    const result = await fn();
    if (result) return result;
    await new Promise(resolve => setTimeout(resolve, 125));
  }
  throw Error(`Timed out: ${description}`);
}

async function run(config, execute) {
  const { chromium } = await import("../vendor/dimos-ar/clients/webxr/node_modules/playwright/index.mjs");
  fs.mkdirSync(dirname(config.output), { recursive: true });
  fs.mkdirSync(config.output);
  const batchLog = join(config.output, "batch.jsonl");
  const results = [];
  let prefix = config.output;
  let attemptId;
  const report = entry => {
    const record = { at: Date.now(), ...(attemptId && { attempt_id: attemptId }), ...entry };
    const line = JSON.stringify(record) + "\n";
    fs.appendFileSync(join(prefix, "control.jsonl"), line);
    if (!entry.direction) {
      fs.appendFileSync(batchLog, line);
      process.stdout.write(line);
    }
  };
  const snapshotColor = label => {
    const frame = readJson(config.live_color_file);
    fs.writeFileSync(join(prefix, `${label}.jpg`), Buffer.from(frame.jpeg, "base64"));
  };
  const browser = await chromium.launch({
    headless: true,
    args: ["--ignore-certificate-errors", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
      "--disable-background-timer-throttling", "--disable-renderer-backgrounding"],
  });
  try {
    const context = await browser.newContext({ ignoreHTTPSErrors: true });
    const page = await context.newPage();
    const get = action => page.evaluate(fn => {
      const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
      return (0, eval)(fn)(c);
    }, action.toString());

    let controlCount = 0;
    let controlClosed = false;
    page.on("pageerror", error => console.warn("Browser exception:", error.message));
    page.on("websocket", socket => {
      if (!new URL(socket.url()).pathname.endsWith("/ar")) return;
      controlCount++;
      socket.on("close", () => { controlClosed = true; });
      const tracked = new Set([
        "localization_result", "spatial_scan_result", "spatial_scene", "spatial_intent_request",
        "spatial_intent_result", "spatial_held_object", "spatial_task", "motion_preview",
        "motion_preview_receipt_request",
      ]);
      for (const direction of ["framesent", "framereceived"]) {
        socket.on(direction, ({ payload }) => {
          if (typeof payload !== "string") return;
          for (const line of payload.trim().split("\n")) {
            try {
              const record = JSON.parse(line);
              if (!tracked.has(record.type)) continue;
              delete record.trajectory;
              if (record.type === "spatial_held_object") {
                report({ direction, type: record.type, held: record.held_object?.state });
                continue;
              }
              report({ direction, ...record });
              if (record.type === "motion_preview" && /^[a-zA-Z0-9_-]+$/.test(record.preview_id))
                snapshotColor(`${record.preview_id}-before`);
              if (record.type === "spatial_task" && record.outcome) snapshotColor("terminal");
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
    await poll(() => get(c => c.session.view().connection === "ready"), "AR control socket");
    await get(c => c.ui.nextSetup());
    const origin = await poll(() => get(c => c.ui.setupCompleted && c.session.view().hasTrackingOrigin
                                            && c.originStore.T_map_tracking), "live fiducial localization", 35000);
    report({ type: "localized", origin, execute });
    const home = async () => verifiedHome(
      await get(c => c.session.view().manipulation), config.group, config.home_joints, Date.now() / 1000,
    );
    for (const attempt of config.attempts) {
      attemptId = attempt.id;
      prefix = join(config.output, "attempts", attempt.id);
      fs.mkdirSync(prefix, { recursive: true });
      report({ type: "bench-test", execute });
      const before = await poll(home, "verified home before attempt", 5000);
      fs.writeFileSync(join(prefix, "home-before.json"), JSON.stringify(before) + "\n");

      const prior = Object.fromEntries(await get(c => c.session.spatial.objects.map(
        box => [box.object_id, box.observation_revision],
      )));
      await get(c => c.session.scanObjects());
      const observed = await poll(() => page.evaluate(({ prior, pattern }) => {
        const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client;
        const boxes = c.session.spatial.objects.filter(box =>
          new RegExp(pattern, "i").test(box.label) && box.state === "observed"
        );
        return !c.session.spatial.scanStatus.pending && boxes.length === 1 &&
          boxes[0].observation_revision > (prior[boxes[0].object_id] ?? 0) ? boxes[0] : null;
      }, { prior, pattern: attempt.target }), "one newly detected target", 35_000);
      snapshotColor("fresh-detection");
      report({ type: "observed", source_m: observed.position, revision: observed.observation_revision });
      const { index, choice } = selectPlacement(attempt, observed.position);

      await page.evaluate(id => {
        const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
        if (!c.begin(id)) throw Error("Bounding box refused acquisition");
      }, observed.object_id);
      await poll(() => get(c => c.session.spatial.owns()), "server box lease");
      await page.evaluate(({ observed, shift }) => {
        const c = window.xb.core.scene.children.find(node => node.client?.manipulation).client.session.spatial;
        c.aim({
          position: observed.position.map((value, axis) => value + shift[axis]),
          orientation: observed.orientation,
        });
        c.end(true);
      }, { observed, shift: choice.shift_m });
      const staged = await poll(() => get(c => c.session.spatial.canPlaceAction("preview") &&
        c.session.spatial.draft), "server staged revision");
      report({
        type: "staged", choice: index, destination_m: staged.position,
        target_revision: staged.target_revision,
      });
      validatePlacement(choice.authorization, observed.position, staged.position);

      const requirePermit = choice.authorization.mode === "permit";
      if (!execute || requirePermit || attempt.preview) {
        await get(c => {
          if (!c.session.spatial.previewPlacement()) throw Error("Staged preview did not submit");
        });
        const result = await poll(() => get(c => c.session.spatial.status?.terminal &&
          c.session.spatial.status), "no-motion placement preview", 120_000);
        if (result.tone !== "success") throw Error(result.text);
        report({ type: "preview_complete", status: result.text });
        await page.screenshot({ path: join(prefix, "preview.png") });
      }

      if (execute) {
        const token = requirePermit ? randomUUID() : undefined;
        report({
          type: "ready", policy: choice.authorization.mode, choice: index, token,
          source_m: observed.position, destination_m: staged.position,
          observation_revision: observed.observation_revision, target_revision: staged.target_revision,
        });
        if (requirePermit) {
          const permit = join(prefix, "execute.permit");
          await poll(() => fs.existsSync(permit) && fs.readFileSync(permit, "utf8").trim() === token,
            "operator acceptance of this exact preview", 40_000);
          fs.unlinkSync(permit);
        }
        if (controlCount !== 1 || controlClosed) throw Error("Bench client connection changed");
        await poll(home, "verified home before physical Execute", 5000);
        await page.evaluate(({ observed, staged }) => {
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
        }, { observed, staged });
        const task = await poll(() => get(c => c.session.spatial.task?.outcome && c.session.spatial.task),
          "physical placement task", 220_000);
        results.push({ id: attempt.id, outcome: task.outcome, reason: task.reason, uncertain: task.uncertain });
        report({ type: "attempt_result", task_id: task.task_id, outcome: task.outcome, reason: task.reason });
        if (task.uncertain) throw Error("Task ended with uncertain physical effect");
      } else {
        results.push({ id: attempt.id, outcome: "previewed" });
      }

      const after = await poll(home, "verified home after attempt", 5000);
      fs.writeFileSync(join(prefix, "home-after.json"), JSON.stringify(after) + "\n");
      report({ type: "verified-home", error_rad: after.error_rad, jaws: after.jaws });
      if (controlCount !== 1 || controlClosed) throw Error("Bench client connection changed");
    }
  } catch (error) {
    report({ type: "batch_stopped", reason: error.message });
    throw error;
  } finally {
    fs.writeFileSync(join(config.output, "summary.json"), JSON.stringify({
      planned_attempts: config.attempts.length, execute, results,
    }, null, 2) + "\n");
    await browser.close();
  }
  return results.every(result => result.outcome === (execute ? "completed" : "previewed"));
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
