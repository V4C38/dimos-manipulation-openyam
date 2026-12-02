// Supervise a calibrated physical batch through an existing browser launcher.
import { spawn } from "node:child_process";
import fs from "node:fs";
import { dirname, join, relative, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";
import { setTimeout as delay } from "node:timers/promises";
import { gripperIsOpen, validateConfig } from "./run-webxr-bench.mjs";

const root = fileURLToPath(new URL("..", import.meta.url));
const runnerTool = join(root, "tools/run-webxr-bench.mjs");
const launcherBlueprint = "openyam_intent";
const resetProofMaxAgeMs = 3000;
const readJson = path => JSON.parse(fs.readFileSync(path, "utf8"));
const writeJson = (path, value) => fs.writeFileSync(path, JSON.stringify(value, null, 2) + "\n");

function records(path) {
  if (!fs.existsSync(path)) return [];
  return fs.readFileSync(path, "utf8").split("\n").flatMap(line => {
    try { return [JSON.parse(line)]; } catch { return []; }
  });
}

export function nativeSessionIdentity(path) {
  const identities = new Set(records(path).filter(record => record.type === "native-session")
    .map(record => record.odom_reference_id));
  if (identities.size !== 1) return null;
  const [identity] = identities;
  return typeof identity === "string" && identity ? identity : null;
}

export function resetProof(path, now = Date.now()) {
  const entry = records(path).findLast(record =>
    ["shutdown-ready", "recovery-reset", "routine-reset-blocked"].includes(record.type));
  if (entry?.type === "routine-reset-blocked") return null;
  const data = entry?.recovered;
  if (!Number.isFinite(data?.ts) || !Number.isFinite(data.feedback_age_s) ||
      data.feedback_age_s < 0 || data.feedback_age_s >= .3 ||
      !Number.isFinite(data.error_rad) || data.error_rad < 0 || data.error_rad >= .04 ||
      !Number.isFinite(data.speed_rad_s) || data.speed_rad_s < 0 || data.speed_rad_s >= .04 ||
      !gripperIsOpen(data.jaws) ||
      data.stopped || data.operation ||
      !["idle", "completed"].includes(data.execution)) return null;
  const protection = data.protection;
  const thermallyDerated = protection?.state === "derated" && protection.reason === "Motor temperature";
  if (protection?.state !== "normal" && !thermallyDerated) return null;
  const age = now - (data.ts - data.feedback_age_s) * 1000;
  return age >= 0 && age <= resetProofMaxAgeMs ? data : null;
}

export function canShutdownEvidence(path, notBefore = 0) {
  const logs = records(path);
  const expected = logs.find(row => row.event === "monitoring")?.expected_motor_ids ?? [];
  const observed = [...new Set(logs.filter(row =>
    row.event === "disable_command" && row.at >= notBefore)
    .map(row => row.motor_id))].sort((a, b) => a - b);
  const missing = expected.filter(id => !observed.includes(id));
  return { observed, missing, verified: expected.length > 0 && missing.length === 0 };
}

function startProcess(command, args, log, detached = true) {
  const fd = fs.openSync(log, "wx");
  let child;
  try {
    child = spawn(command, args, { cwd: root, detached, stdio: ["ignore", fd, fd] });
  } finally {
    fs.closeSync(fd);
  }
  const handle = { child, result: null };
  handle.done = new Promise(done => {
    const finish = result => {
      handle.result = result;
      done(result);
    };
    child.once("error", error => finish({ error: error.message }));
    child.once("exit", (code, signal) => finish({ code, signal }));
  });
  return handle;
}

async function waitFor(probe, label, timeoutMs, check = () => {}) {
  const deadline = Date.now() + timeoutMs;
  do {
    check();
    const result = await probe();
    if (result) return result;
    await delay(250);
  } while (Date.now() < deadline);
  throw Error(`Timed out waiting for ${label}`);
}

class LauncherStatusUnavailable extends Error {}

async function runPhysicalBench(inputPath, launcherUrl) {
  const input = resolve(inputPath);
  const directory = dirname(input);
  const config = validateConfig({ webxr_url: "https://localhost/", ...readJson(input) }, directory);
  const canInterface = process.env.OPENYAM_BENCH_CAN_INTERFACE || "can0";
  const python = process.env.OPENYAM_BENCH_PYTHON || join(root, ".venv-integration/bin/python");
  const launcher = new URL(launcherUrl);
  if (!["http:", "https:"].includes(launcher.protocol) ||
      !["localhost", "127.0.0.1", "[::1]"].includes(launcher.hostname))
    throw Error("Use the existing local browser launcher");
  const localOutput = relative(directory, config.output);
  if (!localOutput || localOutput.startsWith("..") || fs.existsSync(config.output))
    throw Error("Use a new runner output directory inside the run folder");
  if (!fs.existsSync(config.camera_pose_file))
    throw Error("Prepare the calibrated camera pose before starting the bench supervisor");

  const { chromium } = await import("../vendor/dimos-ar/clients/webxr/node_modules/playwright/index.mjs");
  const eventLog = join(directory, "supervisor.jsonl");
  fs.closeSync(fs.openSync(eventLog, "wx"));
  const report = (type, fields = {}) => {
    const line = JSON.stringify({ at: Date.now(), type, ...fields }) + "\n";
    fs.appendFileSync(eventLog, line);
    process.stdout.write(line);
  };
  const canLog = join(directory, "can-stop.jsonl");
  const rgbdDir = join(directory, "rgbd");
  const runnerConfigPath = join(directory, "resolved-config.json");
  const runnerLog = join(directory, "runner.log");
  let observer, camera, runner, browser, page;
  let ownedSession, batchStatus;
  let startClickAt, startRequestedAt;
  let startRejected = false;
  let launcherInactive = false;
  let stopStarted = false;
  let shutdown = false;
  let interrupted, failure;
  const eventsStop = new AbortController();
  const services = new Map(["SIGINT", "SIGTERM"].map(signal => [signal, () => {
    if (interrupted) return;
    interrupted = signal;
    report("supervisor-interrupted", { signal });
    if (runner && !runner.result) runner.child.kill(signal);
  }]));
  const checkInterrupted = () => {
    if (interrupted) throw Error(`Supervisor received ${interrupted}`);
  };
  const json = async (path, timeoutMs = 3000) => {
    const response = await fetch(new URL(path, launcher), { signal: AbortSignal.timeout(timeoutMs) });
    if (!response.ok) throw Error(`Launcher GET ${path} returned HTTP ${response.status}`);
    return response.json();
  };
  const status = async () => {
    try {
      return await json("/api/status");
    } catch (error) {
      throw new LauncherStatusUnavailable(error.message, { cause: error });
    }
  };
  const readyState = state => ["ready", "idle", "stopped"].includes(state.phase);
  const owned = state => state.phase === "running" && state.blueprint === launcherBlueprint &&
    state.running_since_ms === ownedSession?.running_since_ms;
  const clickLauncher = async (control, action) => {
    const button = page.locator(control);
    const reply = page.waitForResponse(response => {
      const request = response.request();
      const url = new URL(request.url());
      return url.origin === launcher.origin && url.pathname === `/api/armodule/${action}` &&
        request.method() === "POST";
    }, { timeout: 35_000 });
    // Let both waits settle even when the button or response fails.
    const [response, clicked] = await Promise.allSettled([
      reply,
      button.click({ timeout: action === "stop" ? 1500 : 15000 }),
    ]);
    if (response.status === "rejected") throw response.reason;
    if (clicked.status === "rejected") throw clicked.reason;
    if (action === "start") startRejected = !response.value.ok();
    const data = await response.value.json();
    writeJson(join(directory, `launcher-${action}.json`), data);
    if (!response.value.ok())
      throw Error(`Launcher ${action} returned HTTP ${response.value.status()} ${JSON.stringify(data)}`);
    return data;
  };
  const captureLauncherEvents = async () => {
    const file = fs.openSync(join(directory, "launcher-events.sse"), "wx");
    try {
      const response = await fetch(new URL("/api/events", launcher), { signal: eventsStop.signal });
      if (!response.ok) throw Error(`HTTP ${response.status}`);
      for await (const chunk of response.body) fs.writeSync(file, chunk);
    } catch (error) {
      if (!eventsStop.signal.aborted) report("launcher-events-unavailable", { reason: error.message });
    } finally { fs.closeSync(file); }
  };
  let eventCapture;
  for (const [signal, handler] of services) process.on(signal, handler);
  report("supervisor-started", { pid: process.pid, config: input, launcher: launcher.href, can: canInterface });
  try {
    const beforeStart = await status();
    if (!readyState(beforeStart)) throw Error(`Launcher must be idle. Current phase ${beforeStart.phase}`);
    const discovery = await json("/api/discovery?robot=openyam", 10000);
    const device = discovery.devices.find(item => item.address === canInterface);
    if (!device) throw Error(`Launcher did not discover SocketCAN interface ${canInterface}`);
    eventCapture = captureLauncherEvents();
    observer = startProcess(python, [
      join(root, "tools/capture-openyam-can-stop.py"),
      "--interface", canInterface, "--output", canLog,
    ], join(directory, "can-observer.log"));
    camera = startProcess(python, [
      join(root, "tools/capture-openyam-rgbd.py"),
      "--live-color", config.live_color_file, "--rgbd", rgbdDir,
    ], join(directory, "capture.log"));
    report("capture-started", { can_pid: observer.child.pid, camera_pid: camera.child.pid });
    const checkCaptures = () => {
      checkInterrupted();
      if (observer.result || camera.result) throw Error("Passive evidence recorder exited");
    };
    await waitFor(() => records(canLog).some(row => row.event === "monitoring"),
      "passive CAN observer", 5000, checkCaptures);
    browser = await chromium.launch();
    page = await browser.newPage();
    page.on("pageerror", error => report("launcher-browser-error", { reason: error.message }));
    page.on("request", request => {
      const url = new URL(request.url());
      if (url.origin === launcher.origin && url.pathname === "/api/armodule/start" &&
          request.method() === "POST") startRequestedAt = startClickAt;
    });
    await page.goto(launcher.href, { waitUntil: "domcontentloaded" });
    await page.locator(`#blueprintSelect option[value=${launcherBlueprint}]`).waitFor({ state: "attached" });
    await page.locator("#blueprintSelect").selectOption(launcherBlueprint);
    const source = `device:${device.id}`;
    await page.locator("#robotSource").selectOption(source, { timeout: 10000 });
    checkCaptures();
    if (!readyState(await status())) throw Error("Launcher became busy before startup");
    checkCaptures();
    report("launcher-start-requested", { blueprint: launcherBlueprint, source });
    startClickAt = Date.now();
    await clickLauncher("#startBtn", "start");
    ownedSession = await waitFor(async () => {
      const state = await status();
      if (state.phase === "error") throw Error(state.error || "Launcher reported a startup error");
      return state.phase === "running" && state.blueprint === launcherBlueprint &&
        state.running_since_ms >= startRequestedAt ? state : null;
    }, "launcher-managed blueprint", 90_000, checkCaptures);
    const webxr = await waitFor(async () => {
      const state = await status();
      if (!owned(state)) throw Error("Launcher session changed during startup");
      if (state.webxr_phase === "error") throw Error(state.webxr_error || "WebXR startup failed");
      return state.webxr_local_url ? state : null;
    }, "launcher-managed WebXR", 90_000, checkCaptures);
    writeJson(join(directory, "launcher-running.json"), webxr);
    config.webxr_url = webxr.webxr_local_url;
    validateConfig(config, directory);
    writeJson(runnerConfigPath, config);
    await waitFor(() => {
      if (!fs.existsSync(config.live_color_file)) return null;
      const age = Date.now() / 1000 - readJson(config.live_color_file).ts_capture;
      return Number.isFinite(age) && age >= 0 && age < .75;
    }, "fresh synchronized bench camera frame", 20_000, checkCaptures);
    checkCaptures();
    runner = startProcess(process.execPath, [runnerTool, runnerConfigPath, "--execute"], runnerLog);
    report("runner-started", { pid: runner.child.pid });
    const exited = await Promise.race([
      runner.done.then(result => ({ owner: "runner", result })),
      observer.done.then(result => ({ owner: "can-observer", result })),
      camera.done.then(result => ({ owner: "camera-recorder", result })),
    ]);
    if (exited.owner !== "runner") {
      failure = Error(`${exited.owner} exited during the batch`);
      report("evidence-recorder-exited", exited);
      if (!runner.result) runner.child.kill("SIGTERM");
    }
    batchStatus = await runner.done;
    report("runner-exited", batchStatus);
  } catch (error) {
    failure = error;
    report("supervisor-failure", { reason: error.message });
  }

  const recover = async (webxrUrl, expectedOdom, name = "recovery") => {
    const recoveryConfig = join(directory, `${name}-config.json`);
    const recoveryLog = join(directory, `${name}.log`);
    writeJson(recoveryConfig, {
      ...config, output: join(directory, name), webxr_url: webxrUrl,
      ...(expectedOdom && { expected_odom_reference_id: expectedOdom }),
    });
    const recovery = startProcess(process.execPath, [runnerTool, recoveryConfig, "--reset"], recoveryLog);
    report("webxr-recovery-started", { pid: recovery.child.pid, expected_odom_reference_id: expectedOdom });
    const result = await recovery.done;
    return result.code === 0 ? resetProof(recoveryLog) : null;
  };
  const attemptedStart = startRequestedAt !== undefined && !startRejected;
  try {
    if (attemptedStart) {
      const state = await waitFor(async () => {
        const current = await status();
        return current.phase !== "starting" ? current : null;
      }, "launcher startup to settle", 45_000);
      if (readyState(state) || state.phase === "error") {
        launcherInactive = true;
        report("launcher-inactive", { phase: state.phase });
      } else {
        if (!ownedSession && state.running_since_ms >= startRequestedAt &&
            state.blueprint === launcherBlueprint) ownedSession = state;
        if (!owned(state)) throw Error("Launcher is not running this supervisor's blueprint");
        let proof = resetProof(runnerLog);
        if (!proof) {
          const webxr = await waitFor(async () => {
            const current = await status();
            if (!owned(current)) throw Error("Launcher session changed during recovery");
            if (current.webxr_phase === "error") throw Error(current.webxr_error || "WebXR is unavailable");
            return current.webxr_local_url ? current : null;
          }, "launcher-managed WebXR recovery", 20_000);
          proof = await recover(webxr.webxr_local_url, nativeSessionIdentity(runnerLog));
        }
        if (!proof) throw Error("Fresh WebXR Reset feedback with gripper open unavailable. Recovery controls remain open.");
        writeJson(join(directory, "shutdown-reset.json"), proof);
        const stopRequested = Date.now() / 1000;
        stopStarted = true;
        report("launcher-stop-requested", { reset_error_rad: proof.error_rad, jaws: proof.jaws });
        try {
          await clickLauncher("#stopBtn", "stop");
        } catch (error) {
          const current = await status();
          if (owned(current)) {
            const expectedOdom = nativeSessionIdentity(runnerLog);
            if (!expectedOdom || !current.webxr_local_url) throw error;
            const retryProof = await recover(current.webxr_local_url, expectedOdom, "recovery-stop-retry");
            if (!retryProof || !owned(await status())) throw error;
            writeJson(join(directory, "shutdown-reset.json"), retryProof);
            report("launcher-stop-retried", { reason: error.message, reset_error_rad: retryProof.error_rad });
            const response = await fetch(new URL("/api/armodule/stop", launcher), {
              method: "POST", headers: { Origin: launcher.origin }, signal: AbortSignal.timeout(35_000),
            });
            if (!response.ok) throw Error(`Launcher Stop retry returned HTTP ${response.status}`);
          } else if (!readyState(current) && current.phase !== "stopping") {
            throw error;
          }
        }
        await waitFor(async () => readyState(await status()), "launcher shutdown", 35_000);
        shutdown = true;
        const disable = await waitFor(() => {
          const evidence = canShutdownEvidence(canLog, stopRequested);
          return evidence.verified ? evidence : null;
        }, "CAN motor-disable commands", 3000).catch(() => canShutdownEvidence(canLog, stopRequested));
        report("motor-disable-observation", disable);
        if (!disable.verified) failure ||= Error("CAN motor-disable evidence is incomplete");
      }
    }
  } catch (error) {
    failure ||= error;
    if (error instanceof LauncherStatusUnavailable && ownedSession && !stopStarted) {
      const expectedOdom = nativeSessionIdentity(runnerLog);
      const endpoint = config.webxr_url;
      if (expectedOdom) {
        try {
          const proof = resetProof(runnerLog) ??
            await recover(endpoint, expectedOdom, "recovery-launcher-unavailable");
          if (proof) {
            writeJson(join(directory, "shutdown-reset.json"), proof);
            report("launcher-unavailable-reset-verified", { odom_reference_id: expectedOdom });
          }
        } catch (recoveryError) {
          report("launcher-unavailable-reset-failed", { reason: recoveryError.message });
        }
      }
    }
    report("safe-shutdown-incomplete", { reason: error.message });
  } finally {
    if (shutdown || launcherInactive || !attemptedStart) {
      for (const recorder of [observer, camera]) {
        if (recorder && !recorder.result) recorder.child.kill("SIGTERM");
      }
      await Promise.all([observer?.done, camera?.done]);
    } else {
      // The CAN listener must remain available for eventual supported shutdown.
      observer?.child.unref();
      if (camera && !camera.result) camera.child.kill("SIGTERM");
      await camera?.done;
    }
    eventsStop.abort();
    await eventCapture;
    await browser?.close();
    for (const [signal, handler] of services) process.removeListener(signal, handler);
  }
  report("supervisor-finished", { runner_result: batchStatus ?? null, shutdown,
    ...(failure && { reason: failure.message }) });
  return !failure && !interrupted && batchStatus?.code === 0;
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  const [config, launcher = "http://127.0.0.1:8790/", ...extra] = process.argv.slice(2);
  if (!config || extra.length) {
    console.error("Usage: node tools/run-physical-bench.mjs CONFIG.json [LAUNCHER_URL]");
    process.exitCode = 2;
  } else {
    try {
      if (!await runPhysicalBench(config, launcher)) process.exitCode = 1;
    } catch (error) {
      console.error(error.message);
      process.exitCode = 1;
    }
  }
}
