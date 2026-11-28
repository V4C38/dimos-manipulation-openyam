import { EnvironmentDepthRenderer } from "./presentation/EnvironmentDepthRenderer";
import { BrowserJpegEncoder, browserMediaPort, HmdCameraSource, videoFrameCallbackPort } from "./localization/HmdCameraSource";
import { LandingInfoPresenter } from "./presentation/LandingInfoPresenter";
import { LandingConnection } from "./presentation/LandingConnection";
import { applyDOMDesign, toneCss } from "./presentation/DimOSARDesign";
import * as xb from "xrblocks";
import { EMPTY_RAY_LENGTH_M } from "./input/WebXRInteraction";
import { reportBrowserError, reportDiagnostic } from "./diagnostics/Diagnostics";
import { HMD_OPTIONS, parseHmdId, profileForHmd } from "./localization/HmdCalibration";


import { browserRecognition, browserSynthesis } from "./agent/BrowserSpeechAdapters";
import { BrowserMicrophonePermission } from "./agent/BrowserMicrophonePermission";
import { DimOSWebXRClient } from "./DimOSWebXRClient";

import { WebXRApp } from "./WebXRApp";
import { arModuleSameOriginUrl, BrowserWebSocketTransport } from "./websocket/BrowserWebSocketTransport";
import { BrowserClientClock } from "./utilities/BrowserClientClock";

import type { StatusTone } from "@dimos-ar-client/presentation/ControlPanelPresentation";

function setStatus(text: string, tone: StatusTone = "neutral"): void {
  const node = document.getElementById("status");
  if (node) {
    node.textContent = text;
    node.style.color = toneCss(tone);
  }
}

class LandingError extends Error {
  readonly tone: StatusTone;

  constructor(message: string, tone: StatusTone) {
    super(message);
    this.tone = tone;
  }
}

function setStatusFromUnknown(error: unknown): void {
  if (error instanceof LandingError) {
    setStatus(error.message, error.tone);
    return;
  }
  reportBrowserError(error);
  setStatus(error instanceof Error ? error.message : String(error), "error");
}

function populateHmdSelect(select: HTMLSelectElement): void {
  for (const option of HMD_OPTIONS) {
    const node = document.createElement("option");
    node.value = option.id;
    node.textContent = option.label;
    if (option.id === "quest3") {
      node.selected = true;
    }
    select.append(node);
  }
  select.value = "quest3";
}

async function requireImmersiveAr(): Promise<void> {
  const xr = (navigator as Navigator & { xr?: { isSessionSupported?(mode: string): Promise<boolean> } }).xr;
  if (!xr?.isSessionSupported || !(await xr.isSessionSupported("immersive-ar"))) {
    throw new LandingError("WebXR cannot start from a desktop browser.", "warn");
  }
}

type XRSystemWithOffer = XRSystem & {
  offerSession?: (mode: XRSessionMode, options?: XRSessionInit) => Promise<XRSession>;
};

function selectedProfile(select: HTMLSelectElement): ReturnType<typeof profileForHmd> {
  return profileForHmd(parseHmdId(select.value));
}

function startImmersiveSession(onError: (error: unknown) => void): void {
  const xr = navigator.xr;
  const manager = xb.core.webXRSessionManager;
  if (!xr || !manager) {
    throw new Error("WebXR is not ready");
  }
  const requestSession = xr.requestSession.bind(xr);
  let restored = false;
  const restore = () => {
    if (restored) {
      return;
    }
    xr.requestSession = requestSession;
    restored = true;
  };
  xr.requestSession = ((mode, options) => {
    restore();
    return requestSession(mode, mode === "immersive-ar" ? EnvironmentDepthRenderer.sessionOptions(options) : options).catch((error: unknown) => {
      onError(error);
      throw error;
    });
  }) as typeof xr.requestSession;
  try {
    manager.startSession();
  } catch (error) {
    restore();
    throw error;
  }
}

async function boot(): Promise<void> {
  window.addEventListener("error", event => reportBrowserError(event.error ?? event.message));
  window.addEventListener("unhandledrejection", event => reportBrowserError(event.reason));
  xb.core.scriptsManager.addEventListener("exception" as keyof xb.ScriptsManagerEventMap, event => {
    if ("error" in event) reportBrowserError(event.error);
  });
  const enter = document.getElementById("enter") as HTMLButtonElement | null;
  const select = document.getElementById("hmd") as HTMLSelectElement | null;
  const connect = document.querySelector<HTMLButtonElement>("#connect");
  const autoConnect = document.querySelector<HTMLButtonElement>("#auto-connect");
  const overlay = document.getElementById("overlay");
  const infoRoot = document.querySelector<HTMLElement>(".landing-layout");
  const info = infoRoot ? new LandingInfoPresenter(infoRoot, window.location.host) : null;
  if (select) {
    populateHmdSelect(select);
  }
  try {
    const url = arModuleSameOriginUrl(window.location);
    if (!enter || !select || !connect || !autoConnect) {
      throw new Error("Landing controls are missing");
    }
    const camera = new HmdCameraSource({
      clock: new BrowserClientClock(),
      profile: () => selectedProfile(select),
      media: browserMediaPort(),
      frames: videoFrameCallbackPort(),
      jpeg: new BrowserJpegEncoder(),
    });
    const client = new DimOSWebXRClient({
      clientName: () => HMD_OPTIONS.find(option => option.id === select.value)?.label ?? "WebXR",
      transport: new BrowserWebSocketTransport({ url }),
      clock: new BrowserClientClock(),
      camera,
      recognitionFactory: session => browserRecognition({
        available: () => session.view().hello?.speech_transcription === true,
        availabilityError: () => session.view().hello?.speech_transcription_reason ?? null,
        transcribe: (data, mime, progress) => session.transcribeSpeech(data, mime, progress),
      }),
      synthesis: browserSynthesis(),
    });
    client.start();
    info?.bind(client.session);
    const connection = new LandingConnection(client.session, connect, autoConnect,
      () => document.visibilityState === "visible");
    let immersiveApp: WebXRApp | null = null;
    let detachImmersiveEvents: (() => void) | undefined;
    let restoreLanding: (() => void) | undefined;
    const landingTick = window.setInterval(() => {
      if (document.visibilityState !== "visible" || immersiveApp?.session) return;
      connection.poll();
      client.pumpSession();
    }, 100);
    window.addEventListener("pagehide", event => {
      if (event.persisted) {
        if (immersiveApp?.session) { immersiveApp.onXRSessionEnded(); restoreLanding?.(); }
        return;
      }
      window.clearInterval(landingTick);
      connection.dispose();
      info?.dispose();
      detachImmersiveEvents?.();
      enter.onclick = null;
      if (immersiveApp) immersiveApp.dispose();
      else client.dispose();
    });
    connection.poll();

    setStatus("Checking headset support…", "muted");
    await requireImmersiveAr();
    const microphoneStatus = document.getElementById("microphone-status");
    const renderMicrophone = () => {
      if (!microphoneStatus) return;
      microphoneStatus.textContent = microphone.error ?? (microphone.state === "requesting"
        ? "Allow microphone access in the browser prompt…"
        : microphone.state === "unsupported" ? "Microphone access requires a supported headset browser over HTTPS." : "");
    };
    const microphone = new BrowserMicrophonePermission(renderMicrophone);
    const options = new xb.Options();
    options.xrButton.enabled = false;
    // AgentDraftSession owns speech; do not instantiate SDK recognition or its default tones.
    options.sound.speechRecognizer.enabled = false;
    options.referenceSpaceType = "local-floor";
    options.enableHands();
    options.enableUI();
    options.enablePlaneDetection();
    options.controllers.enabled = true;
    options.controllers.visualizeRays = false;
    options.controllers.visualization = true;
    options.hands.visualization = true;
    options.hands.visualizeMeshes = true;
    options.reticles.enabled = true;
    options.reticles.defaultDistance = EMPTY_RAY_LENGTH_M;
    const app = immersiveApp = new WebXRApp(client, microphone, () => connection.autoAllowed);
    xb.add(app);
    const xr = navigator.xr as XRSystemWithOffer | undefined;
    const offerSession = xr?.offerSession;
    if (xr) {
      xr.offerSession = undefined;
    }
    try {
      setStatus("Loading AR…", "muted");
      await xb.init(options);
      if (!app.isReady) throw new Error("WebXR app initialization failed. See the launcher log.");
      reportDiagnostic("ready", { hmd: select.value });
    } finally {
      if (xr && offerSession) {
        xr.offerSession = offerSession;
      }
    }
    microphone.check();
    let cameraReady = false;
    const onStarted = () => {
      select.disabled = true;
      if (overlay) overlay.style.display = "none";
    };
    const onEnded = () => {
      if (overlay) overlay.style.display = "";
      select.disabled = false;
      enter.disabled = false;
      cameraReady = false;
      enter.textContent = "Grant Permissions";
      microphone.check();
      setStatus("", "muted");
    };
    restoreLanding = onEnded;
    xb.core.renderer.xr.addEventListener("sessionstart", onStarted);
    xb.core.renderer.xr.addEventListener("sessionend", onEnded);
    detachImmersiveEvents = () => {
      xb.core.renderer.xr.removeEventListener("sessionstart", onStarted);
      xb.core.renderer.xr.removeEventListener("sessionend", onEnded);
    };
    setStatus("", "muted");
    enter.textContent = "Grant Permissions";
    select.onchange = () => {
      cameraReady = false;
      enter.textContent = "Grant Permissions";
      setStatus("", "muted");
    };
    select.disabled = false;
    enter.disabled = false;
    enter.onclick = () => {
      void app.sound.unlock();
      enter.disabled = true;
      if (!cameraReady) {
        select.disabled = true;
        setStatus("Allow camera access in the browser prompt…", "muted");
        // Both prompts start in the same explicit gesture. The camera is required
        // for alignment, while declining the microphone still allows AR entry.
        const cameraPermission = camera.requestPermission();
        microphone.request();
        renderMicrophone();
        void cameraPermission.then(() => {
          cameraReady = true;
          enter.textContent = "Enter AR";
          setStatus("", "muted");
          reportDiagnostic("camera-permission-granted", { hmd: select.value });
        }, error => {
          reportDiagnostic("camera-preflight-failed", { hmd: select.value, message: String(error) });
          setStatusFromUnknown(error);
        }).finally(() => {
          enter.disabled = false;
          select.disabled = false;
        });
        return;
      }
      // A separate click preserves WebXR activation after the permission UI.
      try {
        startImmersiveSession(error => {
          setStatusFromUnknown(error);
          enter.disabled = false;
        });
      } catch (error) {
        setStatusFromUnknown(error);
        enter.disabled = false;
      }
    };
  } catch (error) {
    setStatusFromUnknown(error);
    if (enter) {
      enter.disabled = true;
    }
  }
}

applyDOMDesign(document.documentElement);
void boot();
