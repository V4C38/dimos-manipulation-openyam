import { SPATIAL_CLIENT_FEATURES } from "@dimos-ar-client/spatial/SpatialProtocol";
import type { SpatialStatus } from "@dimos-ar-client/spatial/SpatialController";
import { WebXRSpatialController } from "./manipulation/WebXRSpatialController";
import { isSelectionEligible, isManualControlEnabled } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import type { ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import { clientTrackingToWebxrPoint } from "./utilities/WebXRCoordinates";
import { ClientTrackingOriginStore, composePose, type ClientTrackingOrigin as MutableClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { WebXRManipulationController } from "./manipulation/WebXRManipulationController";
import { AlignmentWarning, alignmentDistance } from "@dimos-ar-client/presentation/NotificationCenter";
import { ClientPosePublisher } from "@dimos-ar-client/agent/AgentTransport";
import { ViewerNotificationPresenter } from "./presentation/ViewerNotificationPresenter";
import { reportDiagnostic } from "./diagnostics/Diagnostics";
import { AgentDraftSession, type RecognitionPort, type SynthesisPort } from "@dimos-ar-client/agent/AgentDraftSession";
import { RobotSelection } from "@dimos-ar-client/robot/RobotPresentation";

import type { ClientClock, Quat, Vec3, BindableWebSocketTransport } from "@dimos-ar-client/ClientContracts";

import { LocalizationCaptureEpisode } from "@dimos-ar-client/localization/LocalizationCaptureEpisode";

import { parsePlaceArMarkerArgs, parseRemoveArMarkerArgs } from "@dimos-ar-client/agent/MarkerSkills";
import { ARModuleSession } from "@dimos-ar-client/websocket/ARModuleSession";

import type { HmdCameraSource } from "./localization/HmdCameraSource";
import { JoystickNavigationController as WebXRJoystickController, type JoystickAxes } from "@dimos-ar-client/navigation/NavigationCommands";
import {
  WebXRNavigationController,
} from "./navigation/WebXRNavigationController";
import { navigationSurfaceHits, type FloorPlane } from "./input/WebXRInteraction";
import { WebXRARMarkerPresenter } from "./presentation/WebXRARMarkerPresenter";
import { WebXRLidarRenderer } from "./sensors/WebXRLidarRenderer";
import { WebXRRobotPresenter } from "./presentation/WebXRRobotPresenter";
import { WorkbenchCameraMarker } from "./presentation/WorkbenchCameraMarker";
import { WebXRRouteRenderer } from "./navigation/WebXRNavigationRenderer";
import type { NavigationMapPorts } from "./navigation/WebXRNavigationMap";
import { WebXRUIPresenter } from "./presentation/WebXRUIPresenter";

type ClientTrackingOrigin = ReadonlyFacts<MutableClientTrackingOrigin>;

type WebXRCameraPort = Pick<HmdCameraSource, "samplePose" | "cameraOptical" | "start" | "stop" | "capture" | "clearTracking" | "availabilityError" | "previewFrame" | "dispose"> & Partial<Pick<HmdCameraSource, "trackingPosition">>;

export interface DimOSWebXRClientDeps {
  clientName?: () => string;
  transport: BindableWebSocketTransport;
  clock: ClientClock;
  camera: WebXRCameraPort;
  recognition?: RecognitionPort | null;
  recognitionFactory?: (session: ARModuleSession) => RecognitionPort | null;
  synthesis?: SynthesisPort | null;
}

export class DimOSWebXRClient {
  private readonly alignmentWarning = new AlignmentWarning();
  readonly notifications = new ViewerNotificationPresenter();
  private lastSpatialStatus: Readonly<SpatialStatus> | null = null;
  private stopFeedbackRemaining = 0;
  private localizationBaseline: {origin: ClientTrackingOrigin; reference: string | undefined; hello: unknown} | null = null;
  readonly speech: AgentDraftSession;
  readonly session: ARModuleSession;
  readonly episode: LocalizationCaptureEpisode;
  readonly originStore: ClientTrackingOriginStore;
  readonly ui: WebXRUIPresenter;
  readonly robot: WebXRRobotPresenter;
  readonly workbenchCamera: WorkbenchCameraMarker;
  readonly lidar: WebXRLidarRenderer;
  readonly route: WebXRRouteRenderer;
  readonly previewRoute: WebXRRouteRenderer;
  readonly markers: WebXRARMarkerPresenter;
  readonly manipulation: WebXRManipulationController;
  readonly spatial: WebXRSpatialController;
  readonly navigation: WebXRNavigationController;
  readonly joystick: WebXRJoystickController;

  private readonly transport: BindableWebSocketTransport;
  private readonly clock: ClientClock;
  private readonly camera: WebXRCameraPort;
  private unsubscribeView: (() => void) | null = null;
  private unsubscribeOutbound: (() => void) | null = null;
  private lastView: ReturnType<ARModuleSession["view"]> | null = null;
  private readonly posePublisher: ClientPosePublisher;
  private lastMarkerOrigin: ClientTrackingOrigin | null = null;
  private lastTickAt: number | null = null;
  private disposed = false;
  readonly selection = new RobotSelection();
  private readonly unsubscribeSelection: () => void;

  constructor(deps: DimOSWebXRClientDeps) {
    this.transport = deps.transport;
    this.clock = deps.clock;
    this.camera = deps.camera;
    this.originStore = new ClientTrackingOriginStore();
    this.session = new ARModuleSession({
      transport: deps.transport,
      clock: deps.clock,
      clientTrackingOriginStore: this.originStore,
      clientName: deps.clientName,
      clientFeatures: SPATIAL_CLIENT_FEATURES,
    });
    this.transport.bind({
      onTransportOpen: () => this.session.onTransportOpen(),
      onTransportClose: () => this.session.onTransportClose(),
      onTransportText: (chunk) => this.session.onTransportText(chunk),
      onTransportBinary: (data) => this.session.onTransportBinary(data),
    });
    this.episode = new LocalizationCaptureEpisode({
      session: this.session,
      clientTrackingOriginStore: this.originStore,
      clock: deps.clock,
      tracking: deps.camera,
      capture: deps.camera,
      initiallyPaused: true,
      trace: event => reportDiagnostic("localization-stage", { ...event, timing: this.episode?.timing() }),
    });
    this.posePublisher = new ClientPosePublisher(this.session, this.originStore, deps.camera, deps.clock);
    this.ui = new WebXRUIPresenter(this.session, this.episode, () => this.camera.availabilityError(),
      () => this.selection.snapshot(), () => {
        const status = this.speech?.snapshot().status;
        return { ttsPlaying: status === "Responding", asrRunning: status === "Listening" };
      }, () => this.stopFeedbackRemaining > 0);
    this.ui.manipulationDiagnostics = () => JSON.stringify({ capture: this.manipulation.interaction.captureEvents, advisory: this.manipulation.interaction.diagnostics() });
    this.speech = new AgentDraftSession({
      recognition: deps.recognitionFactory?.(this.session) ?? deps.recognition ?? null, synthesis: deps.synthesis ?? null,
      send: text => this.ui.sendAgentText(text),
      isSelected: () => this.isRobotSelected(), select: () => this.setRobotSelected(true),
    });
    this.robot = new WebXRRobotPresenter();
    this.workbenchCamera = new WorkbenchCameraMarker(
      () => this.session.scanObjects(),
      () => this.session.clearObjects(),
      active => this.session.setWorkbenchDepthHover(active),
    );
    this.lidar = new WebXRLidarRenderer();
    this.route = new WebXRRouteRenderer();
    this.previewRoute = new WebXRRouteRenderer();
    this.markers = new WebXRARMarkerPresenter();
    this.manipulation = new WebXRManipulationController(this.session, () => this.originStore.T_map_tracking, () => this.clock.now());
    this.spatial = new WebXRSpatialController(this.session.spatial, () => this.originStore.T_map_tracking, () => this.clock.now(), () => this.session.view().manipulation ?? null);
    this.navigation = new WebXRNavigationController(this.session);
    this.joystick = new WebXRJoystickController(this.session);
    this.unsubscribeSelection = this.selection.subscribe(selected => {
      this.manipulation.setSelected(selected);
      this.robot.setSelected(selected);
      this.navigation.setSelected(selected);
      if (!selected) { this.navigation.cancelDrag(); this.speech.endRecording(true); }
    });
  }

  start(): void {
    if (this.unsubscribeView || this.disposed) return;
    this.unsubscribeView = this.session.subscribeView((view) => {
      const prev = this.lastView;
      this.lastView = view;
      if (view.lastError !== prev?.lastError && view.lastError?.startsWith("Navigation cancellation")) {
        this.notifications.show({ text: view.lastError, tone: "warning", glyph: "warning", priority: 70 });
      }
      if (view.connection !== prev?.connection || view.lastError !== prev?.lastError) {
        reportDiagnostic("connection", { phase: view.connection, error: view.lastError });
      }
      if (view.connection === "ready" && prev?.connection !== "ready") {
        this.manipulation.resetPanel();
        this.workbenchCamera.resetPanel();
      } else if (prev?.connection === "ready" && view.connection !== "ready") {
        this.workbenchCamera.hide();
      }
      this.ui.onSessionView(view, prev, this.clock.now());
      if (view.connection !== "ready" && !this.manipulation.interaction.retainingFeedback) {
        this.loseInput();
        this.setRobotSelected(false);
        this.speech.reset();
        this.markers.clearAll();
        this.lastMarkerOrigin = null;
      }
      this.applyView();
    });
    this.unsubscribeOutbound = this.session.subscribeOutbound((message) => {
      this.alignmentWarning.observe(message);
      if (message.type === "interaction_result" && message.status !== "accepted" &&
          (message.request_id.startsWith("spatial-grab-") || message.request_id.startsWith("spatial-release-"))) {
        const status = this.session.spatial.status;
        if (status?.text.startsWith("Could not move box:")) {
          this.notifications.show({ key: "spatial-edit", text: status.text,
            tone: status.tone, glyph: status.glyph, priority: 75, durationS: 6 });
        }
      }
      if (message.type === "localization_context" && message.rebase) {
        this.markers.rebase(message.rebase);
        const baseline = this.localizationBaseline;
        if (baseline?.origin.shared_frame_id === message.rebase.previous_shared_frame_id) {
          this.localizationBaseline = { ...baseline, origin: { ...baseline.origin,
            ...composePose(message.rebase, baseline.origin), shared_frame_id: message.shared_frame_id } };
        }
      }
      if (message.type === "localization_result") {
        reportDiagnostic("localization-result", { confidence: message.confidence, origin: this.originStore.hasTrackingOrigin });
      }
      if (message.type !== "agent_skill") {
        return;
      }
      try {
        if (message.name === "ar_place_marker") {
          const origin = this.originStore.T_map_tracking;
          if (!origin) {
            return;
          }
          this.markers.apply(parsePlaceArMarkerArgs(message.args), origin);
          return;
        }
        if (message.name === "ar_remove_marker") {
          this.markers.remove(parseRemoveArMarkerArgs(message.args).id);
        }
      } catch (error) {
        console.error(error);
      }
    });
  }

  pumpSession(): void { if (!this.disposed) this.session.tick(); }

  tick(cameraPose: { position: Vec3; orientation: Quat }, joystick: JoystickAxes | null, pumpSession = true): void {
    if (this.disposed) {
      return;
    }
    this.camera.samplePose(cameraPose.position, cameraPose.orientation);
    if (pumpSession) this.pumpSession();
    this.episode.tick();
    const now = this.clock.now();
    this.ui.tick(now);
    const view = this.session.view();
    if (!this.ui.menuOpen || !this.isRobotSelected()) this.speech.endRecording(true);
    this.speech.tickSession(now, view, this.ui.setupCompleted, this.ui.operatingMode);
    const visibleDeltaS = this.lastTickAt === null ? 0 : Math.min(0.1, Math.max(0, now - this.lastTickAt));
    this.stopFeedbackRemaining = Math.max(0, this.stopFeedbackRemaining - visibleDeltaS);
    this.spatial.tick(
      visibleDeltaS,
      this.ui.setupCompleted && view.connection === "ready" && view.hasTrackingOrigin,
      cameraPose.position,
    );
    const spatialStatus = this.session.spatial.status;
    const previousSpatialStatus = this.lastSpatialStatus;
    if (spatialStatus?.text !== previousSpatialStatus?.text ||
        spatialStatus?.tone !== previousSpatialStatus?.tone ||
        spatialStatus?.glyph !== previousSpatialStatus?.glyph ||
        spatialStatus?.terminal !== previousSpatialStatus?.terminal) {
      this.lastSpatialStatus = spatialStatus;
      if (spatialStatus && !spatialStatus.text.startsWith("Could not move box:")) {
        this.notifications.show({ key: "spatial-task", text: spatialStatus.text, tone: spatialStatus.tone,
          glyph: spatialStatus.glyph, priority: 75, durationS: spatialStatus.terminal ? 6 : 30 });
      } else this.notifications.clear("spatial-task");
    }
    this.manipulation.renderer.debugEnabled = this.ui.debugEnabled;
    this.manipulation.tick(this.controlsEnabled() && view.hasTrackingOrigin);
    this.navigation.tick(now, visibleDeltaS);
    this.joystick.tick(now, this.navigationControlsEnabled() ? joystick : null);
    if (!this.navigationMarkerEnabled()) this.navigation.cancelDrag();
    const deltaS = this.lastTickAt === null ? 0 : Math.min(0.1, Math.max(0, now - this.lastTickAt));
    this.lastTickAt = now;
    this.applyView(deltaS);
    this.markers.update(cameraPose.position, deltaS);
    const localized = this.ui.setupCompleted && view.connection === "ready" && view.hasTrackingOrigin;
    this.workbenchCamera.apply(
      view.hello?.workbench_camera ?? null,
      view.pose,
      localized ? this.originStore.T_map_tracking : null,
      cameraPose.position,
      this.session.spatialScanAvailable
        ? this.session.spatial.scanStatus : undefined,
      this.session.spatial.cameraView,
      this.ui.debugEnabled,
      this.session.workbenchDepth,
      this.session.workbenchClearAvailable,
      this.session.spatial.clearStatus.pending,
    );
    this.ui.cameraStatus = this.camera.previewFrame() ? "Capturing · " + this.camera.previewFrame()!.width + " × " + this.camera.previewFrame()!.height : "Not capturing";
    const ui = this.ui.snapshot();
    this.robot.setDebug(this.ui.debugEnabled);
    this.robot.feedback({
      tone: ui.connectionTone,
      activity: ui.activity,
    });
    this.maybeSendClientPose();
  }

  /** Direct marker drags stream goals; floor gestures preview first, then confirm. */
  holdNavigation(rayFrom: Vec3, rayDir: Vec3, planes: readonly FloorPlane[], fromMarker = true, sourceId = "default"): void {
    if (!(fromMarker ? this.navigationMarkerEnabled() : this.navigationControlsEnabled()) || !this.originStore.hasTrackingOrigin) {
      return;
    }
    const origin = this.originStore.T_map_tracking;
    if (!origin) {
      return;
    }
    const hits = navigationSurfaceHits(rayFrom, rayDir, planes, this.robot.floorWorldY() ?? 0);
    this.navigation.hold(
      this.clock.now(),
      rayFrom,
      rayDir,
      hits,
      this.robot.floorWorldY() ?? 0,
      fromMarker,
      sourceId,
    );
  }

  releaseNavigation(rayFrom: Vec3, rayDir: Vec3, planes: readonly FloorPlane[], sourceId = "default"): void {
    if (!this.navigationMarkerEnabled() || !this.originStore.hasTrackingOrigin) {
      return;
    }
    const hits = navigationSurfaceHits(rayFrom, rayDir, planes, this.robot.floorWorldY() ?? 0);
    this.navigation.release(
      this.clock.now(),
      rayFrom,
      rayDir,
      hits,
      this.robot.floorWorldY() ?? 0,
      sourceId,
    );
  }

  cameraPreview(): ReturnType<HmdCameraSource["previewFrame"]> { return this.camera.previewFrame(); }

  readonly navigationMapPorts: NavigationMapPorts = {
    view: () => this.session.view().navigationMap,
    robotDescription: () => this.session.view().hello?.robot ?? null,
    setViewport: viewport => this.session.setNavigationMapViewport(viewport),
    submit: position => this.session.submitNavigationMapGoal(position),
    cancelPending: () => this.session.cancelPendingNavigationMapGoal(),
    error: message => this.notifications.show({ text: message, tone: "warning", glyph: "warning", priority: 70 }),
    feedback: (text, pending) => this.notifications.show({
      text, tone: pending ? "neutral" : "success", glyph: pending ? "busy" : "check", priority: 70,
    }),
  };

  navigationMapAvailable(): boolean {
    const view = this.session.view();
    return view.connection === "ready" && view.capabilities?.navigation.nav_map.available === true;
  }

  navigationMapCanSend(): boolean {
    const view = this.session.view();
    const authority = this.session.collaboration.snapshot();
    return this.navigationMapAvailable() && this.navigationControlsEnabled() &&
      view.capabilities?.navigation.nav_goal.available === true && view.state?.safety?.stopped !== true &&
      !authority.blocked;
  }

  isRobotSelected(): boolean { return this.selection.isSelected(); }

  setRobotSelected(selected: boolean): void {
    this.syncSelectionEligibility();
    this.selection.setSelected(selected);

  }

  toggleRobotSelection(): void { this.setRobotSelected(!this.selection.isSelected()); }

  aimNavigation(rayFrom: Vec3, rayDir: Vec3, planes: readonly FloorPlane[], sourceId = "default"): void {
    if (!this.navigationControlsEnabled() || !this.originStore.hasTrackingOrigin) { this.navigation.clearAim(); return; }
    const floorY = this.robot.floorWorldY() ?? 0;
    this.navigation.aim(this.clock.now(), rayFrom, rayDir,
      navigationSurfaceHits(rayFrom, rayDir, planes, floorY), floorY, sourceId);
  }

  emergencyStop(): void {
    this.manipulation.suspend();
    if (this.session.view().capabilities?.estop.available !== true) return;
    try {
      this.navigation.cancelDrag();
      this.session.requestEstop();
      this.spatial.suspend();
      this.stopFeedbackRemaining = 0.35;
      this.notifications.show({ text: "Emergency stop requested", tone: "danger", glyph: "stop", priority: 100 });
    } catch {
      this.notifications.show({ text: "Stop request failed", tone: "danger", glyph: "stop", priority: 100 });
    }
  }

  resumeOperation(): void {
    const safety = this.session.view().state?.safety;
    const report = (text: string) => this.notifications.show({
      key: "arm-resume", text, tone: "warning", glyph: "warning", priority: 90,
    });
    try {
      this.manipulation.action("resume");
      if (safety?.stopped && !safety.can_resume) {
        report(safety.resume_reason ?? "Waiting for stop confirmation");
      }
    } catch {
      report("Resume request failed");
    }
  }

  cancelNavigation(): void {
    this.navigation.cancel(this.clock.now());
  }

  navigationMarkerEnabled(): boolean {
    const view = this.session.view();
    const shared = this.session.collaboration.snapshot();
    return isManualControlEnabled(view, this.ui.setupCompleted,
      false, this.ui.setupCelebrating, "manual") &&
      view.hasTrackingOrigin && view.capabilities?.navigation.nav_goal.available === true &&
      view.state?.safety?.stopped !== true &&
      (this.ui.operatingMode === "manual" || shared.canTakeover === true || shared.takeoverPending === true);
  }

  navigationControlsEnabled(): boolean {
    return isManualControlEnabled(this.session.view(), this.ui.setupCompleted,
      false, this.ui.setupCelebrating, this.ui.operatingMode);
  }

  controlsEnabled(): boolean {
    // Arm controls stay visible in Agent mode. ClientCore mediates command authority.
    return isManualControlEnabled(this.session.view(), this.ui.setupCompleted,
      this.ui.alignmentReview?.pending === true, this.ui.setupCelebrating, "manual");
  }

  loseInput(completeDictation = false): void {
    this.spatial.end(completeDictation);
    if (completeDictation) this.manipulation.end();
    else this.manipulation.interrupt();
    this.speech.endRecording(!completeDictation);
    if (!completeDictation) this.navigation.cancelDrag();
    this.joystick.loseInput();
  }

  suspend(): void {
    this.lastTickAt = null;
    this.workbenchCamera.hide();
    this.spatial.suspend();
    this.speech.stop();
    this.loseInput();
    this.episode.suspend();
    this.camera.clearTracking();
    this.setRobotSelected(false);
    this.robot.setHovered(false);
  }

  resumeTracking(connect = true): void {
    this.episode.resume();
    if (connect && this.session.view().connection === "disconnected") this.session.start();
  }

  recoverUnknownTrackingReset(reconnect = true): void {
    this.suspend();
    this.episode.resetTrackingReference();
    if (reconnect) this.session.restartPreservingTrackingOrigin();
    else this.session.stop();
  }

  invalidateTracking(preserveConnection = false): void {
    const step = this.ui.setupCompleted ? "localization" : this.ui.wizardStep;
    this.suspend();
    // Retire the socket so a result from the old reference space cannot restore alignment.
    if (!preserveConnection) this.session.stop();
    this.originStore.clear();
    this.episode.resetTrackingReference();
    this.navigation.reset();
    this.markers.object.visible = false;
    this.lidar.hide();
    this.route.hide();
    this.robot.reset();
    this.ui.restartSetup();
    this.ui.flow.showStep(step);
  }

  restartSetup(): void {
    this.localizationBaseline = null;
    this.setRobotSelected(false);
    this.speech.stop();
    this.loseInput();
    this.ui.restartSetup();
    this.originStore.clear();
    this.episode.reset();
    this.navigation.reset();
    this.markers.clearAll();
    this.lastMarkerOrigin = null;
    this.lidar.hide();
    this.route.hide();
    this.robot.reset();
  }

  /** Runtime correction preserves a usable map reference; recovery reopens setup. */
  realign(): void {
    const origin = this.originStore.T_map_tracking, hello = this.session.view().hello;
    if (this.ui.setupCompleted && !this.ui.alignmentReview?.pending &&
        this.session.view().connection === "ready" && this.session.view().hasTrackingOrigin) {
      this.episode.requestCorrection();
      this.ui.menuOpen = false;
      return;
    }
    this.restartSetup();
    this.localizationBaseline = origin ? {origin,reference:hello?.odom_reference_id,hello} : null;
    this.ui.flow.showStep("localization");
    this.ui.restartLocalization();
  }

  dispose(): void {
    if (this.disposed) {
      return;
    }
    this.disposed = true;
    this.unsubscribeSelection();
    this.speech.stop();
    this.unsubscribeView?.();
    this.unsubscribeView = null;
    this.unsubscribeOutbound?.();
    this.unsubscribeOutbound = null;
    this.joystick.loseInput();
    this.spatial.dispose();
    this.manipulation.dispose();
    this.navigation.dispose();
    this.notifications.dispose();
    this.markers.dispose();
    this.route.dispose(); this.previewRoute.dispose();
    this.lidar.dispose();
    this.robot.dispose();
    this.workbenchCamera.dispose();
    this.episode.dispose();
    this.session.stop();
    this.camera.dispose();
    this.transport.close();
  }

  private applyView(deltaS = 0): void {
    const view = this.session.view();
    const baseline = this.localizationBaseline;
    if (baseline && this.ui.setupCompleted) {
      const hello = view.hello;
      if (!this.originStore.hasTrackingOrigin && view.connection === "ready" &&
          (baseline.reference ? hello?.odom_reference_id === baseline.reference : hello === baseline.hello)) this.originStore.restore(baseline.origin);
      this.localizationBaseline = null;
    }
    const origin = this.originStore.T_map_tracking;
    const now = this.clock.now();
    this.robot.apply(view, origin, this.ui.setupCompleted);
    this.syncSelectionEligibility();
    this.robot.setSelected(this.selection.isSelected());
    this.robot.setFloorVisible(this.navigation.marker.object.visible && this.navigation.interaction.snapshot().attachedToRobot === false);
    this.robot.setConnectorFloorY(this.navigation.interaction.snapshot().attachedToRobot ? this.navigation.marker.circleBounds().center[1] : null);
    this.robot.setCircleOpacity(this.navigation.marker.circleOpacity());
    this.robot.tick(deltaS);
    if (!this.ui.setupCompleted || !view.hasTrackingOrigin || !origin) {
      this.lidar.hide();
      this.route.hide(); this.previewRoute.hide();
      this.navigation.applyView(view, null, null, now);
      return;
    }
    this.lidar.apply({
      points: view.lidar?.points ?? null,
      origin,
      mode: this.ui.lidarMode,
      robot: view.pose?.position ?? null,
      baseHeightM: view.hello?.robot.base_height_m ?? 0,
      orientation: view.pose?.orientation,
      bounds: view.hello?.robot.body_bounds_m,
      pointLimit: this.ui.lidarPreferences.pointLimit,
      obstacleRangeM: this.ui.lidarPreferences.obstacleRangeM,
    });
    this.navigation.setSelected(this.selection.isSelected());
    this.navigation.applyView(view, origin, this.robot.floorPose(), now);
    const goalY = this.navigation.marker.object.visible ? this.navigation.marker.pose().position[1] : null;
    this.route.apply(
      this.navigation.activePath(),
      origin,
      this.navigation.isRouteVisible(),
      this.robot.floorWorldY(),
      goalY,
      { executing: view.nav?.state === "following_path", startCircle: this.robot.floorCircleBounds(), endCircle: this.navigation.marker.circleBounds() },
    );

    let viewer: Vec3 | null = null;
    try { viewer = this.camera.trackingPosition?.() ?? null; }
    catch { /* Tracking sampling may be unavailable between visible frames. */ }
    if (viewer) this.navigation.setViewerPosition(clientTrackingToWebxrPoint(viewer));
    this.alignmentWarning.update(alignmentDistance(view, origin, viewer),
      view.hello?.localization?.providers.includes("vps") === true, this.episode.view().phase, this.notifications);
    this.previewRoute.apply(this.navigation.previewPath(), origin, this.navigation.isAiming(), this.robot.floorWorldY(), this.navigation.draftMarker.pose().position[1],
      { preview: true, startCircle: this.robot.floorCircleBounds(), endCircle: this.navigation.draftMarker.circleBounds() });
    if (origin !== this.lastMarkerOrigin) {
      this.markers.object.visible = true;
      this.lastMarkerOrigin = origin;
      this.markers.recompose(origin);
    }
  }

  private maybeSendClientPose(): void { this.posePublisher.tick(); }

  private syncSelectionEligibility(): void {
    this.selection.setEligible(isSelectionEligible(this.session.view(), this.ui.setupCompleted,
      false, this.manipulation.interaction.retainingFeedback));
  }
}
