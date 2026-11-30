import type { InteractionPose, InteractionResult, InteractionState } from "../ClientContracts";
import type { SpatialObject, SpatialOutbound, SpatialScene, MotionPreview, SpatialTask, SpatialIntentResult, SpatialPlacementAction, SpatialPlacementReference, SpatialObjectPoint, SpatialHeldObject, WorkbenchCameraView } from "./SpatialProtocol";
import { encodeSpatialIntent, encodeSpatialScan } from "./SpatialProtocol";
interface Port { send(text: string): void; now(): number; clientId(): string | null; }
export interface SpatialStatus { text: string; tone: "neutral" | "success" | "warning" | "danger"; glyph: "busy" | "check" | "warning" | "cross"; terminal: boolean; taskId?: string; }
export interface SpatialScanStatus { pending: boolean; text: string; elapsedS: number | null; }
const EMPTY_POINTS: readonly SpatialObjectPoint[] = [];
const SCAN_TIMEOUT_S = 90;
const PLACEMENT_PREVIEW_TIMEOUT_S = 90;
const EXECUTE_REPLY_TIMEOUT_S = 5;
const BOX_RELEASE_TIMEOUT_S = 3;
const RECONCILE_INTERVAL_S = 3;
const EXECUTING_PREVIEW_SPEED = 1.25;
export type SpatialPlacementTarget = InteractionPose & {
  object_id: string;
  target_revision: number;
  label: string;
  size: SpatialObject["size"];
  confidence?: number;
  display_bottom_extension_m?: number;
};
type PendingExecute = {
  requestId: string;
  action: "execute" | "pickup";
  reference: SpatialPlacementReference;
  target: SpatialPlacementTarget | null;
  queryId: string | null;
  nextQuery: number;
  taskId: string | null;
};
/** Spatial drafts use the existing interaction authority and never dispatch motion. */
export class SpatialController {
  objects: readonly SpatialObject[] = [];
  heldObject: SpatialHeldObject | null = null;
  private heldRevision = -1;
  private heldPose: { pose: InteractionPose; measuredAt: number } | null = null;
  private draftReference: SpatialPlacementReference | null = null;
  scene: SpatialScene | null = null;
  cameraView: WorkbenchCameraView | null = null;
  task: Readonly<SpatialTask> | null = null;
  intentResult: Readonly<SpatialIntentResult> | null = null;
  status: Readonly<SpatialStatus> | null = null;
  private readonly arrivedOperations = new Set<string>();
  private readonly taskUpdates = new Map<string, Readonly<SpatialTask>>();
  draft: SpatialPlacementTarget | null = null;
  previewJoints: Record<string, number> | null = null;
  private interaction: InteractionState | null = null;
  private preview: MotionPreview | null = null;
  private waitingForTrajectory: MotionPreview | null = null;
  private lastFinishedPreview: string | null = null;
  private elapsed = 0;
  private lastTick: number | null = null;
  private serial = 0;
  private acquisition: string | null = null;
  private draftAcquisition: string | null = null;
  private sequence = 0;
  private staged = false;
  private releasePending = false;
  private releaseDeadline: number | null = null;
  private releaseRequest: string | null = null;
  private lastRenewed = -Infinity;
  private pendingClear: { requestId: string; deadline: number } | null = null;
  private clearRevision = 0;
  private clearedThrough = -1;
  private supersededScan: string | null = null;
  private pendingScan: { requestId: string; startedAt: number } | null = null;
  private pendingPreview: { requestId: string; reference: SpatialPlacementReference; deadline: number } | null = null;
  private activePickupPreview: SpatialPlacementReference | null = null;
  private readonly supersededTaskPreviews = new Set<string>();
  private pendingExecute: PendingExecute | null = null;
  private pendingReset: string | null = null;
  private stagedConsumed = false;
  private scanMessage = "";
  constructor(private readonly port: Port) {}
  apply(message: SpatialOutbound): void {
    if (message.type === "workbench_camera_view") {
      this.cameraView = message;
    } else if (message.type === "spatial_scan_result") {
      if (message.request_id === this.pendingClear?.requestId) {
        this.pendingClear = null;
        this.scanMessage = message.status === "completed" ? "Objects cleared" : message.reason || "Could not clear objects";
        return;
      }
      if (message.request_id !== this.pendingScan?.requestId) return;
      this.pendingScan = null;
      if (message.request_id === this.supersededScan) {
        this.supersededScan = null;
        return;
      }
      const count = message.count ?? 0;
      this.scanMessage = message.status === "failed"
        ? message.reason || "Object scan failed"
        : count === 0 ? "No objects found" : `Found ${count} ${count === 1 ? "object" : "objects"}`;
    } else if (message.type === "spatial_held_object") {
      if (message.revision <= this.heldRevision) return;
      this.heldRevision = message.revision;
      const previous = this.heldObject;
      this.heldObject = message.held_object;
      if (previous?.object_id !== this.heldObject?.object_id ||
          previous?.attachment_revision !== this.heldObject?.attachment_revision ||
          previous?.state !== this.heldObject?.state) {
        this.heldPose = null;
        this.invalidateSource();
      }
    } else if (message.type === "spatial_intent_result") {
      this.applyPlacementResult(message);
    } else if (message.type === "spatial_task") {
      const previous = this.taskUpdates.get(message.task_id);
      if (previous?.revision !== undefined &&
          (message.revision === undefined || previous.revision >= message.revision)) return;
      this.taskUpdates.set(message.task_id, Object.freeze({ ...message }));
      if (this.taskUpdates.size > 64) this.taskUpdates.delete(this.taskUpdates.keys().next().value!);
      if (message.arrived_operation_id) this.finishArrivedOperation(message.task_id, message.arrived_operation_id);
      if (this.pendingExecute?.taskId === message.task_id) this.applyTask(message);
      else if (this.task?.task_id === message.task_id && this.task.uncertain) {
        this.task = Object.freeze({ ...message });
        if (message.reason) this.setStatus(message.reason, !!message.outcome);
      }
    } else if (message.type === "spatial_scene") {
      if (message.scene_revision < this.clearedThrough) return;
      if (this.scene && message.shared_frame_id === this.scene.shared_frame_id && message.odom_reference_id === this.scene.odom_reference_id && message.scene_revision < this.scene.scene_revision) return;
      if (this.scene && (message.shared_frame_id !== this.scene.shared_frame_id || message.odom_reference_id !== this.scene.odom_reference_id)) this.suspend();
      if (message.objects) { this.scene = message; this.objects = Object.freeze(message.objects.map(o => Object.freeze({ ...o, position: [...o.position], orientation: [...o.orientation], size: [...o.size] }) as SpatialObject)); }
      this.invalidateSource();
    } else if (message.type === "motion_preview") {
      if (!message.advisory && (!message.operation_id ||
          this.arrivedOperations.has(message.operation_id) || this.supersededTaskPreviews.has(message.task_id) ||
          this.taskUpdates.get(message.task_id)?.outcome)) return;
      if (message.preview_id === this.lastFinishedPreview || message.preview_id === this.preview?.preview_id) return;
      if (message.advisory && (!this.pendingPreview || this.pendingPreview.requestId !== message.task_id ||
          this.pendingPreview.reference.target_revision !== message.target_revision)) return;
      if (!message.trajectory) {
        if (message.advisory && this.pendingPreview) {
          this.pendingPreview.deadline = Math.min(this.pendingPreview.deadline, message.deadline_ts);
        } else if (!message.advisory) this.waitingForTrajectory = message;
        return;
      }
      if (message.deadline_ts <= this.port.now()) {
        if (message.advisory) this.previewAssetUnavailable(message);
        else this.finish("failed", message);
        return;
      }
      if (message.advisory) {
        this.activePickupPreview = message.target_revision === 0 ? this.pendingPreview!.reference : null;
        this.pendingPreview = null;
        this.setStatus(message.target_revision === 0 ? "Pickup preview playing" : "Placement preview playing", false);
      }
      this.waitingForTrajectory = null;
      this.preview = message;
      this.elapsed = 0;
      this.lastTick = null;
      const first = message.trajectory.trajectory[0];
      this.previewJoints = first
        ? Object.fromEntries(message.trajectory.joint_names.map((name, i) => [name, first.positions[i]]))
        : null;
    }
  }

  previewAssetUnavailable(message: Pick<MotionPreview, "advisory" | "task_id" | "preview_id">): void {
    if (message.advisory && message.task_id === this.pendingPreview?.requestId) {
      this.pendingPreview = null;
      this.setStatus("Placement preview trajectory unavailable", true);
    } else if (message.preview_id === this.waitingForTrajectory?.preview_id) {
      this.finish("failed", this.waitingForTrajectory);
    }
  }

  private finishArrivedOperation(taskId: string, operationId: string): void {
    this.arrivedOperations.add(operationId);
    if (this.arrivedOperations.size > 64) this.arrivedOperations.delete(this.arrivedOperations.values().next().value!);
    for (const preview of [this.preview, this.waitingForTrajectory]) {
      if (preview?.task_id === taskId && preview.operation_id === operationId) this.finish("completed", preview);
    }
  }

  private setStatus(text: string, terminal: boolean, success = false, taskId?: string): void {
    this.status = Object.freeze({
      text, terminal, taskId, tone: terminal ? success ? "success" : "warning" : "neutral",
      glyph: terminal ? success ? "check" : "warning" : "busy",
    });
  }

  private applyPlacementResult(message: SpatialIntentResult): void {
    if (message.request_id === this.pendingReset) {
      this.pendingReset = null;
      if (message.status !== "accepted" && message.status !== "stale" && !this.pendingExecute)
        this.setStatus(message.reason || "Placement reset rejected", true);
      return;
    }
    if (message.request_id === this.pendingPreview?.requestId) {
      if (message.status !== "accepted") {
        this.pendingPreview = null;
        this.setStatus(message.reason || "Placement preview failed", true);
      }
      return;
    }
    const pending = this.pendingExecute;
    if (!pending || (message.request_id !== pending.requestId && message.request_id !== pending.queryId)) return;
    this.intentResult = Object.freeze({ ...message });
    if (message.status === "accepted" && message.task_id) {
      pending.taskId = message.task_id;
      if (pending.target === this.draft && this.draft) this.stagedConsumed = true;
      const task = this.taskUpdates.get(message.task_id);
      if (task) this.applyTask(task);
      else this.setStatus(pending.action === "pickup" ? "Pickup accepted" : "Placement accepted", false);
    } else if (message.status !== "accepted" && !pending.taskId) {
      this.pendingExecute = null;
      this.invalidateSource();
      this.setStatus(message.reason || `${pending.action === "pickup" ? "Pickup" : "Placement"} ${message.status}`, true);
    }
  }

  private applyTask(message: Readonly<SpatialTask>): void {
    this.task = Object.freeze({ ...message });
    const pending = this.pendingExecute;
    const terminal = !!message.outcome;
    const success = ["completed", "succeeded", "success", "placed", "held"].includes(message.outcome ?? "");
    const label = (message.outcome || message.phase).replace(/_/g, " ");
    const title = this.pendingExecute?.action === "pickup" ? "Pickup" : "Placement";
    this.setStatus(`${title}: ${label}${message.reason ? ": " + message.reason : ""}`, terminal, success, message.task_id);
    if (terminal) {
      if (this.preview?.task_id === message.task_id ||
          this.waitingForTrajectory?.task_id === message.task_id) {
        this.preview = this.waitingForTrajectory = this.previewJoints = null;
        this.lastTick = null;
      }
      this.pendingExecute = null;
      if (pending?.target === this.draft) {
        if (success) this.clearDraft();
        else this.invalidateSource();
      }
    }
  }

  private reconcileExecute(now: number): void {
    const pending = this.pendingExecute;
    if (!pending || !this.interaction || now < pending.nextQuery) return;
    pending.nextQuery = now + RECONCILE_INTERVAL_S;
    pending.queryId ??= `execute-status-${++this.serial}`;
    if (!pending.taskId) this.setStatus(pending.action === "pickup" ? "Checking pickup status" : "Checking placement status", false);
    try {
      this.port.send(encodeSpatialIntent({ ...pending.reference, action: "status", request_id: pending.queryId }));
    } catch {
      // A reconnect or a later frame can retry the read-only status request.
    }
  }
  get scanStatus(): SpatialScanStatus {
    const elapsed = this.pendingScan ? Math.max(0, this.port.now() - this.pendingScan.startedAt) : null;
    if (elapsed !== null && elapsed >= SCAN_TIMEOUT_S) {
      this.pendingScan = null;
      this.scanMessage = "Object scan timed out";
    }
    return {
      pending: this.pendingScan !== null,
      text: this.scanMessage,
      elapsedS: this.pendingScan && elapsed !== null ? Math.floor(elapsed) : null,
    };
  }
  get clearStatus(): { pending: boolean } {
    if (this.pendingClear && this.port.now() >= this.pendingClear.deadline) {
      this.pendingClear = null;
      this.scanMessage = "Clear request timed out";
    }
    return { pending: this.pendingClear !== null };
  }
  clearObjects(): void {
    if (this.clearStatus.pending) return;
    const requestId = `clear-${++this.serial}`;
    this.pendingClear = { requestId, deadline: this.port.now() + SCAN_TIMEOUT_S };
    try {
      this.port.send(encodeSpatialScan(requestId, "clear"));
    } catch {
      this.pendingClear = null;
      this.scanMessage = "Could not clear objects";
    }
  }
  applyCatalogClear(clearRevision: number, sceneRevision: number): void {
    if (clearRevision <= this.clearRevision) return;
    this.clearRevision = clearRevision;
    this.clearedThrough = sceneRevision;
    this.supersededScan = this.pendingScan?.requestId ?? null;
    this.objects = this.objects.filter(box => box.state !== "observed");
    this.invalidateSource();
    if (this.scene) this.scene = { ...this.scene, objects: this.objects, points: EMPTY_POINTS };
    const keep = !!this.draftReference?.attachment_revision;
    if (!keep && this.draft) this.resetPlacement();
  }
  scanObjects(label?: string): void {
    if (this.scanStatus.pending) return;
    const requestId = `scan-${++this.serial}`;
    this.pendingScan = { requestId, startedAt: this.port.now() };
    this.scanMessage = "";
    try {
      this.port.send(encodeSpatialScan(requestId, "scan", true, label));
    } catch {
      this.pendingScan = null;
      this.scanMessage = "Could not send object scan";
    }
  }
  applyInteraction(state: InteractionState): void {
    if (this.interaction?.epoch === state.epoch && state.revision < this.interaction.revision) return;
    const previouslyOwned = this.owns();
    if (this.interaction && this.interaction.epoch !== state.epoch) {
      this.clearDraft();
      this.cancelAdvisoryPreview();
      this.pendingReset = null;
    }
    this.interaction = state;
    const authority = state.spatial_authority;
    this.reconcileExecute(this.port.now());
    if (authority && this.owns()) {
      this.sequence = Math.max(this.sequence, authority.sequence);
      if (this.releasePending && !this.releaseRequest) this.releaseDraft();
    }
    const target = this.draft && state.targets.find(t => t.domain === "object" && t.object_id === this.draft?.object_id);
    if (target?.phase === "staged" && !authority && this.draft && this.releaseRequest) {
      this.draft = { ...this.draft, position: [...target.position], orientation: [...target.orientation], target_revision: target.revision };
      this.staged = true;
      this.acquisition = this.releaseRequest = null;
      this.releasePending = false;
      this.releaseDeadline = null;
    } else if (previouslyOwned && !this.owns()) {
      this.clearDraft();
    }
  }
  applyInteractionResult(result: InteractionResult): void {
    if (result.status === "accepted" || result.epoch !== this.interaction?.epoch ||
        (result.request_id !== this.acquisition && result.request_id !== this.releaseRequest)) return;
    this.clearDraft();
    this.status = Object.freeze({
      text: `Could not move box: ${result.code.replace(/_/g, " ")}`,
      tone: "warning", glyph: "warning", terminal: true,
    });
  }
  get points() { return this.scene?.points ?? EMPTY_POINTS; }
  get editable(): boolean {
    return !!this.interaction && (!this.interaction.spatial_authority || this.owns());
  }
  get placingTarget(): SpatialPlacementTarget | null {
    const pending = this.pendingExecute;
    return pending && this.scene?.shared_frame_id === pending.reference.shared_frame_id &&
      this.scene.odom_reference_id === pending.reference.odom_reference_id ? pending.target : null;
  }
  private get motionAvailable(): boolean {
    return !!this.interaction && !this.interaction.authority && !this.interaction.motion_busy &&
      !this.pendingExecute && !this.task?.uncertain;
  }
  get placementPending(): boolean {
    return !!(this.pendingPreview || this.pendingExecute || this.pendingReset || this.preview?.advisory);
  }
  get previewTracksMotion(): boolean { return this.preview?.operation_id !== undefined; }
  get ownsArmPreview(): boolean {
    return this.previewTracksMotion || this.waitingForTrajectory?.operation_id !== undefined ||
      (this.task?.phase === "executing" && !this.task.outcome);
  }
  get activity(): "Executing" | "Planning" | undefined {
    if (this.previewTracksMotion || (this.task?.phase === "executing" && !this.task.outcome)) return "Executing";
    if (this.preview || this.waitingForTrajectory || this.pendingPreview ||
        (this.task && !this.task.outcome)) return "Planning";
  }
  get boxMenuAvailable(): boolean { return !!this.draft; }
  private get canReplaceTask(): boolean {
    return !!this.pendingExecute && !this.task?.uncertain;
  }
  updateHeldPose(pose: InteractionPose | null, measuredAt: number | null): void {
    this.heldPose = pose && measuredAt !== null ? { pose, measuredAt } : null;
  }
  get heldPoseFresh(): boolean {
    const age = this.heldPose ? this.port.now() - this.heldPose.measuredAt : Infinity;
    return age >= -.1 && age <= .5;
  }
  canPickup(objectId: string, revision: number): boolean {
    return !!this.scene && (this.motionAvailable || this.canReplaceTask) && !this.interaction?.authority &&
      !this.interaction?.spatial_authority && !this.heldObject &&
      (!this.draft || (this.staged && this.draft.object_id !== objectId)) &&
      (this.canReplaceTask || ((!this.preview || this.preview.advisory === true) && !this.waitingForTrajectory)) &&
      this.objects.some(object => object.object_id === objectId && object.observation_revision === revision &&
        object.state === "observed");
  }
  pickup(objectId: string, revision: number): boolean {
    if (!this.canPickup(objectId, revision)) return false;
    if (this.draft) this.resetPlacement();
    const attemptId = `pickup-${this.port.clientId()}-${++this.serial}`;
    return this.submitPhysical("pickup", attemptId, {
      object_id: objectId, observation_revision: revision, target_revision: 0, attempt_id: attemptId,
      shared_frame_id: this.scene!.shared_frame_id, odom_reference_id: this.scene!.odom_reference_id,
      epoch: this.interaction!.epoch,
    });
  }
  previewPickup(objectId: string, revision: number): boolean {
    if (!this.canPickup(objectId, revision)) return false;
    return this.submitPreview("preview_pickup", {
      object_id: objectId, observation_revision: revision, target_revision: 0,
      shared_frame_id: this.scene!.shared_frame_id, odom_reference_id: this.scene!.odom_reference_id,
      epoch: this.interaction!.epoch,
    });
  }
  private invalidateSource(): void {
    const pickupPreview = this.activePickupPreview ?? (
      this.pendingPreview?.reference.target_revision === 0 ? this.pendingPreview.reference : null
    );
    if (pickupPreview && (this.heldObject || !this.objects.some(box => box.object_id === pickupPreview.object_id &&
        box.observation_revision === pickupPreview.observation_revision && box.state === "observed"))) {
      this.cancelAdvisoryPreview();
    }
    const reference = this.draftReference;
    if (reference && !this.acquisition && this.placingTarget !== this.draft &&
        !this.sourceCurrent(reference)) this.resetPlacement();
  }
  private sourceCurrent(reference: SpatialPlacementReference): boolean {
    return reference.attachment_revision !== undefined
      ? this.heldObject?.state !== "lifting" &&
        this.heldObject?.attachment_revision === reference.attachment_revision &&
        this.heldObject.object_id === reference.object_id
      : this.heldObject?.object_id !== reference.object_id &&
        this.objects.some(box => box.object_id === reference.object_id &&
          box.observation_revision === reference.observation_revision && box.state === "observed");
  }
  canPlaceAction(action: SpatialPlacementAction): boolean {
    if (action === "reset") return !!this.draft;
    const reference = this.draftReference;
    if (!this.staged || this.interaction?.spatial_authority ||
        this.pendingReset || !reference || !this.sourceCurrent(reference) ||
        action === "pickup" || action === "preview_pickup") return false;
    if (reference.attachment_revision !== undefined && !this.heldPoseFresh) return false;
    if (action === "execute") {
      // Place is an admission request. The server checks current arm
      // ownership and readiness atomically with the staged target.
      return !this.stagedConsumed && !this.task?.uncertain &&
        !(this.pendingExecute?.action === "execute" &&
          this.pendingExecute.reference.object_id === this.draft?.object_id &&
          this.pendingExecute.reference.target_revision === this.draft?.target_revision);
    }
    // Preview is also server-admitted. Cached arm activity can outlive
    // the transient native operation that produced it.
    return !this.task?.uncertain;
  }
  begin(objectId: string, fromDraft = false): boolean {
    const object = this.heldObject?.object_id !== objectId
      ? this.objects.find(o => o.object_id === objectId && o.state === "observed") : undefined;
    const held = this.heldObject?.object_id === objectId && this.heldObject.state !== "lifting" &&
      this.heldPoseFresh ? this.heldObject : null;
    const state = this.interaction, scene = this.scene;
    const nextDraft = this.draft?.object_id === objectId ? this.draft : null;
    const pending = this.placingTarget?.object_id === objectId ? this.pendingExecute : null;
    const saved = fromDraft ? nextDraft ?? pending?.target : null;
    const savedReference = nextDraft ? this.draftReference : pending?.reference;
    const observationRevision = held?.observation_revision ?? object?.observation_revision ??
      (saved && savedReference ? savedReference.observation_revision : undefined);
    if (observationRevision === undefined || !state || !scene || !this.editable || this.acquisition) return false;
    const source = saved ?? (held ? this.heldPose?.pose : object);
    const box = held ? { label: held.label ?? "Held object", size: held.box_size } : object ?? saved;
    if (!source || !box) return false;
    if (this.draft && this.draft.object_id !== objectId) this.resetPlacement();
    this.cancelAdvisoryPreview();
    this.pendingReset = null;
    this.draftReference = {
      object_id: objectId, observation_revision: observationRevision,
      target_revision: 0, shared_frame_id: scene.shared_frame_id, odom_reference_id: scene.odom_reference_id,
      epoch: state.epoch, ...(held ? { attachment_revision: held.attachment_revision } : {}),
    };
    this.acquisition = this.draftAcquisition = `spatial-grab-${++this.serial}`; this.sequence = 0; this.staged = false; this.releasePending = false;
    this.lastRenewed = -Infinity;
    this.stagedConsumed = false;
    this.draft = { label: box.label, size: box.size, confidence: "confidence" in box ? box.confidence : undefined,
      display_bottom_extension_m: "display_bottom_extension_m" in box ? box.display_bottom_extension_m : undefined,
      object_id: objectId, position: [...source.position], orientation: [...source.orientation], target_revision: 0 };
    this.send({ action: "acquire", kind: "object_placement", object_id: objectId, source_id: "spatial", acquisition_id: this.acquisition }, this.acquisition);
    return true;
  }
  aim(pose: InteractionPose): void {
    if (!this.draft || !this.acquisition || this.releasePending) return;
    if (![...pose.position, ...pose.orientation].every(Number.isFinite) || Math.abs(Math.hypot(...pose.orientation) - 1) > .001) throw new Error("Invalid object pose");
    this.draft = { ...this.draft, position: [...pose.position], orientation: [...pose.orientation] };
    if (this.owns()) this.send({ action: "update", ...this.credentials(), position: pose.position, orientation: pose.orientation });
  }
  end(normal = true): void {
    if (!this.draft || !this.acquisition) return;
    if (!normal) {
      this.resetPlacement();
      return;
    }
    this.releasePending = true;
    this.releaseDeadline ??= this.port.now() + BOX_RELEASE_TIMEOUT_S;
    this.staged = false;
    if (this.owns()) this.releaseDraft();
  }
  private releaseDraft(): void {
    if (!this.draft || this.releaseRequest) return;
    this.releaseRequest = `spatial-release-${++this.serial}`;
    this.send({
      action: "release", ...this.credentials(),
      position: this.draft.position, orientation: this.draft.orientation,
    }, this.releaseRequest);
  }
  private clearDraft(): void {
    this.draft = null;
    this.draftReference = null;
    this.draftAcquisition = null;
    this.acquisition = this.releaseRequest = null;
    this.staged = this.releasePending = false;
    this.releaseDeadline = null;
  }
  execute(): boolean { return this.submitPlacement("execute"); }
  place(): boolean { return this.execute(); }
  previewPlacement(): boolean { return this.submitPlacement("preview"); }
  resetPlacement(): boolean {
    const draft = this.draft;
    if (!draft) return false;
    const acquisition = this.draftAcquisition;
    const reference = this.draftReference;
    const consumed = this.stagedConsumed;
    this.cancelAdvisoryPreview();
    this.clearDraft();
    if (!this.pendingExecute && !this.task?.uncertain) this.status = null;
    try {
      if (acquisition && !consumed) this.send({ action: "cancel_acquire", acquisition_id: acquisition });
      else if (reference && !consumed && draft.target_revision) {
        const requestId = `reset-${++this.serial}`;
        this.pendingReset = requestId;
        this.port.send(encodeSpatialIntent({ ...reference, request_id: requestId,
          action: "reset", target_revision: draft.target_revision }));
      }
    } catch {
      this.pendingReset = null;
    }
    return true;
  }
  private cancelAdvisoryPreview(): void {
    if (this.pendingPreview || this.preview?.advisory) this.status = null;
    this.pendingPreview = null;
    this.activePickupPreview = null;
    if (this.preview?.advisory) {
      this.preview = null;
      this.previewJoints = null;
    }
  }
  private submitPlacement(action: "execute" | "preview"): boolean {
    if (!this.draft || !this.draftReference) return false;
    this.cancelAdvisoryPreview();
    if (!this.canPlaceAction(action)) {
      this.explainUnavailablePlacement(action);
      return false;
    }
    const reference = { ...this.draftReference, target_revision: this.draft.target_revision };
    if (action === "execute") return this.submitPhysical(action, `execute-${++this.serial}`, reference);
    return this.submitPreview(action, reference);
  }
  private explainUnavailablePlacement(action: "execute" | "preview"): void {
    if (this.pendingExecute) {
      this.reconcileExecute(this.port.now());
      return;
    }
    const label = action === "execute" ? "Place" : "Preview";
    const reference = this.draftReference;
    const reason = this.releasePending
      ? `Box release is still being confirmed. Select ${label} again when ready.`
      : !reference || !this.sourceCurrent(reference)
        ? "The source changed. Detect the object and stage the box again."
        : this.stagedConsumed && action === "execute"
          ? "Place already used this target. Drag the box to stage it again."
          : this.task?.uncertain
            ? "Resolve the previous arm operation before placing."
            : this.interaction?.motion_busy || this.interaction?.authority
              ? `The arm is busy. Select ${label} again when it is ready.`
              : "The target is awaiting staging or fresh arm feedback.";
    this.setStatus(reason, true);
  }
  private submitPreview(action: "preview" | "preview_pickup", reference: SpatialPlacementReference): boolean {
    this.cancelSupersededPreview();
    const requestId = `${action}-${++this.serial}`;
    const label = action === "preview_pickup" ? "pickup" : "placement";
    this.pendingPreview = { requestId, reference, deadline: this.port.now() + PLACEMENT_PREVIEW_TIMEOUT_S };
    this.setStatus(`Planning ${label} preview`, false);
    try {
      this.port.send(encodeSpatialIntent({ ...reference, request_id: requestId, action }));
    } catch {
      this.cancelAdvisoryPreview();
      this.setStatus(`Could not send ${label} preview`, true);
      return false;
    }
    return true;
  }
  private submitPhysical(action: "execute" | "pickup", requestId: string, reference: SpatialPlacementReference): boolean {
    this.cancelSupersededPreview();
    const now = this.port.now();
    this.pendingExecute = { action, requestId, reference, target: action === "execute" ? this.draft : null,
      queryId: null, nextQuery: now + EXECUTE_REPLY_TIMEOUT_S, taskId: null };
    this.task = this.intentResult = null;
    this.setStatus(action === "pickup" ? "Submitting pickup" : "Submitting placement", false);
    try {
      this.port.send(encodeSpatialIntent({ ...reference, request_id: requestId, action }));
    } catch {
      // Delivery may have succeeded. Query this admission before accepting another command.
      this.pendingExecute.nextQuery = now;
    }
    return true;
  }
  private cancelSupersededPreview(): void {
    this.cancelAdvisoryPreview();
    const taskId = this.pendingExecute?.taskId ?? this.preview?.task_id ?? this.waitingForTrajectory?.task_id;
    if (taskId) {
      this.supersededTaskPreviews.add(taskId);
      if (this.supersededTaskPreviews.size > 64) this.supersededTaskPreviews.delete(this.supersededTaskPreviews.values().next().value!);
    }
    this.preview = this.waitingForTrajectory = this.previewJoints = null;
  }
  tick(deltaS: number, activeLocalized: boolean, rendered = true): void {
    const now = this.port.now();
    if (this.releaseDeadline !== null && now >= this.releaseDeadline) {
      this.resetPlacement();
      this.setStatus("Box release was not confirmed. Grab the object again.", true);
    }
    this.reconcileExecute(now);
    if (this.pendingPreview && now >= this.pendingPreview.deadline) {
      this.pendingPreview = null;
      this.setStatus("Placement preview timed out", true);
    }
    if (this.waitingForTrajectory && now >= this.waitingForTrajectory.deadline_ts) {
      this.finish("failed", this.waitingForTrajectory);
    }
    const p = this.preview;
    if (this.owns() && !this.releasePending && now - this.lastRenewed >= .1) { this.lastRenewed = now; this.send({ action: "renew", ...this.credentials() }); }
    if (!p) return;
    if (p.advisory && now >= p.deadline_ts) { this.finish("failed"); return; }
    // Suspended frames do not advance either visual timeline.
    const gap = this.lastTick === null ? 0 : now - this.lastTick; this.lastTick = now;
    if (!activeLocalized || !rendered || deltaS < 0 || deltaS > .25 || gap > .25 || !p.trajectory) return;
    const trajectory = p.trajectory;
    if (!trajectory.trajectory.length || trajectory.joint_names.length === 0) return;
    // The host renders the previous sample before this tick. Advisory playback
    // completes after displaying its endpoint; executed playback holds there.
    if (this.elapsed >= p.duration_s) {
      if (p.advisory) this.finish("completed");
      return;
    }
    this.elapsed += deltaS * (p.advisory ? 1 : EXECUTING_PREVIEW_SPEED);
    if (this.elapsed >= p.duration_s - 1e-9) this.elapsed = p.duration_s;
    const t = Math.min(1, this.elapsed / p.duration_s) * trajectory.duration;
    const points = trajectory.trajectory;
    const end = points.findIndex(point => point.time >= t);
    const b = points[end < 0 ? points.length - 1 : end], a = points[Math.max(0, (end < 0 ? points.length - 1 : end) - 1)];
    const blend = b.time === a.time ? 1 : Math.max(0, Math.min(1, (t - a.time) / (b.time - a.time)));
    this.previewJoints = Object.fromEntries(trajectory.joint_names.map((name, i) => [name, a.positions[i] + blend * (b.positions[i] - a.positions[i])]));
  }
  suspend(): void {
    this.resetPlacement();
    this.cancelAdvisoryPreview();
    if (this.preview) this.finish("failed", this.preview);
    if (this.waitingForTrajectory) this.finish("failed", this.waitingForTrajectory);
    this.lastTick = null;
  }
  reset(): void {
    this.pendingScan = this.pendingClear = null;
    this.clearRevision = 0;
    this.clearedThrough = -1;
    this.supersededScan = null;
    this.cameraView = null;
    this.pendingReset = null;
    this.scanMessage = "";
    this.cancelAdvisoryPreview();
    this.taskUpdates.clear();
    this.arrivedOperations.clear();
    if (this.pendingExecute) {
      this.pendingExecute.nextQuery = -Infinity;
      this.setStatus("Checking placement status", false);
    } else this.task = this.intentResult = this.status = null;
    this.preview = this.waitingForTrajectory = this.previewJoints = null;
    this.lastFinishedPreview = null;
    this.supersededTaskPreviews.clear();
    this.objects = [];
    this.scene = null;
    this.heldObject = this.heldPose = null;
    this.heldRevision = -1;
    this.clearDraft();
    this.interaction = null;
    this.lastTick = null;
  }
  private finish(status: "completed" | "failed", p = this.preview): void {
    if (!p) return;
    this.lastFinishedPreview = p.preview_id;
    if (this.preview?.preview_id === p.preview_id) {
      this.preview = null;
      this.previewJoints = null;
    }
    if (this.waitingForTrajectory?.preview_id === p.preview_id) this.waitingForTrajectory = null;
    if (p.advisory) {
      this.activePickupPreview = null;
      const label = p.target_revision === 0 ? "Pickup" : "Placement";
      this.setStatus(`${label} preview ${status === "completed" ? "complete" : "interrupted"}`, true, status === "completed");
    }
  }
  private owns(): boolean { const a = this.interaction?.spatial_authority; return !!a && a.client_id === this.port.clientId() && a.acquisition_id === this.acquisition; }
  private credentials() { return { lease_id: this.interaction!.spatial_authority!.lease_id, sequence: ++this.sequence }; }
  private send(value: Record<string, unknown>, requestId = `spatial-${++this.serial}`): void {
    if (this.interaction) this.port.send(JSON.stringify({
      type: "interaction_request", request_id: requestId, epoch: this.interaction.epoch, ...value,
    }) + "\n");
  }
}
