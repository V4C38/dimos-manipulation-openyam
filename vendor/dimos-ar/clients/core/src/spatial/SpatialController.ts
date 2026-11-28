import type { InteractionPose, InteractionResult, InteractionState } from "../ClientContracts";
import type { SpatialObject, SpatialOutbound, SpatialScene, MotionPreview, SpatialTask, SpatialIntentResult, SpatialPlacementAction, SpatialPlacementReference, SpatialObjectPoint, SpatialHeldObject, WorkbenchCameraView } from "./SpatialProtocol";
import { encodePreviewReceipt, encodeSpatialIntent, encodeSpatialScan } from "./SpatialProtocol";
interface Port { send(text: string): void; now(): number; clientId(): string | null; }
export interface SpatialStatus { text: string; tone: "neutral" | "success" | "warning" | "danger"; glyph: "busy" | "check" | "warning" | "cross"; terminal: boolean; }
export interface SpatialScanStatus { pending: boolean; text: string; elapsedS: number | null; }
const EMPTY_POINTS: readonly SpatialObjectPoint[] = [];
const SCAN_TIMEOUT_S = 90;
const PLACEMENT_PREVIEW_TIMEOUT_S = 90;
const EXECUTE_REPLY_TIMEOUT_S = 5;
const RECONCILE_INTERVAL_S = 3;
type PendingExecute = {
  requestId: string;
  action: "execute" | "pickup";
  reference: SpatialPlacementReference;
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
  private readonly taskUpdates = new Map<string, Readonly<SpatialTask>>();
  draft: (InteractionPose & { object_id: string; target_revision: number }) | null = null;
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
      if (!message.advisory && (this.supersededTaskPreviews.has(message.task_id) ||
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

  private setStatus(text: string, terminal: boolean, success = false): void {
    this.status = Object.freeze({
      text, terminal, tone: terminal ? success ? "success" : "warning" : "neutral",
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
      if (pending.action === "execute") this.stagedConsumed = true;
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
    const terminal = !!message.outcome;
    const success = ["completed", "succeeded", "success", "placed", "held"].includes(message.outcome ?? "");
    const label = (message.outcome || message.phase).replace(/_/g, " ");
    const title = this.pendingExecute?.action === "pickup" ? "Pickup" : "Placement";
    this.setStatus(`${title}: ${label}${message.reason ? ": " + message.reason : ""}`, terminal, success);
    if (terminal) {
      if (this.preview?.task_id === message.task_id ||
          this.waitingForTrajectory?.task_id === message.task_id) {
        this.preview = this.waitingForTrajectory = this.previewJoints = null;
        this.lastTick = null;
      }
      this.pendingExecute = null;
      if (success) this.clearDraft();
      else this.invalidateSource();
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
  scanObjects(): void {
    if (this.scanStatus.pending) return;
    const requestId = `scan-${++this.serial}`;
    this.pendingScan = { requestId, startedAt: this.port.now() };
    this.scanMessage = "";
    try {
      this.port.send(encodeSpatialScan(requestId));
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
    const authority = state.authority;
    this.reconcileExecute(this.port.now());
    if (state.motion_busy && this.acquisition) { this.clearDraft(); return; }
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
    return !!this.interaction && !this.interaction.motion_busy &&
      (!this.interaction.authority || this.owns()) && !this.pendingExecute && !this.task?.uncertain;
  }
  get placementPending(): boolean {
    return !!(this.pendingPreview || this.pendingExecute || this.pendingReset || this.preview?.advisory);
  }
  get activity(): string | undefined {
    if (this.task?.phase === "executing" && !this.task.outcome) return "Executing";
    if (this.preview || this.waitingForTrajectory) return "Previewing";
    if (this.pendingPreview) return "Planning";
    if (!this.task || this.task.outcome) return undefined;
    const phase = this.task.phase.replace(/_/g, " ");
    return phase.charAt(0).toUpperCase() + phase.slice(1);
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
    return !!this.scene && (this.editable || this.canReplaceTask) && !this.interaction?.authority && !this.heldObject &&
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
    if (!reference || this.pendingExecute) return;
    const current = reference.attachment_revision !== undefined
      ? this.heldObject?.state === "held" && this.heldObject.attachment_revision === reference.attachment_revision &&
        this.heldObject.object_id === reference.object_id
      : (!this.heldObject || this.heldObject.object_id !== reference.object_id) &&
        this.objects.some(box => box.object_id === reference.object_id &&
          box.observation_revision === reference.observation_revision && box.state === "observed");
    if (!current) this.resetPlacement();
  }
  canPlaceAction(action: SpatialPlacementAction): boolean {
    if (action === "reset") return !!this.draft;
    if (!this.staged || (!this.editable && !this.canReplaceTask) || this.pendingReset || action === "pickup" || action === "preview_pickup") return false;
    if (this.draftReference?.attachment_revision !== undefined && !this.heldPoseFresh) return false;
    if (action === "execute" && this.pendingExecute?.action === "execute" &&
        this.pendingExecute.reference.object_id === this.draft?.object_id &&
        this.pendingExecute.reference.target_revision === this.draft?.target_revision) return false;
    return (action === "preview" || !this.stagedConsumed) &&
      (this.canReplaceTask || ((!this.preview || this.preview.advisory === true) && !this.waitingForTrajectory));
  }
  begin(objectId: string, fromDraft = false): boolean {
    const object = this.objects.find(o => o.object_id === objectId && o.state === "observed");
    const held = this.heldObject?.object_id === objectId && this.heldObject.state === "held" &&
      this.heldPoseFresh ? this.heldObject : null;
    const state = this.interaction, scene = this.scene;
    if ((!held && (!object || this.heldObject)) || !state || !scene || !this.editable || state.authority ||
        this.acquisition || (this.preview && !this.preview.advisory) || this.waitingForTrajectory) return false;
    if (this.draft && this.draft.object_id !== objectId) this.resetPlacement();
    this.cancelAdvisoryPreview();
    this.pendingReset = null;
    const source = fromDraft && this.draft?.object_id === objectId ? this.draft : held ? this.heldPose!.pose : object!;
    this.draftReference = {
      object_id: objectId, observation_revision: held?.observation_revision ?? object!.observation_revision,
      target_revision: 0, shared_frame_id: scene.shared_frame_id, odom_reference_id: scene.odom_reference_id,
      epoch: state.epoch, ...(held ? { attachment_revision: held.attachment_revision } : {}),
    };
    this.acquisition = this.draftAcquisition = `spatial-grab-${++this.serial}`; this.sequence = 0; this.staged = false; this.releasePending = false;
    this.lastRenewed = -Infinity;
    this.stagedConsumed = false;
    this.draft = { object_id: objectId, position: [...source.position], orientation: [...source.orientation], target_revision: 0 };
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
    if (!this.draft || !this.draftReference || !this.canPlaceAction(action)) return false;
    const reference = { ...this.draftReference, target_revision: this.draft.target_revision };
    if (action === "execute") return this.submitPhysical(action, `execute-${++this.serial}`, reference);
    return this.submitPreview(action, reference);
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
    this.pendingExecute = { action, requestId, reference, queryId: null, nextQuery: now + EXECUTE_REPLY_TIMEOUT_S, taskId: null };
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
    if (now >= p.deadline_ts) { this.finish("failed"); return; }
    // A resumed/suspended frame loop must never turn wall time into presentation evidence.
    const gap = this.lastTick === null ? 0 : now - this.lastTick; this.lastTick = now;
    if (!activeLocalized || !rendered || deltaS < 0 || deltaS > .25 || gap > .25 || !p.trajectory) return;
    const trajectory = p.trajectory;
    if (!trajectory.trajectory.length || trajectory.joint_names.length === 0) return;
    // The host rendered the previous joint sample before this tick. Completion
    // requires a later active frame that actually displayed the endpoint.
    const endpointWasRendered = this.elapsed >= p.duration_s;
    this.elapsed += deltaS;
    if (this.elapsed >= p.duration_s - 1e-9) this.elapsed = p.duration_s;
    const t = Math.min(1, this.elapsed / p.duration_s) * trajectory.duration;
    const points = trajectory.trajectory;
    const end = points.findIndex(point => point.time >= t);
    const b = points[end < 0 ? points.length - 1 : end], a = points[Math.max(0, (end < 0 ? points.length - 1 : end) - 1)];
    const blend = b.time === a.time ? 1 : Math.max(0, Math.min(1, (t - a.time) / (b.time - a.time)));
    this.previewJoints = Object.fromEntries(trajectory.joint_names.map((name, i) => [name, a.positions[i] + blend * (b.positions[i] - a.positions[i])]));
    if (endpointWasRendered) this.finish("completed");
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
    const { preview_id, plan_id, task_id, task_generation, target_revision, scene_revision, attachment_revision, model_signature, bulk_epoch } = p;
    if (!p.advisory) {
      try {
        this.port.send(encodePreviewReceipt({ preview_id, plan_id, task_id, task_generation, target_revision, scene_revision, attachment_revision, model_signature, bulk_epoch }, status));
      } catch {
        // The task fence expires if the presentation receipt cannot be delivered.
      }
    } else {
      this.activePickupPreview = null;
      const label = p.target_revision === 0 ? "Pickup" : "Placement";
      this.setStatus(`${label} preview ${status === "completed" ? "complete" : "interrupted"}`, true, status === "completed");
    }
  }
  private owns(): boolean { const a = this.interaction?.authority; return !!a && a.client_id === this.port.clientId() && a.acquisition_id === this.acquisition; }
  private credentials() { return { lease_id: this.interaction!.authority!.lease_id, sequence: ++this.sequence }; }
  private send(value: Record<string, unknown>, requestId = `spatial-${++this.serial}`): void {
    if (this.interaction) this.port.send(JSON.stringify({
      type: "interaction_request", request_id: requestId, epoch: this.interaction.epoch, ...value,
    }) + "\n");
  }
}
