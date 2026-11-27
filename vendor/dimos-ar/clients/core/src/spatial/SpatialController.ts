import type { InteractionPose, InteractionState } from "../ClientContracts";
import type { SpatialObject, SpatialOutbound, SpatialScene, MotionPreview, SpatialTask, SpatialIntentResult } from "./SpatialProtocol";
import { encodePreviewReceipt, encodeSpatialIntent } from "./SpatialProtocol";
interface Port { send(text: string): void; now(): number; clientId(): string | null; }
export interface SpatialStatus { text: string; tone: "neutral" | "success" | "warning" | "danger"; glyph: "busy" | "check" | "warning" | "cross"; terminal: boolean; }
/** Spatial drafts use the existing interaction authority and never dispatch motion. */
export class SpatialController {
  objects: readonly SpatialObject[] = [];
  scene: SpatialScene | null = null;
  task: Readonly<SpatialTask> | null = null;
  intentResult: Readonly<SpatialIntentResult> | null = null;
  status: Readonly<SpatialStatus> | null = null;
  private acceptedTaskId: string | null = null;
  draft: (InteractionPose & { object_id: string; target_revision: number }) | null = null;
  previewJoints: Record<string, number> | null = null;
  private interaction: InteractionState | null = null;
  private preview: MotionPreview | null = null;
  private elapsed = 0;
  private lastTick: number | null = null;
  private serial = 0;
  private acquisition: string | null = null;
  private sequence = 0;
  private staged = false;
  private releasePending = false;
  private lastRenewed = -Infinity;
  constructor(private readonly port: Port) {}
  apply(message: SpatialOutbound): void {
    if (message.type === "spatial_intent_result") {
      this.intentResult = Object.freeze({...message});
      const accepted = message.status === "accepted";
      if (accepted && message.task_id) { this.acceptedTaskId = message.task_id; if (this.task?.task_id !== message.task_id) this.task = null; }
      this.status = Object.freeze({text: accepted ? "Placement accepted" : `Place ${message.status}${message.reason ? ": " + message.reason : ""}`, tone: accepted ? "neutral" : "warning", glyph: accepted ? "busy" : "warning", terminal: !accepted});
    } else if (message.type === "spatial_task") {
      if (this.acceptedTaskId && message.task_id !== this.acceptedTaskId) return;
      this.task = Object.freeze({...message});
      const terminal = !!message.outcome;
      const success = ["completed", "succeeded", "success", "placed"].includes(message.outcome ?? "");
      const label = (message.outcome || message.phase).replace(/_/g, " ");
      this.status = Object.freeze({text: `Placement: ${label}${message.reason ? ": " + message.reason : ""}`, tone: terminal ? success ? "success" : "warning" : "neutral", glyph: terminal ? success ? "check" : "warning" : "busy", terminal});
    } else if (message.type === "spatial_scene") {
      if (this.scene && message.shared_frame_id === this.scene.shared_frame_id && message.odom_reference_id === this.scene.odom_reference_id && message.scene_revision < this.scene.scene_revision) return;
      if (this.scene && (message.shared_frame_id !== this.scene.shared_frame_id || message.odom_reference_id !== this.scene.odom_reference_id)) this.suspend();
      if (message.objects) { this.scene = message; this.objects = Object.freeze(message.objects.map(o => Object.freeze({ ...o, position: [...o.position], orientation: [...o.orientation], size: [...o.size] }) as SpatialObject)); }
    } else if (message.type === "motion_preview") {
      this.preview = message; this.elapsed = 0; this.lastTick = null;
      const first = message.trajectory?.trajectory[0];
      this.previewJoints = first ? Object.fromEntries(message.trajectory!.joint_names.map((name, i) => [name, first.positions[i]])) : null;
    }
  }
  applyInteraction(state: InteractionState): void {
    this.interaction = state;
    const authority = state.authority;
    if (authority?.acquisition_id === this.acquisition && authority.client_id === this.port.clientId()) this.sequence = Math.max(this.sequence, authority.sequence);
    const target = state.targets.find(t => (t as unknown as {object_id?: string}).object_id === this.draft?.object_id);
    if (target && this.draft) {
      this.draft.target_revision = target.revision;
      if (this.releasePending && target.phase === "staged" && !authority) { this.staged = true; this.releasePending = false; }
    }
    if (state.motion_busy) this.draft = null;
  }
  get points() { return this.scene?.points ?? []; }
  get editable(): boolean { return !!this.interaction && !this.interaction.motion_busy && (!this.interaction.authority || this.owns()); }
  begin(objectId: string): boolean {
    const object = this.objects.find(o => o.object_id === objectId), state = this.interaction;
    if (!object || !state || state.motion_busy || state.authority) return false;
    this.acquisition = `spatial-${++this.serial}`; this.sequence = 0; this.staged = false; this.releasePending = false;
    this.draft = { object_id: objectId, position: [...object.position], orientation: [...object.orientation], target_revision: 0 };
    this.send({ action: "acquire", kind: "object_placement", object_id: objectId, source_id: "spatial", acquisition_id: this.acquisition });
    return true;
  }
  aim(pose: InteractionPose): void {
    if (!this.draft || !this.owns()) return;
    if (![...pose.position, ...pose.orientation].every(Number.isFinite) || Math.abs(Math.hypot(...pose.orientation) - 1) > .001) throw new Error("Invalid object pose");
    this.draft = { ...this.draft, position: [...pose.position], orientation: [...pose.orientation] };
    this.send({ action: "update", ...this.credentials(), position: pose.position, orientation: pose.orientation });
  }
  end(normal = true): void {
    if (!this.draft || !this.acquisition) return;
    if (this.owns()) this.send({ action: normal ? "release" : "cancel", ...this.credentials(), ...(normal ? { position: this.draft.position, orientation: this.draft.orientation } : {}) });
    else if (this.acquisition) this.send({ action: "cancel_acquire", acquisition_id: this.acquisition });
    this.releasePending = normal && this.owns();
    this.staged = false;
    this.acquisition = null;
    if (!this.releasePending) this.draft = null;
  }
  place(): boolean {
    const draft = this.draft, scene = this.scene, object = this.objects.find(o => o.object_id === draft?.object_id);
    if (!draft || !scene || !object || !this.staged || !draft.target_revision || this.interaction?.motion_busy) return false;
    this.port.send(encodeSpatialIntent({ request_id: `place-${++this.serial}`, object_id: draft.object_id,
      observation_revision: object.observation_revision, target_revision: draft.target_revision,
      shared_frame_id: scene.shared_frame_id, odom_reference_id: scene.odom_reference_id, epoch: this.interaction!.epoch }));
    this.staged = false;
    return true;
  }
  tick(deltaS: number, activeLocalized: boolean, rendered = true): void {
    const p = this.preview, now = this.port.now();
    if (this.owns() && now - this.lastRenewed >= .1) { this.lastRenewed = now; this.send({ action: "renew", ...this.credentials() }); }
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
  suspend(): void { this.end(false); this.draft = null; this.staged = false; this.releasePending = false; if (this.preview) this.finish("failed"); this.lastTick = null; }
  reset(): void { this.task = null; this.intentResult = null; this.status = null; this.acceptedTaskId = null; this.preview = null; this.previewJoints = null; this.objects = []; this.scene = null; this.draft = null; this.interaction = null; this.acquisition = null; this.staged = false; this.releasePending = false; this.lastTick = null; }
  private finish(status: "completed" | "failed"): void {
    const p = this.preview; if (!p) return;
    const { preview_id, plan_id, task_id, task_generation, target_revision, scene_revision, attachment_revision, model_signature, bulk_epoch } = p;
    this.port.send(encodePreviewReceipt({ preview_id, plan_id, task_id, task_generation, target_revision, scene_revision, attachment_revision, model_signature, bulk_epoch }, status)); this.preview = null;
  }
  private owns(): boolean { const a = this.interaction?.authority; return !!a && a.client_id === this.port.clientId() && a.acquisition_id === this.acquisition; }
  private credentials() { return { lease_id: this.interaction!.authority!.lease_id, sequence: ++this.sequence }; }
  private send(value: Record<string, unknown>): void { if (this.interaction) this.port.send(JSON.stringify({ type: "interaction_request", request_id: `spatial-${++this.serial}`, epoch: this.interaction.epoch, ...value }) + "\n"); }
}
