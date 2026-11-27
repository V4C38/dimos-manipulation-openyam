import type { Vec3, Quat } from "../ClientContracts";
import type { BulkRef } from "../websocket/BulkTransfer";

export const SPATIAL_FEATURE_REVISION = 1;
export const SPATIAL_CLIENT_FEATURES = ["spatial_objects", "object_placement", "motion_preview"] as const;
export interface SpatialObject {
  object_id: string; observation_revision: number; label: string;
  position: Vec3; orientation: Quat; size: Vec3; timestamp: number;
  state: "observed" | "held" | "uncertain";
}
export interface SpatialScene {
  type: "spatial_scene"; scene_revision: number; shared_frame_id: string; odom_reference_id: string;
  objects_ref: BulkRef; cloud_ref?: BulkRef | null;
  objects?: readonly SpatialObject[]; points?: readonly Vec3[];
}
export interface PreviewIdentity {
  preview_id: string; plan_id: string; task_id: string; task_generation: number;
  target_revision: number; scene_revision: number; attachment_revision: number;
  model_signature: string; bulk_epoch: string;
}
export interface MotionPreview extends PreviewIdentity {
  type: "motion_preview"; duration_s: number; deadline_ts: number; trajectory_ref: BulkRef;
  trajectory?: { joint_names: string[]; duration: number; trajectory: { time: number; positions: number[] }[] };
}
export interface SpatialIntentResult {
  type: "spatial_intent_result"; request_id: string; status: "accepted" | "busy" | "stale" | "rejected";
  task_id?: string; reason?: string;
}
export interface SpatialTask {
  type: "spatial_task"; task_id: string; phase: string; outcome?: string | null; reason?: string | null;
}
export type SpatialOutbound = SpatialScene | MotionPreview | SpatialIntentResult | SpatialTask;
function obj(v: unknown): Record<string, unknown> { if (!v || typeof v !== "object" || Array.isArray(v)) throw new Error("Invalid spatial object"); return v as Record<string, unknown>; }
function str(v: unknown): string { if (typeof v !== "string" || !v.length || v.length > 256) throw new Error("Invalid spatial string"); return v; }
function num(v: unknown): number { if (typeof v !== "number" || !Number.isFinite(v)) throw new Error("Invalid spatial number"); return v; }
function rev(v: unknown): number { const n = num(v); if (!Number.isSafeInteger(n) || n < 0) throw new Error("Invalid spatial revision"); return n; }
function vector(v: unknown, n: number): number[] { if (!Array.isArray(v) || v.length !== n) throw new Error("Invalid spatial vector"); return v.map(num); }
function ref(v: unknown): BulkRef { const r = obj(v); str(r.epoch); str(r.id); if (typeof r.revision === "string") str(r.revision); else rev(r.revision); return r as unknown as BulkRef; }
export function validateSpatialObject(v: unknown): SpatialObject {
  const r = obj(v); str(r.object_id); rev(r.observation_revision); str(r.label); vector(r.position, 3);
  const q = vector(r.orientation, 4); if (Math.abs(Math.hypot(...q) - 1) > 1e-3) throw new Error("Spatial quaternion must be normalized");
  if (vector(r.size, 3).some(n => n <= 0)) throw new Error("Spatial size must be positive"); num(r.timestamp);
  if (!["observed", "held", "uncertain"].includes(String(r.state))) throw new Error("Invalid spatial state");
  return r as unknown as SpatialObject;
}
export function validateSpatialPoint(v: unknown): Vec3 { return vector(v, 3) as Vec3; }
export function decodeSpatial(r: Record<string, unknown>): SpatialOutbound {
  if (r.type === "spatial_scene") {
    rev(r.scene_revision); str(r.shared_frame_id); str(r.odom_reference_id); ref(r.objects_ref); if (r.cloud_ref != null) ref(r.cloud_ref);
    if (r.objects !== undefined) { if (!Array.isArray(r.objects) || r.objects.length > 256) throw new Error("Spatial object budget exceeded"); r.objects.forEach(validateSpatialObject); }
    if (r.points !== undefined) { if (!Array.isArray(r.points) || r.points.length > 4000) throw new Error("Spatial cloud budget exceeded"); r.points.forEach(validateSpatialPoint); }
  } else if (r.type === "motion_preview") {
    for (const k of ["preview_id", "plan_id", "task_id", "model_signature", "bulk_epoch"]) str(r[k]);
    for (const k of ["task_generation", "target_revision", "scene_revision", "attachment_revision"]) rev(r[k]);
    if (num(r.duration_s) <= 0 || num(r.duration_s) > 5) throw new Error("Invalid preview duration"); num(r.deadline_ts); ref(r.trajectory_ref);
  } else if (r.type === "spatial_intent_result") {
    str(r.request_id); if (!["accepted", "busy", "stale", "rejected"].includes(String(r.status))) throw new Error("Invalid intent status");
    if (r.task_id !== undefined) str(r.task_id);
  } else if (r.type === "spatial_task") { str(r.task_id); str(r.phase); }
  else throw new Error("Unknown spatial message");
  return r as unknown as SpatialOutbound;
}
export function encodeSpatialIntent(request: { request_id: string; object_id: string; observation_revision: number; target_revision: number; shared_frame_id: string; odom_reference_id: string; epoch: string }): string {
  for (const k of ["request_id", "object_id", "shared_frame_id", "odom_reference_id", "epoch"] as const) str(request[k]);
  rev(request.observation_revision); rev(request.target_revision);
  return JSON.stringify({ type: "spatial_intent_request", ...request }) + "\n";
}
export function encodePreviewReceipt(identity: PreviewIdentity, status: "completed" | "failed"): string {
  return JSON.stringify({ type: "motion_preview_receipt_request", ...identity, status }) + "\n";
}
