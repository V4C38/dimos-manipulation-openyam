import type { Vec3, Quat } from "../ClientContracts";
import type { BulkRef } from "../websocket/BulkTransfer";

export const SPATIAL_FEATURE_REVISION = 1;
export const MAX_WORKBENCH_DEPTH_POINTS = 2048;
export const SPATIAL_CLIENT_FEATURES = ["spatial_objects", "object_placement", "motion_preview"] as const;
export interface SpatialObject {
  object_id: string; observation_revision: number; label: string;
  position: Vec3; orientation: Quat; size: Vec3; timestamp: number;
  state: "observed" | "held" | "uncertain";
  confidence?: number;
  display_bottom_extension_m?: number;
}
export interface SpatialObjectPoint {
  object_id: string; position: Vec3; height_m: number;
}
export interface SpatialScene {
  type: "spatial_scene"; scene_revision: number; clear_revision?: number; shared_frame_id: string; odom_reference_id: string;
  objects_ref: BulkRef; cloud_ref?: BulkRef | null;
  objects?: readonly SpatialObject[]; points?: readonly SpatialObjectPoint[];
}
export interface PreviewIdentity {
  preview_id: string; plan_id: string; task_id: string; task_generation: number;
  target_revision: number; scene_revision: number; attachment_revision: number;
  model_signature: string; bulk_epoch: string;
}
export interface MotionPreview extends PreviewIdentity {
  type: "motion_preview"; duration_s: number; deadline_ts: number; trajectory_ref: BulkRef;
  advisory?: boolean;
  operation_id?: string;
  trajectory?: { joint_names: string[]; duration: number; trajectory: { time: number; positions: number[] }[] };
}
export interface SpatialIntentResult {
  type: "spatial_intent_result"; request_id: string; status: "accepted" | "busy" | "stale" | "rejected";
  task_id?: string | null; reason?: string;
}
export interface SpatialTask {
  type: "spatial_task"; task_id: string; phase: string; outcome?: string | null; reason?: string | null;
  uncertain?: boolean; revision?: number; arrived_operation_id?: string | null;
  object_release_verified?: boolean | null;
  placement_verified?: boolean | null;
  arm_recovery_verified?: boolean | null;
  resting_observation?: { object_id: string; observation_revision: number } | null;
}
export interface SpatialHeldObject {
  object_id: string; observation_revision: number; attachment_revision: number;
  box_size: Vec3; tcp_from_object: readonly (readonly number[])[];
  state: "held" | "uncertain" | "lifting";
  group_id: string;
  label?: string;
}
export interface SpatialHeldUpdate {
  type: "spatial_held_object";
  revision: number;
  held_object: SpatialHeldObject | null;
}
export interface SpatialScanResult {
  type: "spatial_scan_result";
  request_id: string;
  action?: "scan" | "clear";
  status: "completed" | "failed";
  count?: number;
  reason?: string;
}
export interface WorkbenchCameraView {
  type: "workbench_camera_view";
  camera_intrinsics: { width: number; height: number; fx: number; fy: number; cx: number; cy: number };
  camera_optical_pose?: { position: Vec3; orientation: Quat };
  depth_ref?: BulkRef;
  bench_top_z_m?: number;
  depth_points?: readonly Vec3[];
}
export type SpatialOutbound = SpatialScene | MotionPreview | SpatialIntentResult | SpatialTask | SpatialHeldUpdate | SpatialScanResult | WorkbenchCameraView;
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
  if (r.confidence !== undefined && (num(r.confidence) < 0 || num(r.confidence) > 1)) throw new Error("Invalid detection confidence");
  if (r.display_bottom_extension_m !== undefined && num(r.display_bottom_extension_m) < 0) throw new Error("Invalid display bottom extension");
  if (!["observed", "held", "uncertain"].includes(String(r.state))) throw new Error("Invalid spatial state");
  return r as unknown as SpatialObject;
}
export function validateSpatialPoint(v: unknown): Vec3 { return vector(v, 3) as Vec3; }
export function validateSpatialObjectPoint(v: unknown): SpatialObjectPoint {
  const r = obj(v); str(r.object_id); validateSpatialPoint(r.position); num(r.height_m);
  return r as unknown as SpatialObjectPoint;
}
export function decodeSpatial(r: Record<string, unknown>): SpatialOutbound {
  if (r.type === "workbench_camera_view") {
    const intrinsics = obj(r.camera_intrinsics);
    if (["width", "height", "fx", "fy"].some(key => num(intrinsics[key]) <= 0)) throw new Error("Invalid workbench camera intrinsics");
    num(intrinsics.cx); num(intrinsics.cy);
    if (r.camera_optical_pose !== undefined) {
      const pose = obj(r.camera_optical_pose);
      vector(pose.position, 3);
      if (Math.abs(Math.hypot(...vector(pose.orientation, 4)) - 1) > 1e-5) throw new Error("Invalid workbench camera optical orientation");
    }
    if (r.depth_ref !== undefined) ref(r.depth_ref);
    if (r.depth_ref !== undefined || r.depth_points !== undefined) num(r.bench_top_z_m);
    if (r.depth_points !== undefined) {
      if (!Array.isArray(r.depth_points) || r.depth_points.length > MAX_WORKBENCH_DEPTH_POINTS) throw new Error("Workbench depth budget exceeded");
      r.depth_points.forEach(validateSpatialPoint);
    }
  } else if (r.type === "spatial_scene") {
    rev(r.scene_revision); if (r.clear_revision !== undefined) rev(r.clear_revision); str(r.shared_frame_id); str(r.odom_reference_id); ref(r.objects_ref); if (r.cloud_ref != null) ref(r.cloud_ref);
    if (r.objects !== undefined) { if (!Array.isArray(r.objects) || r.objects.length > 256) throw new Error("Spatial object budget exceeded"); r.objects.forEach(validateSpatialObject); }
    if (r.points !== undefined) { if (!Array.isArray(r.points) || r.points.length > 4000) throw new Error("Spatial cloud budget exceeded"); r.points.forEach(validateSpatialObjectPoint); }
  } else if (r.type === "motion_preview") {
    for (const k of ["preview_id", "plan_id", "task_id", "model_signature", "bulk_epoch"]) str(r[k]);
    for (const k of ["task_generation", "target_revision", "scene_revision", "attachment_revision"]) rev(r[k]);
    if (num(r.duration_s) <= 0 || (r.advisory === true && num(r.duration_s) > 5)) throw new Error("Invalid preview duration");
    num(r.deadline_ts); ref(r.trajectory_ref);
    if (r.advisory !== undefined && typeof r.advisory !== "boolean") throw new Error("Invalid advisory preview");
    if (r.advisory !== true) str(r.operation_id);
    else if (r.operation_id !== undefined) throw new Error("Advisory previews cannot claim a native operation");
  } else if (r.type === "spatial_intent_result") {
    str(r.request_id); if (!["accepted", "busy", "stale", "rejected"].includes(String(r.status))) throw new Error("Invalid intent status");
    if (r.task_id != null) str(r.task_id);
    if (r.reason != null && r.reason !== "") str(r.reason);
  } else if (r.type === "spatial_scan_result") {
    str(r.request_id);
    if (r.status !== "completed" && r.status !== "failed") throw new Error("Invalid scan status");
    if (r.action !== undefined && r.action !== "scan" && r.action !== "clear") throw new Error("Invalid scan action");
    if (r.count !== undefined) rev(r.count);
    if (r.reason !== undefined) str(r.reason);
  } else if (r.type === "spatial_held_object") {
    rev(r.revision);
    if (r.held_object !== null) {
      const held = obj(r.held_object);
      str(held.object_id); str(held.group_id);
      rev(held.observation_revision);
      rev(held.attachment_revision);
      if (held.label !== undefined) str(held.label);
      if (vector(held.box_size, 3).some(n => n <= 0)) throw new Error("Invalid held box size");
      if (!["held", "uncertain", "lifting"].includes(String(held.state)) || !Array.isArray(held.tcp_from_object) ||
          held.tcp_from_object.length !== 4) throw new Error("Invalid held attachment");
      held.tcp_from_object.forEach(row => vector(row, 4));
    }
  } else if (r.type === "spatial_task") {
    str(r.task_id); str(r.phase);
    if (r.revision !== undefined) rev(r.revision);
    if (r.arrived_operation_id != null) str(r.arrived_operation_id);
    for (const key of ["object_release_verified", "placement_verified", "arm_recovery_verified"]) {
      if (r[key] != null && typeof r[key] !== "boolean") throw new Error("Invalid task verification");
    }
    if (r.resting_observation != null) {
      const observation = obj(r.resting_observation);
      str(observation.object_id); rev(observation.observation_revision);
    }
    if (r.uncertain !== undefined && typeof r.uncertain !== "boolean") throw new Error("Invalid task uncertainty");
  }
  else throw new Error("Unknown spatial message");
  return r as unknown as SpatialOutbound;
}
export function encodeSpatialScan(
  requestId: string, action: "scan" | "clear" | "depth" = "scan", enabled = true, label?: string,
): string {
  return JSON.stringify({
    type: "spatial_scan_request", request_id: str(requestId), action, enabled,
    label: label === undefined ? undefined : str(label),
  }) + "\n";
}
export type SpatialPlacementAction = "execute" | "preview" | "reset" | "pickup" | "preview_pickup";
export interface SpatialPlacementReference {
  object_id: string; observation_revision: number; target_revision: number;
  shared_frame_id: string; odom_reference_id: string; epoch: string;
  attachment_revision?: number; attempt_id?: string;
}
export function encodeSpatialIntent(request: SpatialPlacementReference & { request_id: string; action?: SpatialPlacementAction | "status" }): string {
  for (const k of ["request_id", "object_id", "shared_frame_id", "odom_reference_id", "epoch"] as const) str(request[k]);
  rev(request.observation_revision); rev(request.target_revision);
  if (request.attachment_revision !== undefined) rev(request.attachment_revision);
  if (request.attempt_id !== undefined) str(request.attempt_id);
  return JSON.stringify({ type: "spatial_intent_request", ...request }) + "\n";
}
