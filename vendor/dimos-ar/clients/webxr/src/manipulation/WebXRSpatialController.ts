import * as THREE from "three";
import type { Quat, Vec3, ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import { clientTrackingToMapPose, type ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { ManipulationGesture } from "@dimos-ar-client/manipulation/ManipulationInput";
import { SpatialPreviewRenderer } from "./SpatialPreviewRenderer";
import type { ManipulationState } from "@dimos-ar-client/manipulation/ManipulationTypes";
import { SpatialObjectRenderer, type SpatialBox, type SpatialDraft } from "./SpatialObjectRenderer";
import { webxrToClientTrackingPose } from "../utilities/WebXRCoordinates";

export interface SpatialInteractionPort {
  readonly objects: readonly SpatialBox[];
  readonly draft: SpatialDraft | null;
  readonly editable: boolean;
  readonly points?: readonly Vec3[];
  readonly previewJoints: Readonly<Record<string,number>> | null;
  begin(objectId: string): boolean;
  aim(pose: {position: Vec3; orientation: Quat}): void;
  end(normal: boolean): void;
  place(): void;
  tick(deltaS: number, activeLocalized: boolean, rendered?: boolean): void;
  suspend(): void;
}

/** Host input only: authority, revisions and Place consumption remain portable/server-owned. */
export class WebXRSpatialController {
  readonly renderer = new SpatialObjectRenderer();
  readonly object = this.renderer.object;
  private readonly preview = new SpatialPreviewRenderer();
  private readonly gesture = new ManipulationGesture();
  constructor(private readonly core: SpatialInteractionPort, private readonly origin: () => ReadonlyFacts<ClientTrackingOrigin> | null, private readonly now: () => number, private readonly state: () => ReadonlyFacts<ManipulationState> | null) {this.object.add(this.preview.object); }
  owns(target: THREE.Object3D): boolean { return this.renderer.owns(target); }
  begin(target: THREE.Object3D, position: Vec3, orientation: Quat): boolean {
    const origin = this.origin(); if (!origin || !this.core.editable) return false;
    if (target.userData.spatialPlace) { this.core.place(); return false; }
    const id = target.userData.spatialObjectId as string;
    if (!this.core.begin(id)) return false;
    target.updateWorldMatrix(true,false);
    this.gesture.begin(webxrToClientTrackingPose({position,orientation}),webxrToClientTrackingPose({position:target.getWorldPosition(new THREE.Vector3()).toArray() as Vec3,orientation:target.getWorldQuaternion(new THREE.Quaternion()).toArray() as Quat}),this.now());
    return true;
  }
  hold(position: Vec3, orientation: Quat): void {
    const origin = this.origin(); if (!origin) {this.end(false);return;}
    const pose = this.gesture.hold(webxrToClientTrackingPose({position,orientation}),this.now());
    if (pose) this.core.aim(clientTrackingToMapPose(pose,origin));
  }
  end(normal: boolean): void { this.gesture.end(); this.core.end(normal); }
  tick(deltaS: number, active: boolean): void {
    this.preview.apply(this.state(),this.core.previewJoints,active ? this.origin() : null,this.now());
    this.core.tick(deltaS,active && !!this.origin(),this.preview.ready);
    this.renderer.apply(this.core.objects,this.core.draft,active ? this.origin() : null,this.core.editable,this.core.points);
  }
  suspend(): void { this.end(false); this.core.suspend(); }
  dispose(): void {this.suspend();this.preview.dispose();this.renderer.dispose();}
}
