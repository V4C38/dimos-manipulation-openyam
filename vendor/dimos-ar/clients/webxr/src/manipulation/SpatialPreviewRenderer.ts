import type { ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import type { ManipulationState } from "@dimos-ar-client/manipulation/ManipulationTypes";
import { composePose, linkPoses } from "@dimos-ar-client/manipulation/ModelKinematics";
import { mapToClientTrackingPose, type ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { clientTrackingToWebxrPose } from "../utilities/WebXRCoordinates";
import { ManipulationModelRenderer } from "./ManipulationModelRenderer";

/** Dedicated server preview; it never mutates the manual planning draft or ledger. */
export class SpatialPreviewRenderer {
  private readonly model = new ManipulationModelRenderer();
  readonly object = this.model.object;
  get ready(): boolean { return !!this.model.model && this.model.model.links.length > 0 &&
    this.model.previewMeshes.size > 0 && this.model.model.links.filter(link => link.bounds !== null).every(link => this.model.previewMeshes.has(link.name)) && !this.model.assetMessage; }
  apply(state: ReadonlyFacts<ManipulationState> | null, joints: Readonly<Record<string,number>> | null, origin: ReadonlyFacts<ClientTrackingOrigin> | null, now: number): void {
    this.object.visible = !!joints && !!origin;
    if (!state?.model || !origin || !joints) return;
    if (this.model.model?.revision !== state.model.revision) this.model.rebuild(state.model);
    this.model.tick(now,true);
    const poses = linkPoses(state.model,joints);
    const root = state.root_pose ?? {position:[0,0,0] as [number,number,number],orientation:[0,0,0,1] as [number,number,number,number]};
    for (const [name,mesh] of this.model.previewMeshes) {
      const pose = poses[name]; mesh.visible = !!pose; if (!pose) continue;
      const transformed = clientTrackingToWebxrPose(mapToClientTrackingPose(composePose(root,pose),origin));
      mesh.position.fromArray(transformed.position); mesh.quaternion.fromArray(transformed.orientation);
    }
    for (const mesh of this.model.ghosts.values()) mesh.visible=false;
  }
  dispose(): void {this.model.dispose();}
}
