import * as THREE from "three";
import type { ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import type { ManipulationState } from "@dimos-ar-client/manipulation/ManipulationTypes";
import { armLinkWeight, manipulationObservedJoints } from "@dimos-ar-client/manipulation/ManipulationPresentation";
import { composePose, linkPoses } from "@dimos-ar-client/manipulation/ModelKinematics";
import { mapToClientTrackingPose, type ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { clientTrackingToWebxrPose } from "../utilities/WebXRCoordinates";
import { ManipulationModelRenderer } from "./ManipulationModelRenderer";

/** Dedicated server preview; it never mutates the manual planning draft or ledger. */
export class SpatialPreviewRenderer {
  private readonly model = new ManipulationModelRenderer();
  private readonly fillInitialized = new WeakSet<THREE.Object3D>();
  readonly object = this.model.object;
  ready = false;

  constructor() {
    this.object.name = "SpatialPreview";
    this.object.visible = false;
  }

  apply(
    state: ReadonlyFacts<ManipulationState> | null,
    joints: Readonly<Record<string, number>> | null,
    origin: ReadonlyFacts<ClientTrackingOrigin> | null,
    now: number,
    tracksMotion = false,
  ): void {
    this.ready = false;
    this.object.visible = false;
    const model = state?.model;
    const active = !!model && !!origin;
    if (active && this.model.model?.revision !== model.revision) this.model.rebuild(model);
    this.model.tick(now, active);
    if (!active || !joints || !this.model.previewMeshes.size || this.model.assetMessage ||
        model.links.some(link => link.bounds !== null && !this.model.previewMeshes.has(link.name))) return;

    const group = state.groups?.find(group =>
      group.joint_names.some(name => Object.hasOwn(joints, name)));
    const observed = group && state.observations?.[group.id]?.joints;
    if (tracksMotion && !observed) return;
    const measured = tracksMotion && observed
      ? manipulationObservedJoints(model, state, group) : null;
    const measuredPoses = measured ? linkPoses(model, measured) : null;
    const poses = linkPoses(model, measured ? {...measured, ...joints} : joints);
    const root = state.root_pose ?? { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
    for (const [name, mesh] of this.model.previewMeshes) {
      this.initializeFillOpacity(mesh);
      const opacity = measuredPoses ? armLinkWeight(measuredPoses[name], poses[name]) : 1;
      mesh.traverse(part => {
        if (part instanceof THREE.Mesh && part.material instanceof THREE.ShaderMaterial)
          part.material.uniforms.uOpacity.value = opacity;
      });
      const transformed = clientTrackingToWebxrPose(mapToClientTrackingPose(composePose(root, poses[name]), origin));
      mesh.position.fromArray(transformed.position);
      mesh.quaternion.fromArray(transformed.orientation);
      mesh.visible = true;
    }
    for (const mesh of this.model.ghosts.values()) mesh.visible = false;
    this.object.visible = this.ready = true;
  }

  private initializeFillOpacity(mesh: THREE.Object3D): void {
    if (this.fillInitialized.has(mesh)) return;
    this.fillInitialized.add(mesh);
    mesh.traverse(part => {
      if (!(part instanceof THREE.Mesh) || part.userData.armOutline || part.geometry.hasAttribute("armAlpha")) return;
      const count = part.geometry.getAttribute("position").count;
      part.geometry.setAttribute("armAlpha", new THREE.Float32BufferAttribute(new Float32Array(count).fill(1), 1));
    });
  }

  dispose(): void { this.model.dispose(); }
}
