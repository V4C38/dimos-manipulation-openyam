import * as THREE from "three";
import { Text } from "troika-three-text";
import type { Quat, Vec3, ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import { mapToClientTrackingPose, type ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { clientTrackingToWebxrPose } from "../utilities/WebXRCoordinates";
import { registerRayTarget } from "../input/WebXRInteraction";
import { disposeTextResources, UI_FONT_REGULAR, syncText } from "../presentation/SceneResources";

export interface SpatialBox {
  object_id: string; label: string; position: Readonly<Vec3>; orientation: Readonly<Quat>;
  size: Readonly<Vec3>; state: string;
}
export interface SpatialDraft { object_id: string; position: Readonly<Vec3>; orientation: Readonly<Quat> }

/** Observations and editable clones use the same frozen box axes. */
export class SpatialObjectRenderer {
  readonly object = new THREE.Group();
  private readonly boxes = new Map<string, THREE.Group>();
  private readonly clone = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial({color: 0x73d9ff, transparent: true, opacity: 0.25, depthWrite: false}));
  private readonly place = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.035, 0.015), new THREE.MeshBasicMaterial({color: 0x287f66}));
  private readonly cloud = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({color: 0x91cfea, size: 0.003, transparent: true, opacity: 0.45}));
  constructor() {
    this.object.add(this.clone, this.place, this.cloud);
    this.clone.visible = this.place.visible = this.cloud.visible = false;
    registerRayTarget(this.clone); registerRayTarget(this.place);
    this.place.userData.spatialPlace = true;
    const label = new Text(); label.text = "Place"; label.font = UI_FONT_REGULAR; label.fontSize = 0.018;
    label.anchorX = "center"; label.anchorY = "middle"; label.position.z = 0.009; syncText(label); this.place.add(label);
  }
  owns(target: THREE.Object3D): boolean { return target.userData.spatialObjectId !== undefined || target.userData.spatialPlace === true; }
  apply(objects: readonly SpatialBox[], draft: SpatialDraft | null, origin: ReadonlyFacts<ClientTrackingOrigin> | null, editable: boolean, points: readonly Vec3[] = []): void {
    this.object.visible = origin !== null;
    if (!origin) return;
    const present = new Set(objects.map(box => box.object_id));
    for (const [id, node] of this.boxes) if (!present.has(id)) { this.release(node); this.boxes.delete(id); }
    for (const box of objects) {
      let node = this.boxes.get(box.object_id);
      if (!node) {
        node = new THREE.Group();
        const mesh = new THREE.Mesh(new THREE.BoxGeometry(1,1,1), new THREE.MeshBasicMaterial({color: 0xb5e8ff, transparent: true, opacity: 0.1, depthWrite: false}));
        mesh.userData.spatialObjectId = box.object_id; registerRayTarget(mesh); node.add(mesh);
        const edges = new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry), new THREE.LineBasicMaterial({color: 0x8bd8ff})); node.add(edges);
        const label = new Text(); label.font = UI_FONT_REGULAR; label.fontSize = 0.022; label.anchorX = "center"; label.anchorY = "bottom"; node.add(label);
        this.boxes.set(box.object_id, node); this.object.add(node);
      }
      this.pose(node, box, origin);
      node.children[0].scale.set(box.size[1], box.size[2], box.size[0]);
      node.children[1].scale.copy(node.children[0].scale);
      node.children[0].userData.rayDisabled = !editable;
      const label = node.children[2] as Text; label.text = `${box.label} · ${box.state}`; label.position.y = box.size[2]/2+0.012; syncText(label);
    }
    const source = draft && objects.find(box => box.object_id === draft.object_id);
    this.clone.visible = !!source; this.place.visible = !!source && editable;
    if (draft && source) {
      this.pose(this.clone, draft, origin); this.clone.scale.set(source.size[1], source.size[2], source.size[0]); this.clone.userData.spatialObjectId = source.object_id;
      this.place.position.copy(this.clone.position).add(new THREE.Vector3(0, source.size[2]/2+0.065, 0));
      this.place.quaternion.copy(this.clone.quaternion);
    }
    this.cloud.visible = points.length > 0;
    const positions = new Float32Array(Math.min(points.length,4000)*3);
    points.slice(0,4000).forEach((point,i) => {
      const pose = clientTrackingToWebxrPose(mapToClientTrackingPose({position:point,orientation:[0,0,0,1]},origin)); positions.set(pose.position,i*3);
    });
    this.cloud.geometry.setAttribute("position",new THREE.BufferAttribute(positions,3));
    this.cloud.geometry.computeBoundingSphere();
  }
  private pose(node: THREE.Object3D, pose: {position: Readonly<Vec3>; orientation: Readonly<Quat>}, origin: ReadonlyFacts<ClientTrackingOrigin>): void {
    const transformed = clientTrackingToWebxrPose(mapToClientTrackingPose(pose,origin)); node.position.fromArray(transformed.position); node.quaternion.fromArray(transformed.orientation);
  }
  private release(node: THREE.Object3D): void {
    node.removeFromParent(); node.traverse(child => {
      if (child instanceof Text) disposeTextResources(child);
      if (child instanceof THREE.Mesh || child instanceof THREE.LineSegments || child instanceof THREE.Points) { child.geometry.dispose(); const materials = Array.isArray(child.material) ? child.material : [child.material]; materials.forEach(material => material.dispose()); }
    });
  }
  dispose(): void { this.release(this.object); this.boxes.clear(); }
}
