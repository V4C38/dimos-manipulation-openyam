import * as THREE from "three";
import { Text } from "troika-three-text";
import type { Quat, Vec3, ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import type { ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { RobotBoundsAnimation, ROBOT_LINE_STYLE } from "@dimos-ar-client/presentation/WorldPresentation";
import type { SpatialObjectPoint } from "@dimos-ar-client/spatial/SpatialProtocol";
import { registerRayTarget } from "../input/WebXRInteraction";
import { AdaptiveDashedLineRenderer } from "../presentation/AdaptiveDashedLineRenderer";
import { disposeTextResources, UI_FONT_REGULAR, syncText } from "../presentation/SceneResources";
import { RgbdPointMaterial, RgbdPoints } from "../presentation/RgbdPoints";
import { clientTrackingToWebxrPoint, placeObjectAtMapPose } from "../utilities/WebXRCoordinates";

export interface SpatialBox {
  object_id: string; label: string; position: Readonly<Vec3>; orientation: Readonly<Quat>;
  size: Readonly<Vec3>; state: string; confidence?: number; observation_revision?: number;
  display_bottom_extension_m?: number;
}
export interface SpatialDraft {
  object_id: string; position: Readonly<Vec3>; orientation: Readonly<Quat>;
  label?: string; size?: Readonly<Vec3>; confidence?: number;
  display_bottom_extension_m?: number;
}

interface BoxView {
  group: THREE.Group;
  collider: THREE.Mesh;
  outline: AdaptiveDashedLineRenderer;
  label: Text;
  animation: RobotBoundsAnimation;
  leaving: boolean;
  cloud?: RgbdPoints;
}

type ObjectPoint = ReadonlyFacts<SpatialObjectPoint>;
const EMPTY_POINTS: readonly ObjectPoint[] = [];
const UP = new THREE.Vector3(0, 1, 0);

/** The observation and editable duplicate have independent world poses. */
export class SpatialObjectRenderer {
  readonly object = new THREE.Group();
  private readonly boxes = new Map<string, BoxView>();
  private readonly colliderGeometry = new THREE.BoxGeometry(1, 1, 1);
  private readonly colliderMaterial = new THREE.MeshBasicMaterial({ visible: false, side: THREE.DoubleSide });
  private readonly unitEdges: readonly Vec3[];
  private readonly clone: BoxView;
  private readonly placement: BoxView;
  private readonly cloudMaterial = new RgbdPointMaterial();
  private readonly hoveredIds = new Set<string>();
  private readonly scratch = new THREE.Vector3();
  private readonly anchor = new THREE.Vector3();
  private readonly worldQuaternion = new THREE.Quaternion();
  private readonly inverseQuaternion = new THREE.Quaternion();
  private readonly inverseMatrix = new THREE.Matrix4();
  private readonly facingMatrix = new THREE.Matrix4();
  private objects: readonly SpatialBox[] = [];
  private points = EMPTY_POINTS;
  private origin: ReadonlyFacts<ClientTrackingOrigin> | null = null;
  private draft: SpatialDraft | null = null;
  private placingTarget: SpatialDraft | null = null;

  constructor() {
    const edges = new THREE.EdgesGeometry(this.colliderGeometry);
    const positions = edges.getAttribute("position");
    this.unitEdges = Array.from({ length: positions.count }, (_, index) => [
      positions.getX(index), positions.getY(index), positions.getZ(index),
    ]);
    edges.dispose();
    this.clone = this.createBox(true);
    this.setBoxVisible(this.clone, false);
    this.placement = this.createBox(true, false);
    this.setBoxVisible(this.placement, false);
  }

  get draftCollider(): THREE.Mesh | null {
    return this.clone.group.visible ? this.clone.collider : null;
  }

  owns(target: THREE.Object3D): boolean {
    return typeof target.userData.spatialObjectId === "string";
  }

  apply(
    objects: readonly SpatialBox[],
    draft: SpatialDraft | null,
    origin: ReadonlyFacts<ClientTrackingOrigin> | null,
    _editable: boolean,
    points: readonly ObjectPoint[] = EMPTY_POINTS,
    placingTarget: SpatialDraft | null = null,
  ): void {
    this.object.visible = origin !== null;
    if (!origin) {
      this.origin = null;
      return;
    }
    const originChanged = origin !== this.origin;
    const sceneChanged = objects !== this.objects;
    if (originChanged) {
      this.origin = origin;
    }
    if (sceneChanged || originChanged) {
      this.objects = objects;
      const present = new Set(objects.map(box => box.object_id));
      for (const [id, box] of this.boxes) {
        if (present.has(id) || box.leaving) continue;
        box.leaving = true;
        box.collider.removeFromParent();
        this.releaseCloud(box);
      }
      for (const box of objects) {
        let view = this.boxes.get(box.object_id);
        if (!view) {
          view = this.createBox(false);
          view.collider.userData.spatialObjectId = box.object_id;
          this.boxes.set(box.object_id, view);
        }
        if (view.leaving) {
          view.leaving = false;
          view.group.add(view.collider);
        }
        this.placeBox(view, box, box.size, origin);
        this.setLabel(view.label, box);
      }
    }
    if (sceneChanged || points !== this.points) {
      this.points = points;
      this.updateCloudSamples();
    }
    if (sceneChanged || originChanged || draft !== this.draft || placingTarget !== this.placingTarget) {
      this.draft = draft;
      this.placingTarget = placingTarget;
      this.applyDraft(this.clone, draft ?? placingTarget, origin);
      this.applyDraft(this.placement, draft && draft !== placingTarget ? placingTarget : null, origin);
      this.updateCloudPresentation();
    }
  }

  private applyDraft(
    view: BoxView, draft: SpatialDraft | null, origin: ReadonlyFacts<ClientTrackingOrigin>,
  ): void {
    const observed = draft && this.objects.find(box => box.object_id === draft.object_id);
    const size = draft?.size ?? observed?.size;
    this.setBoxVisible(view, !!size);
    if (!draft || !size) return;
    this.placeBox(view, draft, size, origin);
    view.collider.userData.spatialObjectId = draft.object_id;
    this.setLabel(view.label, {
      label: draft.label ?? observed?.label ?? "Object",
      confidence: draft.confidence ?? observed?.confidence,
    });
  }

  private placeBox(
    view: BoxView, pose: SpatialDraft, size: Readonly<Vec3>,
    origin: ReadonlyFacts<ClientTrackingOrigin>,
  ): void {
    const extension = pose.display_bottom_extension_m ?? 0;
    this.resize(view, [size[0], size[1], size[2] + extension]);
    placeObjectAtMapPose(view.group, pose, origin);
    // Local WebXR Y corresponds to the descriptor's Z. Keep the anchor and
    // measured point samples fixed while the visual lower face is extended.
    view.collider.position.y = -extension / 2;
    view.outline.object.position.y =
      view.collider.position.y + (view.outline.object.scale.y - 1) * view.collider.scale.y / 2;
  }

  tick(deltaS: number): void {
    if (!this.object.visible) return;
    for (const [id, view] of this.boxes) {
      const animation = view.animation;
      if (!view.leaving && animation.progress === 1) continue;
      const frame = animation.update(false, !view.leaving, deltaS);
      if (view.leaving && animation.progress === 0) {
        this.releaseBox(view);
        this.boxes.delete(id);
        continue;
      }
      view.outline.object.scale.set(frame.horizontal, frame.vertical, frame.horizontal);
      view.outline.object.position.y =
        view.collider.position.y + (frame.vertical - 1) * view.collider.scale.y / 2;
      view.outline.object.visible = frame.opacity > 0;
      view.outline.setStyle(frame.width, frame.opacity);
      view.label.fillOpacity = frame.opacity / ROBOT_LINE_STYLE.hoverOpacity;
      view.label.visible = frame.opacity > 0;
    }
  }

  faceViewer(eye: THREE.Vector3): void {
    if (!this.object.visible || (!this.boxes.size && !this.clone.group.visible && !this.placement.group.visible)) return;
    this.object.updateWorldMatrix(true, false);
    this.inverseMatrix.copy(this.object.matrixWorld).invert();
    this.object.matrixWorld.decompose(this.scratch, this.inverseQuaternion, this.anchor);
    this.inverseQuaternion.invert();
    for (const view of this.boxes.values()) this.orientLabel(view, eye);
    if (this.clone.group.visible) this.orientLabel(this.clone, eye);
    if (this.placement.group.visible) this.orientLabel(this.placement, eye);
  }

  getDraftActionAnchor(target: THREE.Vector3): boolean {
    if (!this.object.visible || !this.clone.group.visible) return false;
    this.clone.group.updateWorldMatrix(true, false);
    this.boxTop(this.clone, target);
    return true;
  }

  getSourceActionAnchor(objectId: string, target: THREE.Vector3): boolean {
    const view = this.boxes.get(objectId);
    if (!this.object.visible || !view?.group.visible || view.leaving) return false;
    view.group.updateWorldMatrix(true, false);
    this.boxTop(view, target);
    return true;
  }

  hover(targets: readonly (THREE.Object3D | undefined)[]): void {
    const ids = this.hoveredIds;
    ids.clear();
    for (const target of targets) {
      if (target?.userData.spatialObservation === true) ids.add(target.userData.spatialObjectId);
    }
    this.updateCloudPresentation();
  }

  private updateCloudSamples(): void {
    const samplesByObject = new Map<string, ObjectPoint[]>();
    for (const point of this.points) {
      const samples = samplesByObject.get(point.object_id);
      if (samples) samples.push(point);
      else samplesByObject.set(point.object_id, [point]);
    }
    for (const box of this.objects) {
      const view = this.boxes.get(box.object_id)!;
      const samples = samplesByObject.get(box.object_id);
      if (!samples) {
        this.releaseCloud(view);
        continue;
      }
      const cloud = view.cloud ??= new RgbdPoints(this.cloudMaterial);
      cloud.name = `Object cloud ${box.object_id}`;
      const center = new THREE.Vector3(...box.position);
      const inverse = new THREE.Quaternion(...box.orientation).invert();
      cloud.updateSamples(samples.map(({ position, height_m }) => ({
        position: clientTrackingToWebxrPoint(
          this.scratch.fromArray(position).sub(center).applyQuaternion(inverse).toArray(),
        ),
        height_m,
      })));
    }
    this.updateCloudPresentation();
  }

  private updateCloudPresentation(): void {
    for (const [id, view] of this.boxes) {
      const cloud = view.cloud;
      if (!cloud) continue;
      const staged = this.clone.group.visible && this.draft?.object_id === id;
      const parent = staged ? this.clone.group : view.group;
      if (cloud.parent !== parent) parent.add(cloud);
      cloud.visible = staged || this.hoveredIds.has(id);
    }
  }

  private createBox(draft: boolean, interactive = true): BoxView {
    const group = new THREE.Group();
    const collider = new THREE.Mesh(this.colliderGeometry, this.colliderMaterial);
    collider.scale.setScalar(0);
    if (draft) collider.userData.spatialDraft = true;
    else collider.userData.spatialObservation = true;
    if (interactive) registerRayTarget(collider);

    const outline = new AdaptiveDashedLineRenderer();
    outline.object.frustumCulled = true;
    outline.setStyle(
      draft ? ROBOT_LINE_STYLE.selectedWidthM : ROBOT_LINE_STYLE.hoverWidthM,
      draft ? ROBOT_LINE_STYLE.selectedOpacity : ROBOT_LINE_STYLE.hoverOpacity,
    );
    if (interactive) group.add(collider);
    group.add(outline.object);

    const label = new Text();
    label.font = UI_FONT_REGULAR;
    label.fontSize = 0.015;
    label.anchorX = "center";
    label.anchorY = "bottom";
    label.raycast = () => {};
    this.object.add(group, label);
    outline.object.visible = label.visible = draft;
    return { group, collider, outline, label, animation: new RobotBoundsAnimation(), leaving: false };
  }

  private setBoxVisible(view: BoxView, visible: boolean): void {
    view.group.visible = visible;
    view.label.visible = visible;
  }

  private resize(view: BoxView, size: Readonly<Vec3>): void {
    const [depth, width, height] = size;
    if (view.collider.scale.x === width && view.collider.scale.y === height
      && view.collider.scale.z === depth) return;
    view.collider.scale.set(width, height, depth);
    // Keep the stroke's dash length in metres when a box's dimensions change.
    view.outline.setSegments(this.unitEdges.map(([x, y, z]) => [x * width, y * height, z * depth]));
    view.outline.object.geometry.boundingSphere = new THREE.Sphere(
      new THREE.Vector3(), Math.hypot(width, height, depth) / 2 + 0.012,
    );
  }

  private setLabel(label: Text, box: Pick<SpatialBox, "label" | "confidence">): void {
    const text = box.confidence === undefined
      ? box.label : `${box.label} [${Math.round(box.confidence * 100)}%]`;
    if (label.text === text) return;
    label.text = text;
    syncText(label);
  }

  private boxTop(view: BoxView, target: THREE.Vector3): void {
    target.copy(view.collider.position).applyMatrix4(view.group.matrixWorld);
    const matrix = view.group.matrixWorld.elements;
    const { x, y, z } = view.collider.scale;
    target.y += (Math.abs(matrix[1]) * x + Math.abs(matrix[5]) * y + Math.abs(matrix[9]) * z) / 2;
  }

  private orientLabel(view: BoxView, eye: THREE.Vector3): void {
    view.group.updateWorldMatrix(false, false);
    this.boxTop(view, this.anchor);
    this.anchor.y += 0.008;
    if (eye.distanceToSquared(this.anchor) > 1e-8) {
      this.facingMatrix.lookAt(eye, this.anchor, UP);
      this.worldQuaternion.setFromRotationMatrix(this.facingMatrix);
      view.label.quaternion.copy(this.inverseQuaternion).multiply(this.worldQuaternion);
    }
    view.label.position.copy(this.anchor).applyMatrix4(this.inverseMatrix);
  }

  private releaseCloud(view: BoxView): void {
    view.cloud?.removeFromParent();
    view.cloud?.geometry.dispose();
    view.cloud = undefined;
  }

  private releaseBox(view: BoxView): void {
    this.releaseCloud(view);
    view.outline.dispose();
    view.group.removeFromParent();
    view.label.removeFromParent();
    disposeTextResources(view.label);
  }

  dispose(): void {
    for (const view of this.boxes.values()) this.releaseBox(view);
    this.boxes.clear();
    this.releaseBox(this.clone);
    this.releaseBox(this.placement);
    this.colliderGeometry.dispose();
    this.colliderMaterial.dispose();
    this.cloudMaterial.dispose();
    this.object.removeFromParent();
  }
}
