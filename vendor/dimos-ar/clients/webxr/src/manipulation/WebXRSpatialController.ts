import * as THREE from "three";
import type { InteractionPose, Quat, Vec3, ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import {
  clientTrackingToMapPose, composePose, lerpVec3, slerpQuat, type ClientTrackingOrigin,
} from "@dimos-ar-client/localization/ClientTracking";
import { ManipulationGesture } from "@dimos-ar-client/manipulation/ManipulationInput";
import type { SpatialHeldObject, SpatialObjectPoint, SpatialPlacementAction } from "@dimos-ar-client/spatial/SpatialProtocol";
import { ArmHoverMenu, createArmControlButton } from "./ArmHoverMenu";
import { SpatialPreviewRenderer } from "./SpatialPreviewRenderer";
import type { ManipulationObservation, ManipulationState } from "@dimos-ar-client/manipulation/ManipulationTypes";
import { SpatialObjectRenderer, type SpatialBox, type SpatialDraft } from "./SpatialObjectRenderer";
import type { SurfaceButton } from "../presentation/SurfaceButton";
import { webxrToClientTrackingPose } from "../utilities/WebXRCoordinates";

const placementActions = [
  { key: "execute", text: "Place", variant: "primary" },
  { key: "preview", text: "Preview", variant: "default" },
] as const;
const OBJECT_MENU_SCALE = .8;
const OBJECT_MENU_HEIGHT_M = .035;
const OBJECT_MENU_SETBACK_M = .035;
const GRAB_TRANSLATION_TIME_S = .16;
const GRAB_ROTATION_TIME_S = .065;
export interface SpatialInteractionPort {
  readonly objects: readonly SpatialBox[];
  readonly heldObject?: ReadonlyFacts<SpatialHeldObject> | null;
  readonly heldPoseFresh?: boolean;
  updateHeldPose?(pose: InteractionPose | null, measuredAt: number | null): void;
  canPickup?(objectId: string, revision: number): boolean;
  pickup?(objectId: string, revision: number): boolean;
  previewPickup?(objectId: string, revision: number): boolean;
  readonly draft: SpatialDraft | null;
  readonly placingTarget?: SpatialDraft | null;
  readonly editable: boolean;
  readonly boxMenuAvailable: boolean;
  readonly placementPending: boolean;
  readonly points?: readonly ReadonlyFacts<SpatialObjectPoint>[];
  readonly previewJoints: Readonly<Record<string,number>> | null;
  readonly previewTracksMotion?: boolean;
  canPlaceAction(action: SpatialPlacementAction): boolean;
  begin(objectId: string, fromDraft?: boolean): boolean;
  aim(pose: {position: Vec3; orientation: Quat}): void;
  end(normal: boolean): void;
  execute(): void;
  previewPlacement(): void;
  resetPlacement(): void;
  tick(deltaS: number, activeLocalized: boolean, rendered?: boolean): void;
  suspend(): void;
}

/** Present and manipulate the spatial draft using the shared interaction lease. */
type HeldSource = {
  held: ReadonlyFacts<SpatialHeldObject>;
  observation: ReadonlyFacts<ManipulationObservation>;
  pose: InteractionPose;
};
export class WebXRSpatialController {
  readonly renderer = new SpatialObjectRenderer();
  readonly object = this.renderer.object;
  private readonly preview = new SpatialPreviewRenderer();
  private readonly gesture = new ManipulationGesture();
  private readonly actionMenu = new THREE.Group();
  private readonly actionButtons = new Map<SpatialPlacementAction, SurfaceButton>();
  private readonly pickupMenu = new THREE.Group();
  private readonly pickupButton: SurfaceButton;
  private readonly pickupPreviewButton: SurfaceButton;
  private readonly pickupHover = new ArmHoverMenu();
  private pickupSource: { id: string; revision: number } | null = null;
  private pickupHovered: "pickup" | "preview_pickup" | null = null;
  private heldSource: HeldSource | null = null;
  private renderedSources: { objects: readonly SpatialBox[]; held: HeldSource | null; boxes: readonly SpatialBox[] } | null = null;
  private readonly actionAnchor = new THREE.Vector3();
  private readonly menuBack = new THREE.Vector3();
  private readonly eye = new THREE.Vector3();
  private readonly targetPosition = new THREE.Vector3();
  private readonly targetRotation = new THREE.Quaternion();
  private heldSourceId: string | null = null;
  private presentedGrab: { pose: InteractionPose; sampledAt: number } | null = null;
  private hoveredAction: SpatialPlacementAction | null = null;
  private readonly hoverMenu = new ArmHoverMenu();

  constructor(
    private readonly core: SpatialInteractionPort,
    private readonly origin: () => ReadonlyFacts<ClientTrackingOrigin> | null,
    private readonly now: () => number,
    private readonly state: () => ReadonlyFacts<ManipulationState> | null,
  ) {
    this.object.add(this.preview.object, this.actionMenu, this.pickupMenu);
    this.actionMenu.visible = this.pickupMenu.visible = false;
    this.pickupButton = createArmControlButton(this.pickupMenu, "Pick Up", 0.095, "primary", true);
    this.pickupButton.position.y = .039;
    this.pickupButton.traverse(node => { node.userData.spatialPlacementAction = "pickup"; });
    this.pickupPreviewButton = createArmControlButton(this.pickupMenu, "Preview", 0.095, "default", true);
    this.pickupPreviewButton.traverse(node => { node.userData.spatialPlacementAction = "preview_pickup"; });
  }

  private createActionButtons(): void {
    placementActions.forEach(({ key, text, variant }, index) => {
      const button = createArmControlButton(this.actionMenu, text, 0.095, variant, true);
      button.position.set(0, (placementActions.length - 1 - index) * 0.039, 0.008);
      button.traverse(node => { node.userData.spatialPlacementAction = key; });
      this.actionButtons.set(key, button);
    });
  }

  owns(target: THREE.Object3D): boolean {
    return target.userData.spatialPlacementAction !== undefined || this.renderer.owns(target);
  }

  isResetTarget(target: THREE.Object3D): boolean {
    return target.userData.spatialObservation === true && !!this.core.draft &&
      target.userData.spatialObjectId === this.core.draft.object_id;
  }

  canInteract(target: THREE.Object3D, hover = false): boolean {
    const action = target.userData.spatialPlacementAction as SpatialPlacementAction | undefined;
    if (action === "pickup" || action === "preview_pickup") {
      const source = this.pickupSource;
      return this.pickupMenu.visible && !!source && (hover || this.core.canPickup?.(source.id, source.revision) === true);
    }
    return action ? this.actionMenu.visible && this.actionButtons.get(action)?.visible === true
      : this.renderer.owns(target);
  }

  get grabbedTarget(): THREE.Mesh | null {
    return this.heldSourceId && this.core.draft ? this.renderer.draftCollider : null;
  }

  hover(targets: readonly (THREE.Object3D | undefined)[]): void {
    this.renderer.hover(targets);
    this.hoveredAction = null;
    this.pickupHovered = null;
    const sourceTarget = targets.find(target => target?.userData.spatialObservation === true &&
      this.core.objects.some(box => box.object_id === target.userData.spatialObjectId && box.state === "observed"));
    if (sourceTarget && !this.heldSourceId) {
      const box = this.core.objects.find(box => box.object_id === sourceTarget.userData.spatialObjectId);
      if (box?.observation_revision !== undefined && this.core.canPickup?.(box.object_id, box.observation_revision)) {
        this.pickupSource = { id: box.object_id, revision: box.observation_revision };
        this.pickupHover.keepVisible(this.now());
      }
    }
    for (const target of targets) {
      const action = target?.userData.spatialPlacementAction as SpatialPlacementAction | undefined;
      if (action === "pickup" || action === "preview_pickup") {
        this.pickupHovered = action;
        this.pickupHover.keepVisible(this.now());
        continue;
      }
      if (action) this.hoveredAction = action;
      if (action || target?.userData.spatialDraft === true) this.hoverMenu.keepVisible(this.now());
    }
  }

  begin(target: THREE.Object3D, position: Vec3, orientation: Quat): boolean {
    const origin = this.origin();
    if (!origin || !this.canInteract(target)) return false;
    const action = target.userData.spatialPlacementAction as SpatialPlacementAction | undefined;
    if (action) {
      if (action === "pickup" && this.pickupSource) {
        this.core.pickup?.(this.pickupSource.id, this.pickupSource.revision);
        this.hidePickup();
      }
      if (action === "preview_pickup" && this.pickupSource) {
        this.core.previewPickup?.(this.pickupSource.id, this.pickupSource.revision);
      }
      if (action === "execute") this.core.execute();
      if (action === "preview") this.core.previewPlacement();
      this.updateBoxes(origin);
      return false;
    }
    const id = target.userData.spatialObjectId as string;
    if (this.isResetTarget(target)) {
      this.resetBox();
      return false;
    }
    if (!this.core.editable) return false;
    if (!this.core.begin(id, target.userData.spatialDraft === true)) return false;
    this.heldSourceId = id;
    this.hidePickup();
    const sampledAt = this.now();
    this.hoverMenu.keepVisible(sampledAt);
    const pose = webxrToClientTrackingPose({
      position: target.getWorldPosition(this.targetPosition).toArray() as Vec3,
      orientation: target.getWorldQuaternion(this.targetRotation).toArray() as Quat,
    });
    this.presentedGrab = { pose, sampledAt };
    this.gesture.begin(webxrToClientTrackingPose({ position, orientation }), pose, sampledAt);
    this.updateBoxes(origin);
    return true;
  }
  hold(position: Vec3, orientation: Quat): void {
    const origin = this.origin();
    if (!origin) { this.end(false); return; }
    const previous = this.presentedGrab;
    if (!previous) return;
    const sampledAt = this.now();
    const target = this.gesture.hold(webxrToClientTrackingPose({ position, orientation }), sampledAt);
    const elapsed = Math.min(.1, sampledAt - previous.sampledAt);
    if (!target || elapsed <= 0) return;
    const pose = {
      position: lerpVec3(previous.pose.position, target.position, -Math.expm1(-elapsed / GRAB_TRANSLATION_TIME_S)),
      orientation: slerpQuat(previous.pose.orientation, target.orientation, -Math.expm1(-elapsed / GRAB_ROTATION_TIME_S)),
    };
    this.presentedGrab = { pose, sampledAt };
    this.core.aim(clientTrackingToMapPose(pose, origin));
    this.updateBoxes(origin);
  }
  end(normal: boolean): void {
    if (normal && this.heldSourceId) this.hoverMenu.keepVisible(this.now());
    this.heldSourceId = null;
    this.presentedGrab = null;
    this.gesture.end();
    this.core.end(normal);
    this.updateBoxes(this.origin());
  }
  resetBox(): void {
    this.core.resetPlacement();
    this.heldSourceId = null;
    this.presentedGrab = null;
    this.gesture.end();
    this.updateBoxes(this.origin());
  }
  private hidePickup(): void {
    this.pickupSource = null;
    this.pickupMenu.visible = false;
    this.pickupHover.reset();
  }
  private updateBoxes(origin: ReadonlyFacts<ClientTrackingOrigin> | null): void {
    const held = this.core.heldObject;
    const observation = held && this.state()?.observations?.[held.group_id];
    if (held?.state === "held" && observation?.pose) {
      if (this.heldSource?.held !== held || this.heldSource.observation !== observation) {
        const matrix = new THREE.Matrix4().fromArray(held.tcp_from_object.flat()).transpose();
        const rotation = new THREE.Quaternion().setFromRotationMatrix(matrix).normalize();
        this.heldSource = { held, observation, pose: composePose(observation.pose, {
          position: new THREE.Vector3().setFromMatrixPosition(matrix).toArray(),
          orientation: rotation.toArray(),
        }) };
      }
      this.core.updateHeldPose?.(this.heldSource.pose, observation.measured_at);
    } else {
      this.heldSource = null;
      this.core.updateHeldPose?.(null, null);
    }
    let boxes = this.core.objects;
    if (held) {
      const pose = this.core.heldPoseFresh ? this.heldSource : null;
      if (this.renderedSources?.objects !== boxes || this.renderedSources?.held !== pose ||
          this.renderedSources.boxes.some(box => box.object_id === held.object_id && box.state === "observed")) {
        const sources = boxes.filter(box => box.object_id !== held.object_id);
        if (pose) sources.push({ ...pose.pose, object_id: held.object_id, label: held.label || "Held object",
          size: held.box_size, state: "held", observation_revision: held.observation_revision });
        this.renderedSources = { objects: boxes, held: pose, boxes: sources };
      }
      boxes = this.renderedSources?.boxes ?? boxes;
    } else this.renderedSources = null;
    this.renderer.apply(boxes, this.core.draft, origin, this.core.editable, this.core.points, this.core.placingTarget);
  }
  private updatePickupMenu(now: number, deltaS: number, active: boolean): void {
    const source = this.pickupSource;
    if (!active || this.heldSourceId || !source || !this.core.canPickup?.(source.id, source.revision) ||
        !this.renderer.getSourceActionAnchor(source.id, this.actionAnchor)) {
      this.hidePickup();
      return;
    }
    this.pickupHover.update(now, deltaS, false);
    this.pickupMenu.visible = this.pickupHover.progress > .01;
    this.positionObjectMenu(this.pickupMenu, Math.max(.01, this.pickupHover.progress));
    this.pickupButton.feedbackPressed = this.pickupHovered === "pickup";
    this.pickupButton.update();
    this.pickupPreviewButton.feedbackPressed = this.pickupHovered === "preview_pickup";
    this.pickupPreviewButton.update();
  }
  tick(deltaS: number, active: boolean, viewer: Vec3): void {
    const origin = active ? this.origin() : null;
    const now = this.now();
    this.preview.apply(this.state(), this.core.previewJoints, origin, now, this.core.previewTracksMotion);
    this.core.tick(deltaS, origin !== null, this.preview.ready);
    this.updateBoxes(origin);
    this.renderer.tick(deltaS);
    this.eye.fromArray(viewer);
    if (origin) this.renderer.faceViewer(this.eye);
    this.updateActionMenu(deltaS, now, origin !== null);
    this.updatePickupMenu(now, deltaS, origin !== null);
  }
  private updateActionMenu(deltaS: number, now: number, active: boolean): void {
    if (!active || !this.renderer.getDraftActionAnchor(this.actionAnchor)) {
      this.actionMenu.visible = false;
      this.hoverMenu.reset();
      return;
    }
    this.hoverMenu.update(now, deltaS, !!this.heldSourceId || this.core.placementPending);
    this.actionMenu.visible = this.core.boxMenuAvailable && this.hoverMenu.progress > 0.01;
    if (!this.actionMenu.visible) return;
    if (!this.actionButtons.size) this.createActionButtons();
    this.positionObjectMenu(this.actionMenu, this.hoverMenu.progress);
    for (const [action, button] of this.actionButtons) {
      button.visible = !this.heldSourceId;
      const enabled = button.visible;
      button.setEnabled(enabled);
      button.feedbackPressed = enabled && this.hoveredAction === action;
      button.update();
    }
  }
  private positionObjectMenu(menu: THREE.Group, hoverScale: number): void {
    menu.scale.setScalar(OBJECT_MENU_SCALE * hoverScale);
    this.menuBack.copy(this.actionAnchor).sub(this.eye).setY(0).normalize();
    this.actionAnchor.addScaledVector(this.menuBack, OBJECT_MENU_SETBACK_M);
    this.actionAnchor.y += OBJECT_MENU_HEIGHT_M;
    menu.position.copy(this.object.worldToLocal(this.actionAnchor));
    menu.lookAt(this.eye);
  }
  suspend(): void {
    this.end(false);
    this.core.suspend();
    this.updateBoxes(null);
    this.hoverMenu.reset();
    this.hidePickup();
    this.hoveredAction = null;
    this.actionMenu.visible = false;
  }
  dispose(): void {
    this.suspend();
    this.preview.dispose();
    this.actionMenu.removeFromParent();
    this.pickupMenu.removeFromParent();
    this.pickupButton.dispose();
    this.pickupPreviewButton.dispose();
    for (const button of this.actionButtons.values()) button.dispose();
    this.renderer.dispose();
  }
}
