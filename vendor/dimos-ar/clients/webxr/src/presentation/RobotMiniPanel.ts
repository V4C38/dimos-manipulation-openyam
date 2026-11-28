import { ARM_PANEL_STYLE } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import type { Quat, Vec3 } from "@dimos-ar-client/ClientContracts";
import * as THREE from "three";
import { Text } from "troika-three-text";
import { registerRayTarget } from "../input/WebXRInteraction";
import { DIMOS_AR_DESIGN } from "./DimOSARDesign";
import { RobotPanelFrame } from "./RobotPanelFrame";
import { GlassSurface } from "./SurfaceMaterials";
import { UI_FONT_SEMIBOLD } from "./SceneResources";
import { updatePanelGesture, type PanelGesture } from "./PanelInteraction";

export const ROBOT_MINI_MARKER_STYLE = { radiusM: 0.009, labelHeightM: 0.05, labelScale: 0.75 };

export class RobotMiniPanel {
  readonly object = new THREE.Group();
  readonly frame = new RobotPanelFrame(this.object);
  readonly title = new Text();
  readonly plate = new GlassSurface({
    width: 0.224, height: 0.13, radius: ARM_PANEL_STYLE.cornerM,
    tint: DIMOS_AR_DESIGN.colors.background, alpha: 0.98, rim: 0.28, rimWidth: 0.002,
  });

  constructor(handle: "manipulationPanel" | "workbenchPanel") {
    this.plate.userData.interactionEnabled = false;
    this.plate.userData.rayPriority = 15;
    this.plate.renderOrder = 10;
    registerRayTarget(this.plate);
    const header = new THREE.Mesh(new THREE.PlaneGeometry(.13, .04),
      new THREE.MeshBasicMaterial({ visible: false }));
    header.position.set(-.035, -.024, .006);
    header.userData[handle] = true;
    header.userData.panelHandle = "body";
    registerRayTarget(header);
    if (handle !== "manipulationPanel") this.frame.object.traverse(node => {
      if (node.userData.manipulationPanel) {
        delete node.userData.manipulationPanel;
        node.userData[handle] = true;
      }
    });
    const title = this.title;
    title.font = UI_FONT_SEMIBOLD;
    title.fontSize = .013;
    title.anchorX = "left";
    title.anchorY = "middle";
    title.position.set(-.096, ARM_PANEL_STYLE.pinYM, .014);
    title.maxWidth = .12;
    title.color = 0xffffff;
    title.renderOrder = 66;
    title.raycast = () => {};
    this.object.add(this.plate, header, this.frame.pinLines, title);
  }

  dock(anchor: THREE.Object3D): void {
    anchor.add(this.object);
    this.object.position.set(0, -.13, 0);
    this.object.quaternion.identity();
    this.object.scale.setScalar(ARM_PANEL_STYLE.defaultScale);
  }

  resize(height: number): void {
    this.plate.resize(.224, height, ARM_PANEL_STYLE.cornerM);
    this.plate.position.y = -height / 2;
    this.frame.resize(height);
  }

  placePinIcon(button: THREE.Object3D): void {
    this.frame.pinLines.position.set(button.position.x, button.position.y,
      button.position.z + DIMOS_AR_DESIGN.depth.labelOffset /
      Math.max(1e-6, this.object.getWorldScale(new THREE.Vector3()).z));
  }
}

type Ray = { origin: Vec3; direction: Vec3 };
function localInput(panel: THREE.Object3D, position: Vec3, rotation: Quat, ray?: Ray) {
  const parent = panel.parent!;
  parent.updateWorldMatrix(true, false);
  const inverse = parent.getWorldQuaternion(new THREE.Quaternion()).invert();
  return {
    origin: parent.worldToLocal(new THREE.Vector3(...(ray?.origin ?? position))),
    direction: (ray ? new THREE.Vector3(...ray.direction)
      : new THREE.Vector3(0, 0, -1).applyQuaternion(new THREE.Quaternion(...rotation))).applyQuaternion(inverse),
    orientation: inverse.multiply(new THREE.Quaternion(...rotation)),
  };
}

export function beginRobotPanelGesture(panel: THREE.Object3D, position: Vec3,
  rotation: Quat, zone: "bar" | "body", ray?: Ray): PanelGesture | null {
  const input = localInput(panel, position, rotation, ray);
  const normal = new THREE.Vector3(0, 0, 1).applyQuaternion(panel.quaternion);
  const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(normal, panel.position);
  const start = new THREE.Ray(input.origin, input.direction).intersectPlane(plane, new THREE.Vector3());
  if (!start) return null;
  const anchor = panel.position.clone();
  return { plane, start, position: anchor.clone(), anchor, span: start.clone().sub(anchor),
    scale: panel.scale.x, distance: start.distanceTo(input.origin), resize: false,
    rotation: panel.quaternion.clone(), controllerInverse: input.orientation.invert(), zone };
}

export function moveRobotPanelGesture(panel: THREE.Object3D, state: PanelGesture,
  position: Vec3, rotation: Quat, deltaS: number, viewer: THREE.Vector3, ray?: Ray): void {
  const input = localInput(panel, position, rotation, ray);
  updatePanelGesture(panel, state, input.origin.toArray(), input.direction.toArray(), input.orientation,
    deltaS, ARM_PANEL_STYLE.defaultScale, ARM_PANEL_STYLE.defaultScale,
    panel.parent!.worldToLocal(viewer.clone()));
}
