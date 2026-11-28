import type { ReadonlyFacts } from "@dimos-ar-client/ClientContracts";
import { ARM_PANEL_STYLE, PanelHeightAnimation } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import { ROBOT_MINI_MARKER_STYLE, RobotMiniPanel } from "../presentation/RobotMiniPanel";
import { ArmHoverMenu, createArmControlButton } from "./ArmHoverMenu";
import { manipulationMenuRows, manipulationButtonEnabled, endEffectorAction, type ManipulationSnapshot } from "@dimos-ar-client/manipulation/ManipulationPresentation";

import type {
  ManipulationGroup as MutableManipulationGroup,
  ManipulationObservation as MutableManipulationObservation,
} from "@dimos-ar-client/manipulation/ManipulationTypes";
import * as THREE from "three";
import { Text } from "troika-three-text";
import { registerRayTarget } from "../input/WebXRInteraction";

import { indicatorMaterial } from "../presentation/PoseIndicatorMaterial";
import { RobotMarkerLabel } from "../presentation/RobotMarkerLabel";
import { SpeedSlider } from "../presentation/SpeedSlider";
import type { SurfaceButton } from "../presentation/SurfaceButton";
import { syncText, UI_FONT_REGULAR, disposeObjectTrees } from "../presentation/SceneResources";

type ManipulationGroup = ReadonlyFacts<MutableManipulationGroup>;
type ManipulationObservation = ReadonlyFacts<MutableManipulationObservation>;


export class ManipulationControlsView {
  readonly miniPanel = new RobotMiniPanel("manipulationPanel");
  readonly controls = this.miniPanel.object;
  readonly baseMarker = new THREE.Group();
  readonly baseLabel = new RobotMarkerLabel();
  readonly gripperMenu = new THREE.Group();
  readonly previewMenu = new THREE.Group();
  readonly speedSlider = new SpeedSlider(0.14);
  readonly frame = this.miniPanel.frame;
  readonly title = this.miniPanel.title;
  localizationAvailable = false;
  onRecalibrate: (() => void) | null = null;
  readonly buttons = new Map<string, SurfaceButton>();

  setEmergencyMode(stopped: boolean): void {
    const emergency = this.buttons.get("estop")!;
    const action = stopped ? "resume" : "estop";
    if (emergency.userData.mode === action) return;
    emergency.userData.mode = action;
    emergency.setText(stopped ? "Resume operation" : "E-stop");
    emergency.setVariant(stopped ? "resume" : "danger");
    emergency.traverse(node => { node.userData.manipulationAction = action; });
  }
  private readonly menuHeight = new PanelHeightAnimation();
  private readonly speedLabel = new Text();
  private readonly speedTitle = new Text();
  private readonly hoverMenu = new ArmHoverMenu();
  constructor() {
    this.menuHeight.request(4 * ARM_PANEL_STYLE.rowM + ARM_PANEL_STYLE.paddingM + ARM_PANEL_STYLE.headerM, true);
    this.baseLabel.scale.setScalar(ROBOT_MINI_MARKER_STYLE.labelScale);
    this.baseLabel.tagMessage.fillOpacity = 0.5;
    this.baseLabel.tagMessage.color = 0xffffff;
    const orb = new THREE.Mesh(
      new THREE.SphereGeometry(ROBOT_MINI_MARKER_STYLE.radiusM, 20, 16),
      indicatorMaterial(),
    );
    orb.userData.manipulationLink = "base-marker";
    orb.userData.rayPriority = 5;
    registerRayTarget(orb);

    this.baseMarker.add(orb);
    this.baseLabel.position.y = ROBOT_MINI_MARKER_STYLE.labelHeightM;
    this.baseMarker.add(this.baseLabel);
    const addButton = (
      key: string,
      parent: THREE.Group,
      text: string,
      action: string,
      x: number,
      y: number,
      width: number,
      variant: "default" | "primary" | "danger" = "default",
    ) => {
      const isPreviewControl = key === "plan" || key === "execute";
      const button = createArmControlButton(parent, text, width, variant, isPreviewControl);
      button.position.set(x, y, 0.008);
      button.traverse((node) => {
        node.userData.manipulationAction = action;
        if (isPreviewControl) node.userData.endEffectorAction = true;
      });
      this.buttons.set(key, button);
      return button;
    };
    addButton("plan", this.previewMenu, "Preview", "plan", 0, 0.039, 0.095);
    addButton(
      "execute",
      this.previewMenu,
      "Execute",
      "execute",
      0,
      0,
      0.095,
      "primary",
    );
    addButton("estop", this.controls, "E-stop", "estop", 0, 0, 0.2, "danger");
    addButton("reset", this.controls, "Reset", "reset", 0, 0, 0.092);
    addButton("stop", this.controls, "Stop", "stop", 0, 0, 0.092);
    addButton("pin", this.controls, "", "pin", ARM_PANEL_STYLE.pinXM, ARM_PANEL_STYLE.pinYM, ARM_PANEL_STYLE.pinSizeM);
    const scan = addButton("recalibrate", this.controls, "", "recalibrate", ARM_PANEL_STYLE.pinXM - .039, ARM_PANEL_STYLE.pinYM, ARM_PANEL_STYLE.pinSizeM);
    scan.onTriggered = () => this.onRecalibrate?.();
    this.controls.add(this.frame.scanLines);

    this.speedSlider.hit.userData.manipulationControl = true;
    this.controls.add(this.speedSlider);
    this.speedLabel.font = UI_FONT_REGULAR;
    this.speedLabel.fontSize = 0.011;
    this.speedLabel.anchorX = "right";
    this.speedLabel.anchorY = "bottom";
    this.speedLabel.color = 0xaeaeb2;
    this.speedLabel.renderOrder = 66;
    this.speedLabel.raycast = () => {};
    this.speedSlider.add(this.speedLabel);
    this.speedLabel.position.set(.07, .012, 0);
    this.speedTitle.font = UI_FONT_REGULAR; this.speedTitle.fontSize = .011;
    this.speedTitle.text = "Movement speed"; this.speedTitle.anchorX = "left"; this.speedTitle.anchorY = "bottom";
    this.speedTitle.color = 0xaeaeb2; this.speedTitle.renderOrder = 66; this.speedTitle.raycast = () => {};
    this.speedTitle.position.set(-.07, .012, 0); this.speedSlider.add(this.speedTitle); syncText(this.speedTitle);
    const eeAction = addButton("gripper", this.gripperMenu, "Open", "gripper", 0, 0, 0.095);
    eeAction.traverse(node => { node.userData.endEffectorAction = true; });
    this.miniPanel.dock(this.baseMarker);
  }
  apply(input: {
    intent: ManipulationSnapshot;
    handDragging?: boolean;
    selected: boolean;
    displaced: boolean;
    group: ManipulationGroup | undefined;
    observed: ManipulationObservation | null | undefined;
    speedScale: number;
    desiredGripper: number | null;
    previewRequested: boolean;
    hoveredAction: string | null;
    endEffectorHovered: boolean;
    handle: THREE.Object3D;
    now: number;
    delta: number;
  }): void {
    const {
      intent,
      selected,
      group,
      observed,
      handle,
      now,
      delta: dtOutline,
    } = input;
    const { dragging, stopped } = intent;
    const state = { stopped };
    this.controls.visible = true;
    this.speedSlider.setValue(input.speedScale);
    const speedText = `${Math.round(input.speedScale * 100)}%`;
    if (this.speedLabel.text !== speedText) {
      this.speedLabel.text = speedText;
      syncText(this.speedLabel);
    }
    this.speedSlider.hit.userData.interactionEnabled = intent.canManipulate;
    const rows = manipulationMenuRows();
    this.menuHeight.request((rows.length - 1) * ARM_PANEL_STYLE.rowM + ARM_PANEL_STYLE.paddingM + ARM_PANEL_STYLE.headerM);
    this.menuHeight.tick(dtOutline);
    this.miniPanel.resize(this.menuHeight.height);
    this.miniPanel.placePinIcon(this.buttons.get("pin")!);
    const scan = this.buttons.get("recalibrate")!;
    scan.visible = this.frame.scanLines.visible = this.localizationAvailable && !!this.onRecalibrate;
    scan.setEnabled(this.localizationAvailable && !!this.onRecalibrate && !intent.executing && !intent.dragging && !intent.resetting);
    this.frame.scanLines.position.set(scan.position.x, scan.position.y, this.frame.pinLines.position.z);
    const fullName = this.baseLabel.tagTitle.text;
    const name = fullName.length > 15 ? `${fullName.slice(0,14)}…` : fullName;
    if (this.title.text !== name) { this.title.text = name; syncText(this.title); }
    for (const key of ["reset", "stop", "estop"])
      this.buttons.get(key)!.visible = rows.includes(key);
    rows.forEach((key) => {
      const index = key === "reset" || key === "stop" ? 0 : key === "speed" ? 1 : 2;
      const control = key === "speed" ? this.speedSlider : this.buttons.get(key)!;
      control.position.set(key === "reset" ? .053 : key === "stop" ? -.053 : 0,
        -ARM_PANEL_STYLE.headerM - .028 - index * ARM_PANEL_STYLE.rowM - (key === "speed" ? .01 : index > 1 ? .012 : 0), .008);
    });
    const opening = selected ? input.desiredGripper ?? observed?.gripper_target ?? observed?.gripper : observed?.gripper_target ?? observed?.gripper;
    const markerAction = endEffectorAction(intent, opening, group?.has_gripper === true);
    for (const [key, button] of this.buttons) {
      button.setEnabled(key === "pin" || (key === "recalibrate" ? this.localizationAvailable && !!this.onRecalibrate && !intent.executing && !intent.dragging && !intent.resetting : manipulationButtonEnabled(key, intent)));
      if (key === "plan") {
        button.setActive(input.previewRequested);
        button.setEnabled(intent.canPreview);
      }
      if (key === "gripper") {
        button.visible = markerAction.available;
        button.setText(markerAction.label);
        button.setEnabled(markerAction.enabled);
        if (button.userData.mode !== markerAction.action) {
          button.userData.mode = markerAction.action;
          button.setVariant("default");
          button.traverse(node => { node.userData.manipulationAction = markerAction.action; });
        }
      }
      button.feedbackPressed =
        input.hoveredAction === button.userData.manipulationAction;
      button.update();
    }
    if ((dragging && !input.handDragging) || !handle.visible) {
      this.hoverMenu.reset();
    } else {
      this.hoverMenu.update(now, dtOutline, input.endEffectorHovered || input.handDragging === true);
    }
    this.gripperMenu.visible =
      (!dragging || (input.handDragging === true && markerAction.allowDuringGrab)) &&
      !state.stopped &&
      markerAction.available &&
      this.hoverMenu.progress > 0.01;
    this.gripperMenu.scale.setScalar(Math.max(0.01, this.hoverMenu.progress));
    this.gripperMenu.position
      .copy(handle.position)
      .add(new THREE.Vector3(0, -0.07, 0));
    this.previewMenu.visible =
      selected && !dragging && !state.stopped && this.hoverMenu.progress > 0.01;
    this.previewMenu.scale.setScalar(Math.max(0.01, this.hoverMenu.progress));
    this.previewMenu.position
      .copy(handle.position)
      .add(new THREE.Vector3(0, 0.07, 0));
  }
  faceViewer(position: THREE.Vector3): void {
    this.baseMarker.lookAt(position);
    this.gripperMenu.lookAt(position);
    this.previewMenu.lookAt(position);
  }
  dispose(): void {
    for (const button of this.buttons.values()) {
      button.removeFromParent();
      button.dispose();
    }
    this.buttons.clear();
    this.frame.dispose();
    disposeObjectTrees([this.baseMarker, this.gripperMenu, this.previewMenu]);
  }
}
