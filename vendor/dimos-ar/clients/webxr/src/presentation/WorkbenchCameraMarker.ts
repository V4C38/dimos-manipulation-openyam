import type { InteractionPose, Quat, ReadonlyFacts, Vec3 } from "@dimos-ar-client/ClientContracts";
import { composePose, mapToClientTrackingPoint, mapToClientTrackingPose, type ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import { ARM_PANEL_STYLE } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import { RobotSelection } from "@dimos-ar-client/robot/RobotPresentation";
import type { SpatialScanStatus } from "@dimos-ar-client/spatial/SpatialController";
import type { WorkbenchCameraView } from "@dimos-ar-client/spatial/SpatialProtocol";
import * as THREE from "three";
import { registerRayTarget } from "../input/WebXRInteraction";
import { RgbdPointMaterial, RgbdPoints } from "./RgbdPoints";
import { clientTrackingToWebxrPoint, clientTrackingToWebxrPose } from "../utilities/WebXRCoordinates";
import { AdaptiveDashedLineRenderer } from "./AdaptiveDashedLineRenderer";
import { createArmControlButton } from "../manipulation/ArmHoverMenu";
import type { PanelGesture } from "./PanelInteraction";
import { beginRobotPanelGesture, moveRobotPanelGesture, ROBOT_MINI_MARKER_STYLE, RobotMiniPanel } from "./RobotMiniPanel";
import type { SurfaceButton } from "./SurfaceButton";
import { indicatorMaterial } from "./PoseIndicatorMaterial";
import { PoseGizmo } from "./PoseGizmo";
import { RobotMarkerLabel } from "./RobotMarkerLabel";
import { disposeObjectTrees, disposeTextResources, syncText } from "./SceneResources";

export function scanObjectsLabel(status: SpatialScanStatus | undefined): string {
  return status?.pending ? `Detecting… ${status.elapsedS ?? 0}s` : "Detect Objects";
}

type Pose = ReadonlyFacts<InteractionPose>;
type CameraView = ReadonlyFacts<WorkbenchCameraView>;
type Origin = ReadonlyFacts<ClientTrackingOrigin>;
const CAMERA_LINK_FROM_OPTICAL: Pose = { position: [0, 0, 0], orientation: [-0.5, 0.5, -0.5, 0.5] };
const FRUSTUM_DEPTH_M = 0.8;
const CAMERA_NAME = "Realsense d435i";
const CAMERA_LABEL_GAP_M = 0.014;
const CAMERA_GIZMO_SCALE = 0.24;

/** A camera mount relative to the robot base, presented in the headset's tracking frame. */
export class WorkbenchCameraMarker {
  readonly object = new THREE.Group();
  private readonly indicator = new THREE.Mesh(new THREE.SphereGeometry(ROBOT_MINI_MARKER_STYLE.radiusM, 20, 16), indicatorMaterial());
  private readonly hoverTarget = new THREE.Mesh(new THREE.SphereGeometry(0.018, 24, 16), new THREE.MeshBasicMaterial({ visible: false }));
  private readonly gizmo = new PoseGizmo("Workbench camera pose gizmo", CAMERA_GIZMO_SCALE);
  private readonly frustum = new AdaptiveDashedLineRenderer();
  private readonly depth = new RgbdPoints(new RgbdPointMaterial());
  private readonly dock = new THREE.Group();
  private readonly mini = new RobotMiniPanel("workbenchPanel");
  private readonly selection = new RobotSelection();
  private panelGesture: PanelGesture | null = null;
  private detached = false;
  private readonly title = new RobotMarkerLabel();
  private readonly scanButton: SurfaceButton;
  private readonly clearButton: SurfaceButton;
  private readonly pinButton: SurfaceButton;
  private readonly eye = new THREE.Vector3();
  private lastMount: Pose | null = null;
  private lastBase: Pose | null = null;
  private lastOrigin: Origin | null = null;
  private activationGuard: ((id: number, target: THREE.Object3D) => boolean) | null = null;
  private hovered = false;
  private depthSubscribed = false;
  private lastDetails: { view: CameraView; mount: Pose; base: Pose; origin: Origin } | null = null;
  private lastIntrinsics: CameraView["camera_intrinsics"] | null = null;
  private lastDepthPoints: CameraView["depth_points"];
  private lastBenchHeight: number | undefined;

  constructor(onScan: () => void, onClear: () => void = () => {},
    private readonly onDepthSubscription: (active: boolean) => void = () => {}) {
    this.object.name = "Workbench camera marker";
    this.object.visible = false;
    this.indicator.name = "Workbench camera indicator";
    this.indicator.raycast = () => {};
    this.hoverTarget.name = "Workbench camera marker hover target";
    registerRayTarget(this.hoverTarget);
    this.frustum.object.name = "Workbench camera frustum";
    this.frustum.object.visible = false;
    this.depth.name = "Workbench camera scan depth";
    this.dock.name = "Workbench camera dock";
    this.title.setFeedback(CAMERA_NAME, "");
    this.title.tagStatus.visible = this.title.tagDot.visible = false;
    this.title.tagTitle.anchorY = "bottom";
    this.title.tagTitle.position.x = this.title.tagTitle.position.y = 0;
    this.title.position.y = ROBOT_MINI_MARKER_STYLE.radiusM + CAMERA_LABEL_GAP_M;
    this.title.scale.setScalar(ROBOT_MINI_MARKER_STYLE.labelScale);
    syncText(this.title.tagTitle);
    this.dock.add(this.title);
    this.mini.object.name = "Workbench camera mini panel";
    this.mini.plate.name = "Workbench camera panel surface";
    this.mini.title.text = CAMERA_NAME;
    syncText(this.mini.title);
    this.mini.dock(this.dock);
    this.mini.resize(ARM_PANEL_STYLE.headerM + ARM_PANEL_STYLE.paddingM + 2 * ARM_PANEL_STYLE.rowM);
    this.object.add(this.indicator, this.hoverTarget, this.gizmo, this.dock, this.frustum.object, this.depth);
    this.scanButton = this.control(scanObjectsLabel(undefined), .20, 0, -ARM_PANEL_STYLE.headerM - .028, onScan);
    this.clearButton = this.control("Clear", .20, 0, -ARM_PANEL_STYLE.headerM - .028 - ARM_PANEL_STYLE.rowM, onClear);
    this.pinButton = this.control("", ARM_PANEL_STYLE.pinSizeM, ARM_PANEL_STYLE.pinXM,
      ARM_PANEL_STYLE.pinYM, () => this.resetPanel());
    this.pinButton.mesh!.name = "Workbench camera pin";
    this.mini.placePinIcon(this.pinButton);
  }

  private control(text: string, width: number, x: number, y: number, activate: () => void): SurfaceButton {
    const button = createArmControlButton(this.mini.object, text, width, "default", false);
    button.position.set(x, y, .008);
    button.onTriggered = id => {
      const target = button.mesh;
      if (target && this.canInteract(target) && this.activationGuard?.(id, target)) activate();
    };
    return button;
  }

  get buttonTarget(): THREE.Mesh | undefined { return this.scanButton.mesh; }
  get markerTarget(): THREE.Mesh { return this.hoverTarget; }
  get panelHoverTarget(): THREE.Mesh { return this.mini.plate; }

  isSelected(): boolean { return this.selection.isSelected(); }

  toggleSelection(): void {
    this.selection.toggle();
    this.syncDepthSubscription();
  }

  get touchTargets(): THREE.Mesh[] {
    return [this.scanButton.mesh!, this.clearButton.mesh!, this.pinButton.mesh!];
  }

  ownsTarget(target: THREE.Object3D): boolean {
    return target === this.hoverTarget || target === this.panelHoverTarget || this.touchTargets.includes(target as THREE.Mesh) ||
      target.userData.workbenchPanel === true;
  }

  canInteract(target: THREE.Object3D): boolean {
    if (!this.object.visible) return false;
    if (target === this.hoverTarget) return true;
    if (!this.mini.object.visible) return false;
    if (target.userData.workbenchPanel) return true;
    return [this.scanButton, this.clearButton, this.pinButton].some(button =>
      target === button.mesh && button.visible && button.enabled);
  }

  hover(targets: readonly (THREE.Object3D | undefined)[], panelHovered = false, deltaS = 0): void {
    this.hovered = panelHovered || targets.some(target => target !== undefined && this.ownsTarget(target));
    const markerHovered = targets.includes(this.hoverTarget);
    const scale = (this.isSelected() ? 1.15 : 1) * (markerHovered ? 1.04 : 1);
    this.indicator.scale.setScalar(THREE.MathUtils.lerp(
      this.indicator.scale.x, scale, 1 - Math.exp(-32 * Math.max(0, deltaS)),
    ));
    this.mini.frame.updateHover([...targets], deltaS);
    this.syncDepthSubscription();
  }

  private syncDepthSubscription(): void {
    const subscribed = this.object.visible && (this.isSelected() || this.hovered);
    if (!subscribed) this.hideDetails();
    if (subscribed === this.depthSubscribed) return;
    this.depthSubscribed = subscribed;
    this.onDepthSubscription(subscribed);
  }

  resetPanel(): void {
    this.endPanel();
    this.mini.dock(this.dock);
    this.detached = false;
  }

  beginPanel(target: THREE.Object3D, position: Vec3, orientation: Quat,
    ray: { origin: Vec3; direction: Vec3 }): boolean {
    const zone = target.userData.panelHandle;
    if (!target.userData.workbenchPanel || (zone !== "bar" && zone !== "body")) return false;
    this.object.attach(this.mini.object);
    this.panelGesture = beginRobotPanelGesture(this.mini.object, position, orientation, zone, ray);
    this.detached = this.panelGesture !== null;
    if (!this.detached) this.resetPanel();
    return this.detached;
  }

  holdPanel(position: Vec3, orientation: Quat, deltaS: number,
    ray: { origin: Vec3; direction: Vec3 }): void {
    if (this.panelGesture && this.mini.object.visible) {
      moveRobotPanelGesture(this.mini.object, this.panelGesture, position, orientation, deltaS, this.eye, ray);
    }
  }

  endPanel(): void { this.panelGesture = null; }

  setActivationGuard(guard: (id: number, target: THREE.Object3D) => boolean): void {
    this.activationGuard = guard;
  }

  apply(
    mount: Pose | null,
    base: Pose | null,
    origin: Origin | null,
    viewer: Vec3,
    scan: SpatialScanStatus | undefined,
    camera: CameraView | null,
    debug = false,
    liveDepth: CameraView | null = null,
    allowClear = false,
    clearPending = false,
  ): void {
    if (!mount || !base || !origin) {
      this.hide();
      return;
    }
    if (mount !== this.lastMount || base !== this.lastBase || origin !== this.lastOrigin) {
      this.lastMount = mount;
      this.lastBase = base;
      this.lastOrigin = origin;
      const mountPose = composePose(base, mount);
      const point = mapToClientTrackingPoint(mountPose.position, origin);
      this.object.position.fromArray(clientTrackingToWebxrPoint(point));
      this.setBaseRelativePose(this.gizmo, mountPose, origin);
    }
    this.object.visible = true;
    this.selection.setEligible(true);
    this.gizmo.visible = debug;
    this.eye.fromArray(viewer);
    this.dock.lookAt(this.eye);
    this.mini.object.visible = scan !== undefined;
    this.scanButton.visible = scan !== undefined;
    this.scanButton.setEnabled(scan !== undefined && !scan.pending && !clearPending);
    this.clearButton.visible = allowClear;
    this.clearButton.setEnabled(allowClear && !clearPending);
    const label = scanObjectsLabel(scan);
    if (this.scanButton.text !== label) this.scanButton.setText(label);
    this.syncDepthSubscription();
    for (const button of [this.scanButton, this.clearButton, this.pinButton]) {
      if (this.mini.object.visible && button.visible) button.update();
    }
    this.mini.placePinIcon(this.pinButton);
    const details = liveDepth ?? camera;
    if (this.depthSubscribed && details) this.applyDetails(details, mount, base, origin);
    else this.hideDetails();
  }

  private applyDetails(view: CameraView, mount: Pose, base: Pose, origin: Origin): void {
    const previous = this.lastDetails;
    if (!previous || previous.view !== view || previous.mount !== mount ||
        previous.base !== base || previous.origin !== origin) {
      this.lastDetails = { view, mount, base, origin };
      const optical = view.camera_optical_pose ?? composePose(mount, CAMERA_LINK_FROM_OPTICAL);
      // Draw the FOV from the marker while retaining the calibrated optical direction.
      this.setBaseRelativePose(this.frustum.object, composePose(base, {
        position: mount.position, orientation: optical.orientation,
      }), origin);
      this.setBaseRelativePose(this.depth, base, origin);
    }
    const intrinsics = view.camera_intrinsics;
    if (intrinsics !== this.lastIntrinsics) {
      this.lastIntrinsics = intrinsics;
      const { width, height, fx, fy, cx, cy } = intrinsics;
      const corners: Vec3[] = [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]]
        .map(([x, y]) => clientTrackingToWebxrPoint([
          (x - cx) / fx * FRUSTUM_DEPTH_M,
          (y - cy) / fy * FRUSTUM_DEPTH_M,
          FRUSTUM_DEPTH_M,
        ]));
      this.frustum.setSegments(corners.flatMap((corner, index) => [
        [0, 0, 0], corner, corner, corners[(index + 1) % corners.length],
      ]));
    }
    if (view.depth_points !== this.lastDepthPoints || view.bench_top_z_m !== this.lastBenchHeight) {
      this.lastDepthPoints = view.depth_points;
      this.lastBenchHeight = view.bench_top_z_m;
      const benchHeight = view.bench_top_z_m ?? 0;
      this.depth.updateSamples((view.depth_points ?? []).map(point => ({
        position: clientTrackingToWebxrPoint(point),
        height_m: point[2] - benchHeight,
      })));
    }
    this.frustum.object.visible = true;
    this.depth.visible = !!view.depth_points?.length;
  }

  private setBaseRelativePose(node: THREE.Object3D, globalPose: Pose, origin: Origin): void {
    const tracking = clientTrackingToWebxrPose(mapToClientTrackingPose(globalPose, origin));
    node.position.fromArray(tracking.position).sub(this.object.position);
    node.quaternion.fromArray(tracking.orientation);
  }

  private hideDetails(): void {
    this.frustum.object.visible = false;
    this.depth.visible = false;
  }

  hide(): void {
    this.object.visible = false;
    this.selection.setEligible(false);
    this.hovered = false;
    this.indicator.scale.setScalar(1);
    this.syncDepthSubscription();
    if (this.detached) this.resetPanel();
  }

  dispose(): void {
    this.hide();
    this.object.removeFromParent();
    for (const button of [this.scanButton, this.clearButton, this.pinButton]) {
      button.removeFromParent();
      button.dispose();
    }
    this.mini.frame.dispose();
    disposeObjectTrees([this.mini.object]);
    this.indicator.geometry.dispose();
    this.indicator.material.dispose();
    this.hoverTarget.geometry.dispose();
    this.hoverTarget.material.dispose();
    this.frustum.dispose();
    this.gizmo.dispose();
    this.depth.geometry.dispose();
    this.depth.material.dispose();
    this.title.tagDot.geometry.dispose();
    this.title.tagDot.material.dispose();
    for (const text of [this.title.tagTitle, this.title.tagStatus, this.title.tagMessage]) disposeTextResources(text);
  }
}
