// @vitest-environment jsdom
import type { InteractionPose } from "@dimos-ar-client/ClientContracts";
import { ARM_PANEL_STYLE } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import type { WorkbenchCameraView } from "@dimos-ar-client/spatial/SpatialProtocol";
import * as THREE from "three";
import { expect, it, vi } from "vitest";
import "./fixtures/xrEnvironment";
import { WorkbenchCameraMarker } from "../src/presentation/WorkbenchCameraMarker";
import { ROBOT_MINI_MARKER_STYLE } from "../src/presentation/RobotMiniPanel";
import type { RobotMarkerLabel } from "../src/presentation/RobotMarkerLabel";
import { clientTrackingToWebxrPoint, clientTrackingToWebxrQuat } from "../src/utilities/WebXRCoordinates";

vi.mock("../src/presentation/SceneResources", () => ({
  UI_FONT_REGULAR: "", UI_FONT_SEMIBOLD: "", syncText: () => {},
  disposeTextResources: () => {}, disposeObjectTrees: () => {},
}));

it("streams depth on camera hover even when only the frustum is available", () => {
  const hover = vi.fn();
  const camera = new WorkbenchCameraMarker(() => {}, () => {}, hover);
  const base: InteractionPose = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
  const mount: InteractionPose = {
    position: [.2, -.1, .3], orientation: [0, Math.SQRT1_2, 0, Math.SQRT1_2],
  };
  const origin = {
    ...base, shared_frame_id: "map", odom_reference_id: "odom", alignment_id: "a",
    tracking_reference_id: "tracking", confidence: 1, ts: 0,
  };
  const view: WorkbenchCameraView = {
    type: "workbench_camera_view",
    camera_intrinsics: { width: 640, height: 480, fx: 600, fy: 600, cx: 320, cy: 240 },
    camera_optical_pose: { position: [.21, -.09, .41], orientation: [0, 0, 0, 1] },
    depth_points: [[0, 0, .1], [0, .1, .2]], bench_top_z_m: -.02,
  };
  const timer = { pending: true, text: "", elapsedS: 4 };
  const gizmo = camera.object.getObjectByName("Workbench camera pose gizmo")!;
  const indicator = camera.object.getObjectByName("Workbench camera indicator") as THREE.Mesh<THREE.SphereGeometry>;
  const title = camera.object.getObjectByName("RobotMarkerLabel") as RobotMarkerLabel;
  expect(indicator.geometry.parameters.radius).toBe(ROBOT_MINI_MARKER_STYLE.radiusM);
  expect(gizmo.scale.x).toBeCloseTo(.24);
  expect(title.scale.x).toBe(ROBOT_MINI_MARKER_STYLE.labelScale);
  expect(title.position.y).toBeGreaterThan(ROBOT_MINI_MARKER_STYLE.radiusM);
  expect(title.position.y).toBeLessThan(ROBOT_MINI_MARKER_STYLE.labelHeightM);
  expect(title.tagTitle).toMatchObject({ text: "Realsense d435i", anchorY: "bottom", position: { x: 0, y: 0 } });
  const panel = camera.object.getObjectByName("Workbench camera mini panel")!;
  expect(panel.children.find(node => "text" in node)).toMatchObject({ text: "Realsense d435i" });
  expect(title.tagStatus.visible).toBe(false);
  expect(title.tagDot.visible).toBe(false);
  expect(title.tagMessage.visible).toBe(false);
  const frustum = camera.object.getObjectByName("Workbench camera frustum")!;
  const cloud = camera.object.getObjectByName("Workbench camera scan depth") as THREE.Points;
  const hoverTarget = camera.object.getObjectByName("Workbench camera marker hover target")!;
  camera.hover([hoverTarget]);
  camera.apply(mount, base, origin, [0, 1, 0], undefined, { ...view, depth_points: undefined }, true);
  expect(hover).toHaveBeenLastCalledWith(true);
  expect(frustum.visible).toBe(true);
  expect(cloud.visible).toBe(false);
  const lens = new THREE.Vector3(...clientTrackingToWebxrPoint(view.camera_optical_pose!.position));
  expect(indicator.getWorldPosition(new THREE.Vector3()).distanceTo(lens)).toBeLessThan(1e-6);
  camera.apply(mount, base, origin, [0, 1, 0], timer, view, true);
  expect(cloud.visible).toBe(true);
  camera.hover([], true);
  expect(hover).toHaveBeenLastCalledWith(true);
  camera.apply(mount, base, origin, [0, 1, 0], timer, view, true, view, true);
  expect(gizmo.visible).toBe(true);
  expect(gizmo.quaternion.angleTo(new THREE.Quaternion(...clientTrackingToWebxrQuat(mount.orientation))))
    .toBeLessThan(1e-6);
  expect(frustum.visible).toBe(true);
  expect(cloud.visible).toBe(true);
  expect(frustum.getWorldPosition(new THREE.Vector3()).distanceTo(
    indicator.getWorldPosition(new THREE.Vector3()),
  )).toBeLessThan(1e-6);
  expect(frustum.quaternion.angleTo(new THREE.Quaternion(...clientTrackingToWebxrQuat(
    view.camera_optical_pose!.orientation,
  )))).toBeLessThan(1e-6);
  expect(cloud.getWorldPosition(new THREE.Vector3()).length()).toBeLessThan(1e-6);
  expect(cloud.geometry.drawRange.count).toBe(2);
  const liveView: WorkbenchCameraView = {
    ...view, camera_optical_pose: { position: [.23, -.08, .41], orientation: [0, 0, 0, 1] },
  };
  camera.apply(mount, base, origin, [0, 1, 0], timer, view, true, liveView, true);
  const liveLens = new THREE.Vector3(...clientTrackingToWebxrPoint(liveView.camera_optical_pose!.position));
  expect(indicator.getWorldPosition(new THREE.Vector3()).distanceTo(liveLens)).toBeLessThan(1e-6);
  expect(frustum.getWorldPosition(new THREE.Vector3()).distanceTo(liveLens)).toBeLessThan(1e-6);
  expect(cloud.getWorldPosition(new THREE.Vector3()).length()).toBeLessThan(1e-6);
  const depthGeometry = cloud.geometry;
  camera.apply(mount, base, origin, [0, 1, 0], { ...timer, elapsedS: 5 }, { ...view }, false, view, true);
  expect(gizmo.visible).toBe(false);
  expect(cloud.geometry).toBe(depthGeometry);
  const button = camera.buttonTarget?.parent;
  expect(button).toMatchObject({ text: "Detecting… 5s", enabled: false });
  expect(button!.parent!.scale.y).toBeCloseTo(ARM_PANEL_STYLE.defaultScale);
  expect(button!.parent!.position.y).toBeCloseTo(-.13);
  expect(camera.touchTargets.find(target => target.parent?.name === "Clear") ??
    camera.touchTargets.find(target => target.name === "Button: Clear")).toBeDefined();
  camera.hover([]);
  expect(frustum.visible).toBe(false);
  expect(cloud.visible).toBe(false);
  expect(hover).toHaveBeenLastCalledWith(false);
  camera.apply(mount, base, origin, [0, 1, 0], { pending: false, text: "", elapsedS: null }, view);
  expect(button).toMatchObject({ text: "Detect Objects", enabled: true });

  let bar: THREE.Object3D | undefined;
  panel.traverse(node => { if (node.userData.panelHandle === "bar") bar = node; });
  const target = bar!.getWorldPosition(new THREE.Vector3());
  const ray = { origin: target.clone().add(new THREE.Vector3(0, 0, 1)).toArray(),
    direction: [0, 0, -1] as [number, number, number] };
  expect(camera.beginPanel(bar!, ray.origin, [0, 0, 0, 1], ray)).toBe(true);
  expect(panel.parent).toBe(camera.object);
  const pin = camera.touchTargets.find(candidate => candidate.name === "Workbench camera pin")!;
  camera.setActivationGuard(() => true);
  const control = pin.parent as unknown as { onTriggered(id: number): void };
  control.onTriggered(0);
  expect(panel.parent?.name).toBe("Workbench camera dock");
  expect(panel.position.y).toBeCloseTo(-.13);
  camera.dispose();
});

it("keeps live depth selected away from hover and drops selection across tracking loss", () => {
  const subscription = vi.fn();
  const camera = new WorkbenchCameraMarker(() => {}, () => {}, subscription);
  const pose: InteractionPose = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
  const origin = { ...pose, shared_frame_id: "map", odom_reference_id: "odom", alignment_id: "a",
    tracking_reference_id: "tracking", confidence: 1, ts: 0 };
  const view: WorkbenchCameraView = { type: "workbench_camera_view",
    camera_intrinsics: { width: 640, height: 480, fx: 600, fy: 600, cx: 320, cy: 240 },
    depth_points: [[0, 0, .1]], bench_top_z_m: -.02 };
  const update = () => camera.apply(pose, pose, origin, [0, 1, 0], undefined, null, false, view);
  const sphere = camera.object.getObjectByName("Workbench camera indicator")!;
  const depth = camera.object.getObjectByName("Workbench camera scan depth")!;

  camera.toggleSelection();
  expect(camera.isSelected()).toBe(false);
  update();
  camera.hover([camera.markerTarget], false, .1);
  expect(sphere.scale.x).toBeGreaterThan(1);
  camera.toggleSelection();
  camera.hover([], false, .1);
  update();
  expect(camera.isSelected()).toBe(true);
  expect(depth.visible).toBe(true);
  expect(subscription.mock.calls).toEqual([[true]]);
  camera.toggleSelection();
  expect(depth.visible).toBe(false);
  expect(subscription.mock.calls).toEqual([[true], [false]]);

  camera.toggleSelection();
  camera.hide();
  expect(camera.isSelected()).toBe(false);
  expect(sphere.scale.x).toBe(1);
  expect(subscription.mock.calls).toEqual([[true], [false], [true], [false]]);
  update();
  expect(depth.visible).toBe(false);
  expect(subscription).toHaveBeenCalledTimes(4);
  camera.dispose();
});
