// @vitest-environment jsdom
import { describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import "./fixtures/xrEnvironment";
import { WebXRSpatialController, type SpatialInteractionPort } from "../src/manipulation/WebXRSpatialController";
import type { SpatialBox } from "../src/manipulation/SpatialObjectRenderer";
import type { ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";

vi.mock("../src/presentation/SceneResources", () => ({
  UI_FONT_REGULAR: "", UI_FONT_SEMIBOLD: "", syncText: () => {}, disposeTextResources: () => {},
  disposeObjectTrees: () => {},
}));

const origin: ClientTrackingOrigin = {
  shared_frame_id: "map", odom_reference_id: "odom", alignment_id: "a",
  tracking_reference_id: "tracking", position: [0, 0, 0], orientation: [0, 0, 0, 1],
  confidence: 1, ts: 0,
};
const box: SpatialBox = {
  object_id: "cup", label: "cup", state: "observed", observation_revision: 7,
  position: [0.3, 0.1, 0.2], orientation: [0, 0, 0, 1], size: [0.04, 0.06, 0.08],
};

function fixture(staged = true) {
  let now = 1;
  const state = { placementPending: false };
  const port = {
    objects: [box], draft: staged ? { ...box } : null, editable: true, boxMenuAvailable: true,
    get placementPending() { return state.placementPending; },
    previewJoints: null,
    canPickup: vi.fn(() => true), pickup: vi.fn(() => true), previewPickup: vi.fn(() => true),
    canPlaceAction: vi.fn<SpatialInteractionPort["canPlaceAction"]>(() => true),
    begin: vi.fn(() => true), aim: vi.fn((pose: Pick<SpatialBox, "position" | "orientation">) => {
      port.draft = { ...box, ...pose };
    }),
    end: vi.fn(), execute: vi.fn(), previewPlacement: vi.fn(),
    resetPlacement: vi.fn(() => { port.draft = null; }), tick: vi.fn(), suspend: vi.fn(),
  } satisfies SpatialInteractionPort;
  const controller = new WebXRSpatialController(port, () => origin, () => now, () => null);
  const frame = (elapsed = 0.05) => {
    now += elapsed;
    controller.tick(elapsed, true, [0, 1, 0]);
  };
  frame();
  return { controller, port, frame, state };
}

describe("WebXR staged boxes", () => {
  it("places the staged box without changing the placement preview or pickup actions", () => {
    const { controller, port, frame } = fixture();
    controller.hover([controller.renderer.draftCollider!]);
    frame();

    const place = controller.object.getObjectByName("Button: Place")!;
    const preview = controller.object.getObjectsByProperty("name", "Button: Preview")
      .find(node => node.userData.spatialPlacementAction === "preview")!;
    expect(controller.object.getObjectByName("Button: Execute")).toBeUndefined();
    expect(place.userData.spatialPlacementAction).toBe("execute");
    expect(controller.canInteract(place)).toBe(true);
    expect(controller.canInteract(preview)).toBe(true);

    controller.begin(preview, [0, 0, 0], [0, 0, 0, 1]);
    expect(port.previewPlacement).toHaveBeenCalledOnce();
    expect(port.execute).not.toHaveBeenCalled();
    controller.begin(place, [0, 0, 0], [0, 0, 0, 1]);
    expect(port.execute).toHaveBeenCalledOnce();
    port.canPlaceAction.mockReturnValue(false);
    frame();
    expect(controller.canInteract(place)).toBe(true);
    controller.begin(place, [0, 0, 0], [0, 0, 0, 1]);
    expect(port.execute).toHaveBeenCalledTimes(2);
    expect(port.pickup).not.toHaveBeenCalled();
    controller.dispose();
  });

  it("smooths translation more than rotation and releases the rendered pose", () => {
    const { controller, frame, port } = fixture();
    const staged = controller.renderer.draftCollider!;
    expect(controller.begin(staged, [0, 0, 0], [0, 0, 0, 1])).toBe(true);
    const duplicate = controller.grabbedTarget!;
    expect(duplicate).toBe(controller.renderer.draftCollider);
    const localPoint = new THREE.Vector3(0.5, 0.25, 0);
    const contact = duplicate.localToWorld(localPoint.clone());
    const start = duplicate.getWorldPosition(new THREE.Vector3());
    const orientation = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
    const translation = new THREE.Vector3(0.16, 0.02, -0.11);
    const destination = start.clone().applyQuaternion(orientation).add(translation);
    frame();
    controller.hold(translation.toArray(), orientation.toArray());

    const displayedCenter = duplicate.getWorldPosition(new THREE.Vector3());
    const displayedRotation = duplicate.getWorldQuaternion(new THREE.Quaternion());
    const translationFraction = start.distanceTo(displayedCenter) / start.distanceTo(destination);
    const rotationFraction = new THREE.Quaternion().angleTo(displayedRotation) / (Math.PI / 2);
    expect(translationFraction).toBeGreaterThan(0);
    expect(translationFraction).toBeLessThan(.35);
    expect(rotationFraction).toBeGreaterThan(translationFraction);
    expect(rotationFraction).toBeLessThan(1);
    const expected = contact.sub(start).applyQuaternion(displayedRotation).add(displayedCenter);
    expect(duplicate.localToWorld(localPoint).distanceTo(expected)).toBeLessThan(1e-6);

    frame();
    controller.hold(translation.toArray(), orientation.toArray());
    expect(duplicate.getWorldPosition(new THREE.Vector3()).distanceTo(destination))
      .toBeLessThan(displayedCenter.distanceTo(destination));
    const lastDisplayed = duplicate.localToWorld(localPoint.clone());
    const lastAim = port.aim.mock.lastCall?.[0];
    controller.end(true);
    expect(port.end).toHaveBeenCalledWith(true);
    expect(port.aim).toHaveBeenCalledTimes(2);
    expect(port.draft).toMatchObject(lastAim!);
    expect(duplicate.localToWorld(localPoint).distanceTo(lastDisplayed)).toBeLessThan(1e-6);
    controller.dispose();
  });

  it("keeps the menu through hover, the one-second grace period, and an advisory request", () => {
    const { controller, port, frame, state } = fixture();
    const clone = controller.renderer.draftCollider!;
    controller.hover([clone]);
    frame();
    const source = controller.object.getObjectsByProperty("type", "Mesh")
      .find(node => node.userData.spatialObservation === true)!;
    const preview = controller.object.getObjectsByProperty("name", "Button: Preview")
      .find(node => node.userData.spatialPlacementAction === "preview")!;
    const menu = preview.parent!.parent!;
    expect(controller.object.getObjectByName("Button: Reset")).toBeUndefined();
    expect(menu.visible).toBe(true);

    controller.hover([preview]);
    frame();
    controller.hover([]);
    const fullScale = menu.scale.x;
    frame(0.90);
    expect(menu.scale.x).toBeGreaterThanOrEqual(fullScale);
    expect(menu.scale.x).toBeCloseTo(.8, 3);
    const objectCenter = clone.getWorldPosition(new THREE.Vector3());
    const menuCenter = menu.getWorldPosition(new THREE.Vector3());
    const away = objectCenter.clone().sub(new THREE.Vector3(0, 1, 0)).setY(0).normalize();
    expect(menuCenter.clone().sub(objectCenter).dot(away)).toBeCloseTo(.035);
    expect(menuCenter.y - objectCenter.y - clone.scale.y / 2).toBeCloseTo(.035, 3);
    const graceScale = menu.scale.x;
    frame(0.1);
    expect(menu.scale.x).toBeLessThan(graceScale);

    state.placementPending = true;
    port.canPlaceAction.mockReturnValue(false);
    frame(3);
    expect(menu.visible).toBe(true);
    expect(preview.userData.interactionEnabled).toBe(true);
    expect(controller.canInteract(preview)).toBe(true);
    expect(controller.canInteract(preview, true)).toBe(true);
    controller.begin(preview, [0, 0, 0], [0, 0, 0, 1]);
    expect(port.previewPlacement).toHaveBeenCalledOnce();
    expect(controller.canInteract(source)).toBe(true);
    expect(controller.begin(source, [0, 0, 0], [0, 0, 0, 1])).toBe(false);
    expect(port.resetPlacement).toHaveBeenCalledOnce();
    expect(port.begin).not.toHaveBeenCalled();
    expect(controller.renderer.draftCollider).toBeNull();
    controller.dispose();
  });
});


it("shows a pickup Preview below Pick Up and hides both on grab", () => {
  const {controller, port, frame} = fixture(false);
  const source = controller.object.getObjectsByProperty("type", "Mesh")
    .find(node => node.userData.spatialObservation === true)!;
  controller.hover([source]);
  frame();
  const pickup = controller.object.getObjectByName("Button: Pick Up")!;
  const preview = controller.object.getObjectsByProperty("name", "Button: Preview")
    .find(node => node.userData.spatialPlacementAction === "preview_pickup")!;
  expect(preview.parent!.position.y).toBeLessThan(pickup.parent!.position.y);
  expect(controller.canInteract(pickup)).toBe(true);
  expect(controller.canInteract(preview)).toBe(true);
  controller.begin(preview, [0, 0, 0], [0, 0, 0, 1]);
  expect(port.previewPickup).toHaveBeenCalledWith("cup", 7);
  controller.begin(pickup, [0, 0, 0], [0, 0, 0, 1]);
  expect(port.pickup).toHaveBeenCalledWith("cup", 7);
  expect(controller.canInteract(pickup)).toBe(false);
  controller.hover([source]);
  frame();
  expect(controller.canInteract(pickup)).toBe(true);
  controller.begin(source, [0, 0, 0], [0, 0, 0, 1]);
  expect(controller.canInteract(pickup)).toBe(false);
  expect(controller.canInteract(preview)).toBe(false);
  controller.dispose();
});
