// @vitest-environment jsdom
import { describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import "./fixtures/xrEnvironment";
vi.mock("../src/presentation/SceneResources", () => ({ UI_FONT_REGULAR: "", UI_FONT_SEMIBOLD: "", syncText: () => {}, disposeTextResources: () => {}, disposeObjectTrees: () => {} }));
import { SpatialObjectRenderer } from "../src/manipulation/SpatialObjectRenderer";
import { WebXRSpatialController } from "../src/manipulation/WebXRSpatialController";
import type { SpatialObjectPoint } from "@dimos-ar-client/spatial/SpatialProtocol";
import { clientTrackingToWebxrPoint } from "../src/utilities/WebXRCoordinates";
const origin = {shared_frame_id:"map",odom_reference_id:"odom",alignment_id:"a",tracking_reference_id:"tracking",position:[0,0,0] as [number,number,number],orientation:[0,0,0,1] as [number,number,number,number],confidence:1,ts:0};
const box = {object_id:"cup",label:"cup",state:"observed",position:[.3,.1,.2] as [number,number,number],orientation:[0,0,0,1] as [number,number,number,number],size:[.04,.06,.08] as [number,number,number]};
describe("spatial host presentation", () => {
  it("shows observed geometry and a separately staged clone", () => {
    const renderer = new SpatialObjectRenderer();
    renderer.apply([box],{...box,position:[.4,.1,.4]},origin,true);
    const candidates: THREE.Object3D[]=[];renderer.object.traverse(node=>{if(node.userData.spatialObjectId)candidates.push(node);});
    expect(candidates).toHaveLength(2);
    const observed = candidates.find(node => node.userData.spatialObservation)!;
    expect(observed.scale.toArray()).toEqual([.06,.08,.04]);
    renderer.tick(.24);
    renderer.apply([], null, origin, false);
    expect(renderer.draftCollider).toBeNull();
    expect(observed.parent).toBeNull();
    expect(renderer.getSourceActionAnchor(box.object_id, new THREE.Vector3())).toBe(false);
    expect(renderer.object.children.some(node => node instanceof THREE.Group && node.visible)).toBe(true);
    renderer.tick(.24);
    expect(renderer.object.children.some(node => node instanceof THREE.Group && node.visible)).toBe(false);
    renderer.dispose();
  });

  it("extends an observed and staged box below its measured pose and samples", () => {
    const renderer = new SpatialObjectRenderer();
    const apple = { ...box, display_bottom_extension_m: .02 };
    const draft = { ...apple, position: [.4, .1, .4] as [number, number, number] };
    const points: SpatialObjectPoint[] = [{ object_id: apple.object_id, position: apple.position, height_m: .2 }];
    renderer.apply([apple], draft, origin, true, points);
    const collider = renderer.draftCollider!;
    expect(collider.position.y).toBeCloseTo(-.01);
    expect(collider.scale.y).toBeCloseTo(.10);
    expect(collider.parent?.position.toArray()).toEqual(clientTrackingToWebxrPoint(draft.position));
    const cloud = renderer.object.getObjectByName("Object cloud cup") as THREE.Points;
    expect(cloud.localToWorld(new THREE.Vector3().fromBufferAttribute(
      cloud.geometry.getAttribute("position"), 0,
    )).toArray()).toEqual(clientTrackingToWebxrPoint(draft.position));
    const top = new THREE.Vector3();
    expect(renderer.getDraftActionAnchor(top)).toBe(true);
    expect(top.y).toBeCloseTo(.44);
    renderer.dispose();
  });

  it("keeps the admitted target after its observation disappears and while a new box is edited", () => {
    const renderer = new SpatialObjectRenderer();
    const placement = { ...box, position: [.4, .1, .4] as [number, number, number] };
    renderer.apply([], null, origin, true, [], placement);
    expect(renderer.draftCollider?.scale.toArray()).toEqual([.06, .08, .04]);
    const edited = { ...placement, position: [.5, .2, .4] as [number, number, number] };
    renderer.apply([], edited, origin, true, [], placement);
    expect(renderer.object.children.filter(node => node instanceof THREE.Group && node.visible)).toHaveLength(2);
    renderer.apply([], edited, origin, true);
    expect(renderer.object.children.filter(node => node instanceof THREE.Group && node.visible)).toHaveLength(1);
    expect(renderer.draftCollider?.parent?.position.toArray()).toEqual(clientTrackingToWebxrPoint(edited.position));
    renderer.dispose();
  });

  it("reveals the bottom outline first and reverses a clear if the same object returns", () => {
    const renderer = new SpatialObjectRenderer();
    const objects = [box];
    renderer.apply(objects, null, origin, true);
    const group = renderer.object.children.find(node => node instanceof THREE.Group && node.visible)!;
    const outline = group.children.find(node => (node as THREE.Mesh).material instanceof THREE.ShaderMaterial)!;
    expect(outline.visible).toBe(false);
    renderer.tick(.096);
    expect(outline.scale.toArray()).toEqual([1, 0, 1]);
    expect(outline.position.y).toBeCloseTo(-.04);
    renderer.tick(.144);
    expect(outline.scale.toArray()).toEqual([1, 1, 1]);

    renderer.apply([], null, origin, false);
    renderer.tick(.08);
    expect(outline.scale.y).toBeGreaterThan(0);
    expect(outline.scale.y).toBeLessThan(1);
    renderer.apply(objects, null, origin, true);
    renderer.tick(.08);
    expect(outline.scale.y).toBeCloseTo(1);
    expect(outline.parent).toBe(group);
    renderer.dispose();
  });

  it("moves only the staged object's tagged samples and restores them on Reset", () => {
    const renderer = new SpatialObjectRenderer();
    const objects = [box, { ...box, object_id: "overlapping" }];
    const points: SpatialObjectPoint[] = [
      { object_id: box.object_id, position: [.31, .1, .2], height_m: .2 },
      { object_id: "overlapping", position: [.31, .1, .2], height_m: .2 },
    ];
    renderer.apply(objects, null, origin, true, points);
    const cloud = renderer.object.getObjectByName("Object cloud cup") as THREE.Points;
    const otherCloud = renderer.object.getObjectByName("Object cloud overlapping") as THREE.Points;
    const source = cloud.parent!;
    const geometry = cloud.geometry;
    expect(geometry.drawRange.count).toBe(1);
    expect(otherCloud.geometry.drawRange.count).toBe(1);

    renderer.apply(objects, { ...box }, origin, true, points);
    expect(cloud.parent).toBe(renderer.draftCollider?.parent);
    expect(cloud.visible).toBe(true);
    expect(otherCloud.visible).toBe(false);
    expect(otherCloud.parent).not.toBe(cloud.parent);

    const rotation = Math.SQRT1_2;
    renderer.apply(objects, {
      ...box, position: [.4, .15, .35], orientation: [0, 0, rotation, rotation],
    }, origin, true, points);
    const actual = cloud.localToWorld(new THREE.Vector3().fromBufferAttribute(
      geometry.getAttribute("position"), 0,
    ));
    const expected = new THREE.Vector3(...clientTrackingToWebxrPoint([.4, .16, .35]));
    expect(actual.distanceTo(expected)).toBeLessThan(1e-6);
    expect(cloud.geometry).toBe(geometry);

    renderer.apply(objects, null, origin, true, points);
    expect(cloud.parent).toBe(source);
    expect(cloud.geometry).toBe(geometry);
    renderer.dispose();
  });
  it("normal release stages; interrupted input cancels", () => {
    const end=vi.fn(),execute=vi.fn();
    const port={objects:[box],draft:null,editable:true,boxMenuAvailable:false,placementPending:false,canPlaceAction:()=>false,previewJoints:null,begin:vi.fn(()=>true),aim:vi.fn(),end,execute,previewPlacement:vi.fn(),resetPlacement:vi.fn(),tick:vi.fn(),suspend:vi.fn()};
    const controller=new WebXRSpatialController(port,()=>origin,()=>0,()=>null);
    const target=new THREE.Mesh();target.userData.spatialObjectId="cup";
    expect(controller.begin(target,[0,0,0],[0,0,0,1])).toBe(true);
    controller.end(true);expect(end).toHaveBeenLastCalledWith(true);expect(execute).not.toHaveBeenCalled();
    controller.suspend();expect(end).toHaveBeenLastCalledWith(false);
    controller.dispose();
  });
});
