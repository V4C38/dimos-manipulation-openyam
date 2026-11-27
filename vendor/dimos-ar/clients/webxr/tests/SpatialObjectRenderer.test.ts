import { describe, expect, it, vi } from "vitest";
import * as THREE from "three";
vi.mock("../src/presentation/SceneResources", () => ({ UI_FONT_REGULAR: "", syncText: () => {}, disposeTextResources: () => {}, disposeObjectTrees: () => {} }));
import { SpatialObjectRenderer } from "../src/manipulation/SpatialObjectRenderer";
import { WebXRSpatialController } from "../src/manipulation/WebXRSpatialController";
const origin = {shared_frame_id:"map",odom_reference_id:"odom",alignment_id:"a",tracking_reference_id:"tracking",position:[0,0,0] as [number,number,number],orientation:[0,0,0,1] as [number,number,number,number],confidence:1,ts:0};
const box = {object_id:"cup",label:"cup",state:"observed",position:[.3,.1,.2] as [number,number,number],orientation:[0,0,0,1] as [number,number,number,number],size:[.04,.06,.08] as [number,number,number]};
describe("spatial host presentation", () => {
  it("shows observed geometry and a separately staged clone", () => {
    const renderer = new SpatialObjectRenderer();
    renderer.apply([box],{...box,position:[.4,.1,.4]},origin,true);
    const candidates: THREE.Object3D[]=[];renderer.object.traverse(node=>{if(node.userData.spatialObjectId)candidates.push(node);});
    expect(candidates).toHaveLength(2);
    expect(candidates[0].scale.toArray()).toEqual([.06,.08,.04]);
    renderer.apply([],null,origin,false);expect(renderer.object.children.filter(n=>n instanceof THREE.Group)).toHaveLength(0);
    renderer.dispose();
  });
  it("normal release stages; interrupted input cancels", () => {
    const end=vi.fn(),place=vi.fn();
    const port={objects:[box],draft:null,editable:true,previewJoints:null,begin:vi.fn(()=>true),aim:vi.fn(),end,place,tick:vi.fn(),suspend:vi.fn()};
    const controller=new WebXRSpatialController(port,()=>origin,()=>0,()=>null);
    const target=new THREE.Mesh();target.userData.spatialObjectId="cup";
    expect(controller.begin(target,[0,0,0],[0,0,0,1])).toBe(true);
    controller.end(true);expect(end).toHaveBeenLastCalledWith(true);expect(place).not.toHaveBeenCalled();
    controller.suspend();expect(end).toHaveBeenLastCalledWith(false);
    controller.dispose();
  });
});
