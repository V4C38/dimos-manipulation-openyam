import { describe, expect, it } from "vitest";
import { SpatialController } from "../src/spatial/SpatialController";
import { decodeSpatial, validateSpatialObject, type MotionPreview } from "../src/spatial/SpatialProtocol";
const preview = (): MotionPreview => ({ type: "motion_preview", preview_id: "p", plan_id: "exact", task_id: "task", task_generation: 3, target_revision: 4, scene_revision: 5, attachment_revision: 6, model_signature: "sig", bulk_epoch: "epoch", duration_s: 1, deadline_ts: 5, trajectory_ref: {epoch:"epoch",id:"t",revision:1}, trajectory: {joint_names:["j"],duration:2,trajectory:[{time:0,positions:[0]},{time:2,positions:[2]}]} });
describe("spatial protocol and presentation", () => {
  it("rejects nonfinite geometry and oversized catalogs", () => {
    expect(() => validateSpatialObject({object_id:"a", observation_revision:1,label:"a",position:[NaN,0,0],orientation:[0,0,0,1],size:[1,1,1],timestamp:0,state:"observed"})).toThrow();
    expect(() => decodeSpatial({type:"spatial_scene",scene_revision:1,shared_frame_id:"s",odom_reference_id:"o",objects_ref:{epoch:"e",id:"i",revision:1},objects:Array(257).fill({})})).toThrow();
  });
  it("acknowledges exact identity after active rendered animation and holds endpoint", () => {
    let now = 0; const sent: string[] = [];
    const c = new SpatialController({send:t=>sent.push(t),now:()=>now,clientId:()=>"client"});
    c.apply(preview());
    for (let i=0;i<10;i++) {now+=.1;c.tick(.1,true,true);}
    now+=.1;c.tick(.1,true,true);
    expect(sent).toHaveLength(1);
    expect(JSON.parse(sent[0])).toMatchObject({type:"motion_preview_receipt_request",plan_id:"exact",task_generation:3,status:"completed"});
    expect(c.previewJoints).toEqual({j:2});
  });
  it("never acknowledges incomplete bulk, inactive localization or unrendered frames", () => {
    let now=0;const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>now,clientId:()=>"c"});
    c.apply(preview());for(let i=0;i<20;i++){now+=.1;c.tick(.1,false);}expect(sent).toEqual([]);
    for(let i=0;i<10;i++){now+=.1;c.tick(.1,true,false);}expect(sent).toEqual([]);
    c.suspend();expect(JSON.parse(sent[0]).status).toBe("failed");
    const p=preview();delete p.trajectory;c.apply(p);now=4;c.tick(.1,true);expect(sent).toHaveLength(1);now=5;c.tick(.1,true);expect(JSON.parse(sent[1]).status).toBe("failed");
  });
  it("does not replay previews after reconnect reset", () => {const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>0,clientId:()=>"c"});c.apply(preview());c.reset();c.tick(1,true);expect(sent).toEqual([]);});
  it("waits for normal release acknowledgement before Place and never stages cancellation", () => {
    const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>0,clientId:()=>"client"});
    c.apply({type:"spatial_scene",scene_revision:1,shared_frame_id:"s",odom_reference_id:"o",objects_ref:{epoch:"e",id:"obj",revision:1},objects:[{object_id:"a",observation_revision:1,label:"box",position:[0,0,0],orientation:[0,0,0,1],size:[1,1,1],timestamp:0,state:"observed"}]});
    const state:any={type:"interaction_state",epoch:"e",revision:1,mode:"agent",authority:null,targets:[],following_tail:null,motion_busy:false,preview:null,active_goal:null};
    c.applyInteraction(state);expect(c.begin("a")).toBe(true);
    const acquisition=JSON.parse(sent[0]).acquisition_id;
    c.applyInteraction({...state,revision:2,authority:{client_id:"client",acquisition_id:acquisition,lease_id:"l",sequence:0,kind:"object_placement"}});
    c.aim({position:[1,2,3],orientation:[0,0,1,0]});c.end(true);expect(c.place()).toBe(false);
    c.applyInteraction({...state,revision:3,targets:[{domain:"object",object_id:"a",revision:2,phase:"staged",position:[1,2,3],orientation:[0,0,1,0]}]});
    c.end(true);c.end(false);expect(c.draft?.object_id).toBe("a");
    expect(c.place()).toBe(true);expect(JSON.parse(sent.at(-1)!)).toMatchObject({type:"spatial_intent_request",object_id:"a",target_revision:2});expect(c.place()).toBe(false);
  });

  it("waits for the endpoint render before acknowledging completion", () => {
    let now=0;const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>now,clientId:()=>"c"});
    c.apply(preview());
    for(let i=0;i<4;i++){now+=.25;c.tick(.25,true,true);}
    expect(c.previewJoints).toEqual({j:2});expect(sent).toEqual([]);
    now+=.5;c.tick(.5,true,true);expect(sent).toEqual([]);
    now+=.1;c.tick(.1,true,false);expect(sent).toEqual([]);
    now+=.1;c.tick(.1,true,true);expect(JSON.parse(sent[0]).status).toBe("completed");
  });

});

it("retains admission feedback and the accepted task outcome without stale-task overwrite", () => {
  const c = new SpatialController({send:()=>{}, now:()=>0, clientId:()=>"c"});
  for (const status of ["busy", "stale", "rejected"] as const) {
    c.apply({type:"spatial_intent_result",request_id:status,status,reason:"reason"});
    expect(c.intentResult?.status).toBe(status); expect(c.status?.text).toContain(status); expect(c.status?.tone).toBe("warning");
  }
  c.apply({type:"spatial_intent_result",request_id:"r",status:"accepted",task_id:"current"});
  c.apply({type:"spatial_task",task_id:"current",phase:"planning"});
  expect(c.task?.phase).toBe("planning");expect(c.status?.glyph).toBe("busy");
  c.apply({type:"spatial_task",task_id:"old",phase:"terminal",outcome:"failed"});
  expect(c.task?.task_id).toBe("current");
  c.apply({type:"spatial_task",task_id:"current",phase:"terminal",outcome:"completed"});
  expect(c.task?.outcome).toBe("completed");expect(c.status).toMatchObject({text:"Placement: completed",tone:"success",glyph:"check",terminal:true});
  c.reset();expect(c.task).toBeNull();expect(c.intentResult).toBeNull();
});
