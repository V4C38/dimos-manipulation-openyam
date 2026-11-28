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
    expect(c.previewJoints).toBeNull();
  });
  it("never acknowledges incomplete bulk, inactive localization or unrendered frames", () => {
    let now=0;const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>now,clientId:()=>"c"});
    c.apply(preview());for(let i=0;i<20;i++){now+=.1;c.tick(.1,false);}expect(sent).toEqual([]);
    for(let i=0;i<10;i++){now+=.1;c.tick(.1,true,false);}expect(sent).toEqual([]);
    c.suspend();expect(JSON.parse(sent[0]).status).toBe("failed");
    const p={...preview(),preview_id:"missing"};delete p.trajectory;c.apply(p);now=4;c.tick(.1,true);expect(sent).toHaveLength(1);now=5;c.tick(.1,true);expect(JSON.parse(sent[1]).status).toBe("failed");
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

function stagedBox(acknowledge = true, grab = true) {
  let now = 0;
  const sent: Record<string, unknown>[] = [];
  const c = new SpatialController({send: text => sent.push(JSON.parse(text)), now: () => now, clientId: () => "c"});
  const scene = {
    type: "spatial_scene", scene_revision: 1, shared_frame_id: "s", odom_reference_id: "o",
    objects_ref: {epoch: "e", id: "boxes", revision: 1},
    objects: [{object_id: "a", observation_revision: 1, label: "box", position: [0, 0, 0],
      orientation: [0, 0, 0, 1], size: [1, 1, 1], timestamp: 0, state: "observed"}],
  } as const;
  const state = {type: "interaction_state", epoch: "e", revision: 1, mode: "manual",
    authority: null, targets: [], following_tail: null, motion_busy: false, preview: null, active_goal: null} as const;
  c.apply(scene as Parameters<typeof c.apply>[0]);
  c.applyInteraction({...state, targets: []});
  if (grab) {
    expect(c.begin("a")).toBe(true);
    c.applyInteraction({...state, revision: 2, targets: [], authority: {
      client_id: "c", kind: "object_placement", acquisition_id: String(sent[0].acquisition_id),
      lease_id: "lease", sequence: 0, expires_at: 1, object_id: "a", source_id: "spatial", held: true,
    }});
    c.aim({position: [1, 2, 3], orientation: [0, 0, 1, 0]});
    c.end(true);
  }
  const release = () => c.applyInteraction({...state, revision: 3, targets: [{domain: "object", object_id: "a", revision: 4,
    phase: "staged", position: [1, 2, 3], orientation: [0, 0, 1, 0], sample_ts: 0, sequence: 2}]});
  if (acknowledge && grab) release();
  return {c, sent, state, release, time: (value: number) => { now = value; }};
}

it("waits for complete advisory bulk and never sends a motion or presentation receipt", () => {
  const {c, sent, time} = stagedBox();
  expect(c.previewPlacement()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  const advisory = {...preview(), advisory: true, task_id: requestId};
  c.apply({...advisory, trajectory: undefined});
  c.apply({type: "spatial_intent_result", request_id: requestId, status: "accepted"});
  expect(c.previewJoints).toBeNull();
  expect(c.canPlaceAction("reset")).toBe(true);
  c.apply(advisory);
  expect(c.previewJoints).toEqual({j: 0});
  for (let i = 1; i <= 5; i++) { time(i / 4); c.tick(.25, true); }
  expect(c.status?.text).toBe("Placement preview complete");
  expect(sent.filter(value => value.type !== "interaction_request")).toEqual([
    expect.objectContaining({type: "spatial_intent_request", action: "preview"}),
  ]);
});

it("shows the authoritative executing phase even with a retained preview sample", () => {
  const { c, sent } = stagedBox();
  expect(c.execute()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  c.apply({ type: "spatial_intent_result", request_id: requestId, status: "accepted", task_id: "task" });
  c.apply({ type: "spatial_task", task_id: "task", phase: "preview", revision: 1 });
  c.apply(preview());
  expect(c.activity).toBe("Previewing");
  c.apply({ type: "spatial_task", task_id: "task", phase: "executing", revision: 2 });
  expect(c.previewJoints).toEqual({ j: 0 });
  expect(c.activity).toBe("Executing");
  c.apply({ type: "spatial_task", task_id: "task", phase: "preview", revision: 3 });
  expect(c.activity).toBe("Previewing");
});

it("lets Reset supersede advisory Preview and ignores both late replies", () => {
  const {c, sent} = stagedBox();
  c.previewPlacement();
  const requestId = String(sent.at(-1)!.request_id);
  expect(c.resetPlacement()).toBe(true);
  c.apply({...preview(), advisory: true, task_id: requestId});
  c.apply({type: "spatial_intent_result", request_id: requestId, status: "rejected", reason: "Draft changed"});
  expect(c.draft).toBeNull();
  expect(c.previewJoints).toBeNull();
  expect(c.status).toBeNull();
});

it("replaces pickup previews and ignores a late trajectory after Clear", () => {
  const {c, sent} = stagedBox(false, false);
  expect(c.previewPickup("a", 1)).toBe(true);
  const firstRequest = String(sent.at(-1)!.request_id);
  expect(sent.at(-1)).toMatchObject({action: "preview_pickup", object_id: "a", target_revision: 0});
  expect(c.activity).toBe("Planning");
  expect(c.previewPickup("a", 1)).toBe(true);
  const secondRequest = String(sent.at(-1)!.request_id);
  const advisory = {...preview(), advisory: true, target_revision: 0};
  c.apply({...advisory, task_id: firstRequest});
  expect(c.previewJoints).toBeNull();
  c.apply({...advisory, task_id: secondRequest});
  expect(c.previewJoints).toEqual({j: 0});
  c.applyCatalogClear(1, 1);
  c.apply({...advisory, task_id: secondRequest});
  expect(c.previewJoints).toBeNull();
});

it("recovers from missing bulk and shows rejection replies with a null task ID", () => {
  const {c, sent} = stagedBox();
  c.previewPlacement();
  c.previewAssetUnavailable({...preview(), advisory: true, task_id: String(sent.at(-1)!.request_id)});
  expect(c.status?.text).toBe("Placement preview trajectory unavailable");
  expect(c.execute()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  c.apply(decodeSpatial({type: "spatial_intent_result", request_id: requestId,
    status: "rejected", task_id: null, reason: "Arm is stopped"}));
  expect(c.intentResult?.status).toBe("rejected");
  expect(c.status?.text).toBe("Arm is stopped");
  expect(c.canPlaceAction("execute")).toBe(true);
});

it("reconciles an unanswered Execute across reconnect without dispatching it again", () => {
  const {c, state, sent} = stagedBox();
  expect(c.execute()).toBe(true);
  c.reset();
  c.applyInteraction({...state, targets: []});
  const query = sent.at(-1)!;
  expect(query).toMatchObject({type: "spatial_intent_request", action: "status",
    object_id: "a", target_revision: 4, epoch: "e"});
  expect(c.editable).toBe(false);
  c.apply({type: "spatial_task", task_id: "current", phase: "terminal", outcome: "failed", revision: 3});
  c.apply({type: "spatial_task", task_id: "current", phase: "planning", revision: 2});
  c.apply({type: "spatial_intent_result", request_id: String(query.request_id), status: "accepted", task_id: "current"});
  expect(c.task?.outcome).toBe("failed");
  expect(c.editable).toBe(true);
  expect(sent.filter(value => value.action === "execute")).toHaveLength(1);
});


it("retires the exact acquisition when Reset wins locally during release", () => {
  const {c, sent, release} = stagedBox(false);
  const acquisitionId = sent[0].acquisition_id;
  expect(c.canPlaceAction("reset")).toBe(true);
  expect(c.canPlaceAction("execute")).toBe(false);
  expect(c.resetPlacement()).toBe(true);
  expect(sent.at(-1)).toMatchObject({action: "cancel_acquire", acquisition_id: acquisitionId});
  release();
  expect(c.draft).toBeNull();
  expect(c.execute()).toBe(false);
});

it("clears only the edit while Execute is unresolved and completes the required receipt", () => {
  const {c, sent, time} = stagedBox();
  c.execute();
  const execute = sent.at(-1)!;
  c.apply(preview());
  expect(c.canPlaceAction("reset")).toBe(true);
  expect(c.resetPlacement()).toBe(true);
  expect(c.draft).toBeNull();
  expect(c.editable).toBe(false);
  for (let i = 1; i <= 5; i++) { time(i / 4); c.tick(.25, true); }
  expect(sent.at(-1)).toMatchObject({type: "motion_preview_receipt_request", status: "completed"});
  c.apply({type: "spatial_intent_result", request_id: String(execute.request_id), status: "accepted", task_id: "task"});
  c.apply({type: "spatial_task", task_id: "task", phase: "terminal", outcome: "completed"});
  expect(c.editable).toBe(true);
});

it("only queries the original Pickup attempt after reconnect", () => {
  const {c, sent, state} = stagedBox(false, false);
  expect(c.pickup("a", 7)).toBe(false);
  expect(c.pickup("a", 1)).toBe(true);
  const pickup = sent.at(-1)!;
  expect(pickup).toMatchObject({action: "pickup", object_id: "a", observation_revision: 1, target_revision: 0});
  c.reset();
  c.applyInteraction({...state, targets: []});
  expect(sent.at(-1)).toMatchObject({action: "status", attempt_id: pickup.attempt_id});
  expect(sent.filter(value => value.action === "pickup")).toHaveLength(1);
});

it("applies a catalogue clear before old deferred assets can restore boxes", () => {
  const {c} = stagedBox();
  const original = c.scene!;
  c.previewPlacement();
  c.applyCatalogClear(2, 5);
  expect(c.draft).toBeNull();
  c.apply(original);
  expect(c.objects).toEqual([]);
  c.apply({...original, scene_revision: 6});
  expect(c.objects).toHaveLength(1);
});


it("stages only the verified held attachment and preserves it across catalogue clear", () => {
  const {c, sent, state, release, time} = stagedBox(false, false);
  const attachment = {
    object_id: "a", observation_revision: 1, attachment_revision: 2, group_id: "manipulator",
    box_size: [1, 1, 1] as [number, number, number],
    tcp_from_object: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
  };
  c.apply({type: "spatial_held_object", revision: 1, held_object: {...attachment, state: "lifting"}});
  const pose = {position: [0, 1, 2] as [number, number, number], orientation: [0, 0, 0, 1] as [number, number, number, number]};
  c.updateHeldPose(pose, 0);
  expect(c.begin("a")).toBe(false);
  c.apply({type: "spatial_held_object", revision: 2, held_object: {...attachment, state: "held"}});
  c.apply({type: "spatial_held_object", revision: 1, held_object: null});
  c.updateHeldPose(pose, 0);
  c.applyCatalogClear(1, 2);
  expect(c.heldObject?.attachment_revision).toBe(2);
  expect(c.begin("a")).toBe(true);
  c.applyInteraction({...state, revision: 2, targets: [], authority: {
    client_id: "c", kind: "object_placement", acquisition_id: String(sent.at(-1)!.acquisition_id),
    lease_id: "lease", sequence: 0, expires_at: 1, object_id: "a", source_id: "spatial", held: true,
  }});
  c.end(true);
  release();
  time(1);
  expect(c.execute()).toBe(false);
  c.updateHeldPose(pose, 1);
  expect(c.execute()).toBe(true);
  expect(sent.at(-1)).toMatchObject({action: "execute", attachment_revision: 2, observation_revision: 1});
});

it("unlocks box dragging after cancellation and ignores late trajectory data", () => {
  const { c, sent } = stagedBox();
  expect(c.execute()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  c.apply({ type: "spatial_intent_result", request_id: requestId, status: "accepted", task_id: "task" });
  c.apply({ ...preview(), trajectory: undefined });
  expect(c.begin("a", true)).toBe(false);
  c.apply({ type: "spatial_task", task_id: "task", phase: "terminal", outcome: "cancelled", revision: 1 });
  c.apply(preview());
  expect(c.previewJoints).toBeNull();
  expect(c.begin("a", true)).toBe(true);
});
