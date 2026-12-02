import { describe, expect, it } from "vitest";
import { SpatialController } from "../src/spatial/SpatialController";
import { decodeSpatial, validateSpatialObject, type MotionPreview } from "../src/spatial/SpatialProtocol";
const preview = (): MotionPreview => ({ type: "motion_preview", preview_id: "p", plan_id: "exact", task_id: "task", operation_id: "op", task_generation: 3, target_revision: 4, scene_revision: 5, attachment_revision: 6, model_signature: "sig", bulk_epoch: "epoch", duration_s: 2, deadline_ts: 5, trajectory_ref: {epoch:"epoch",id:"t",revision:1}, trajectory: {joint_names:["j"],duration:2,trajectory:[{time:0,positions:[0]},{time:2,positions:[2]}]} });
const advisoryPreview = (taskId: string, targetRevision = 4): MotionPreview => {
  const {operation_id: _, ...plan} = preview();
  return {...plan, advisory: true, task_id: taskId, target_revision: targetRevision, duration_s: 1};
};
describe("spatial protocol and presentation", () => {
  it("sends a focused scan only when a label is supplied", () => {
    const sent: string[] = [];
    const controller = new SpatialController({
      send: text => sent.push(text), now: () => 0, clientId: () => "client",
    });

    controller.scanObjects("apple");
    const focused = JSON.parse(sent[0]);
    expect(focused).toMatchObject({ type: "spatial_scan_request", action: "scan", label: "apple" });
    controller.apply({
      type: "spatial_scan_result", request_id: focused.request_id, action: "scan", status: "completed", count: 1,
    });

    controller.scanObjects();
    const publicScan = JSON.parse(sent[1]);
    expect(publicScan).toMatchObject({ type: "spatial_scan_request", action: "scan" });
    expect(publicScan).not.toHaveProperty("label");
  });

  it("rejects nonfinite geometry and oversized catalogs", () => {
    expect(() => validateSpatialObject({object_id:"a", observation_revision:1,label:"a",position:[NaN,0,0],orientation:[0,0,0,1],size:[1,1,1],timestamp:0,state:"observed"})).toThrow();
    expect(() => decodeSpatial({type:"spatial_scene",scene_revision:1,shared_frame_id:"s",odom_reference_id:"o",objects_ref:{epoch:"e",id:"i",revision:1},objects:Array(257).fill({})})).toThrow();
  });
  it("leads the physical trajectory, holds the endpoint, and hides on exact arrival", () => {
    let now = 0;
    const sent: string[] = [];
    const c = new SpatialController({send: t => sent.push(t), now: () => now, clientId: () => "client"});
    c.apply(preview());
    expect(c.ownsArmPreview).toBe(true);
    for (let i = 0; i < 4; i++) { now += .2; c.tick(.2, true, true); }
    expect(c.previewJoints).toEqual({j: 1});
    for (let i = 0; i < 4; i++) { now += .2; c.tick(.2, true, true); }
    expect(now).toBeLessThan(2);
    expect(c.previewJoints).toEqual({j: 2});
    now += .2; c.tick(.2, true, true);
    expect(c.previewJoints).toEqual({j: 2});
    c.apply({type: "spatial_task", task_id: "task", phase: "executing", revision: 1,
      arrived_operation_id: "another-operation"});
    expect(c.previewJoints).toEqual({j: 2});
    c.apply({type: "spatial_task", task_id: "task", phase: "executing", revision: 2,
      arrived_operation_id: "op"});
    expect(c.previewJoints).toBeNull();
    expect(c.ownsArmPreview).toBe(false);
    expect(sent).toEqual([]);
  });

  it("hides on early physical arrival and ignores trajectories delivered after arrival", () => {
    let now = 0;
    const c = new SpatialController({send: () => {}, now: () => now, clientId: () => "client"});
    c.apply(preview());
    now = .2;
    c.tick(.2, true, true);
    expect(c.previewJoints?.j).toBeCloseTo(.25);
    c.apply({type: "spatial_task", task_id: "task", phase: "executing", revision: 1,
      arrived_operation_id: "op"});
    expect(c.previewJoints).toBeNull();
    c.apply({...preview(), operation_id: "late", trajectory: undefined});
    c.apply({type: "spatial_task", task_id: "task", phase: "executing", revision: 2,
      arrived_operation_id: "late"});
    c.apply({...preview(), operation_id: "late"});
    expect(c.previewJoints).toBeNull();
  });

  it("does not advance an executed preview on inactive or unrendered frames", () => {
    let now = 0;
    const c = new SpatialController({send: () => {}, now: () => now, clientId: () => "client"});
    c.apply(preview());
    for (let i = 0; i < 5; i++) {
      now += .25;
      c.tick(.25, false, true);
      c.tick(.25, true, false);
    }
    expect(c.previewJoints).toEqual({j: 0});
    c.suspend();
    expect(c.previewJoints).toBeNull();
  });

  it("does not replay previews after reconnect reset", () => {const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>0,clientId:()=>"c"});c.apply(preview());c.reset();c.tick(1,true);expect(sent).toEqual([]);});
  it("waits for normal release acknowledgement before Place and never stages cancellation", () => {
    const sent:string[]=[];const c=new SpatialController({send:t=>sent.push(t),now:()=>0,clientId:()=>"client"});
    c.apply({type:"spatial_scene",scene_revision:1,shared_frame_id:"s",odom_reference_id:"o",objects_ref:{epoch:"e",id:"obj",revision:1},objects:[{object_id:"a",observation_revision:1,label:"box",position:[0,0,0],orientation:[0,0,0,1],size:[1,1,1],timestamp:0,state:"observed"}]});
    const state:any={type:"interaction_state", spatial_authority: null,epoch:"e",revision:1,mode:"agent",authority:null,targets:[],following_tail:null,motion_busy:false,preview:null,active_goal:null};
    c.applyInteraction(state);expect(c.begin("a")).toBe(true);
    const acquisition=JSON.parse(sent[0]).acquisition_id;
    c.applyInteraction({...state,revision:2,spatial_authority:{client_id:"client",acquisition_id:acquisition,lease_id:"l",sequence:0,kind:"object_placement"}});
    c.aim({position:[1,2,3],orientation:[0,0,1,0]});c.end(true);expect(c.place()).toBe(false);
    c.applyInteraction({...state,revision:3,targets:[{domain:"object",object_id:"a",revision:2,phase:"staged",position:[1,2,3],orientation:[0,0,1,0]}]});
    c.end(true);c.end(false);expect(c.draft?.object_id).toBe("a");
    expect(c.place()).toBe(true);expect(JSON.parse(sent.at(-1)!)).toMatchObject({type:"spatial_intent_request",object_id:"a",target_revision:2});expect(c.place()).toBe(false);
  });

  it("completes advisory Preview after rendering its endpoint", () => {
    const {c, sent, time} = stagedBox();
    expect(c.previewPlacement()).toBe(true);
    c.apply(advisoryPreview(String(sent.at(-1)!.request_id)));
    for (let i = 1; i <= 4; i++) { time(i * .25); c.tick(.25, true, true); }
    expect(c.previewJoints).toEqual({j: 2});
    expect(c.status?.terminal).toBe(false);
    time(1.1);
    c.tick(.1, true, false);
    expect(c.status?.terminal).toBe(false);
    time(1.2);
    c.tick(.1, true, true);
    expect(c.status?.text).toBe("Placement preview complete");
    expect(c.previewJoints).toBeNull();
  });

  it("requires native operation identity only for executed preview messages", () => {
    expect(decodeSpatial({...preview(), duration_s: 8})).toMatchObject({operation_id: "op"});
    expect(() => decodeSpatial({...preview(), operation_id: undefined})).toThrow();
    expect(decodeSpatial({...advisoryPreview("request")})).toMatchObject({advisory: true});
    expect(decodeSpatial({type: "spatial_task", task_id: "task", phase: "executing",
      arrived_operation_id: null})).toMatchObject({arrived_operation_id: null});
  });

  it("validates the identity of a verified resting observation", () => {
    const task = {type: "spatial_task", task_id: "task", phase: "terminal",
      resting_observation: {object_id: "box", observation_revision: 7}};
    expect(decodeSpatial(task)).toMatchObject({resting_observation: task.resting_observation});
    expect(() => decodeSpatial({...task, resting_observation: {object_id: "box", observation_revision: -1}})).toThrow();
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
  const state = {type: "interaction_state", spatial_authority: null, epoch: "e", revision: 1, mode: "manual",
    authority: null, targets: [], following_tail: null, motion_busy: false, preview: null, active_goal: null} as const;
  c.apply(scene as Parameters<typeof c.apply>[0]);
  c.applyInteraction({...state, targets: []});
  if (grab) {
    expect(c.begin("a")).toBe(true);
    c.applyInteraction({...state, revision: 2, targets: [], spatial_authority: {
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
  const advisory = advisoryPreview(requestId);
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
  expect(c.activity).toBe("Planning");
  c.apply({ type: "spatial_task", task_id: "task", phase: "executing", revision: 2 });
  c.apply(preview());
  expect(c.previewJoints).toEqual({ j: 0 });
  expect(c.activity).toBe("Executing");
  c.apply({ type: "spatial_task", task_id: "task", phase: "executing", revision: 3,
    arrived_operation_id: "op" });
  expect(c.previewJoints).toBeNull();
});

it("lets Reset supersede advisory Preview and ignores both late replies", () => {
  const {c, sent} = stagedBox();
  c.previewPlacement();
  const requestId = String(sent.at(-1)!.request_id);
  expect(c.resetPlacement()).toBe(true);
  c.apply(advisoryPreview(requestId));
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
  const advisory = advisoryPreview(firstRequest, 0);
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
  c.previewAssetUnavailable(advisoryPreview(String(sent.at(-1)!.request_id)));
  expect(c.status?.text).toBe("Placement preview trajectory unavailable");
  expect(c.execute()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  c.apply(decodeSpatial({type: "spatial_intent_result", request_id: requestId,
    status: "rejected", task_id: null, reason: "Arm is stopped"}));
  expect(c.intentResult?.status).toBe("rejected");
  expect(c.status?.text).toBe("Arm is stopped");
  expect(c.canPlaceAction("execute")).toBe(true);
});

it("submits a released Place for authoritative admission despite cached arm activity", () => {
  const {c, sent, state} = stagedBox();
  c.applyInteraction({...state, revision: 4, motion_busy: true});
  expect(c.execute()).toBe(true);
  const request = sent.at(-1)!;
  expect(request).toMatchObject({action: "execute", target_revision: 4});
  c.apply({type: "spatial_intent_result", request_id: String(request.request_id),
    status: "busy", reason: "Arm is resetting"});
  expect(c.status?.text).toBe("Arm is resetting");
  expect(c.draft?.target_revision).toBe(4);
  expect(c.execute()).toBe(true);
});

it("replaces stale advisory state and submits Preview despite cached arm activity", () => {
  const {c, sent, state} = stagedBox();
  expect(c.previewPlacement()).toBe(true);
  const first = String(sent.at(-1)!.request_id);
  c.apply(advisoryPreview(first));
  c.applyInteraction({...state, revision: 4, motion_busy: true});
  expect(c.previewPlacement()).toBe(true);
  expect(sent.at(-1)).toMatchObject({action: "preview", target_revision: 4});
  expect(c.previewJoints).toBeNull();
});

it("reconciles an unanswered Execute across reconnect without dispatching it again", () => {
  const {c, state, sent} = stagedBox();
  expect(c.execute()).toBe(true);
  c.reset();
  c.applyInteraction({...state, targets: []});
  const query = sent.at(-1)!;
  expect(query).toMatchObject({type: "spatial_intent_request", action: "status",
    object_id: "a", target_revision: 4, epoch: "e"});
  expect(c.editable).toBe(true);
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

it("retires an unacknowledged release and allows the object to be grabbed again", () => {
  const {c, sent, state, time} = stagedBox(false);
  const acquisitionId = sent[0].acquisition_id;
  time(3.1);
  c.tick(.1, true);
  expect(sent.at(-1)).toMatchObject({action: "cancel_acquire", acquisition_id: acquisitionId});
  expect(c.draft).toBeNull();
  expect(c.status?.text).toMatch(/release was not confirmed/);
  c.applyInteraction({...state, revision: 3});
  expect(c.begin("a")).toBe(true);
  expect(sent.at(-1)?.acquisition_id).not.toBe(acquisitionId);
});

it("clears only the edit while Execute is unresolved and continues the motion ghost", () => {
  const {c, sent, time} = stagedBox();
  c.execute();
  const execute = sent.at(-1)!;
  c.apply(preview());
  expect(c.canPlaceAction("reset")).toBe(true);
  expect(c.resetPlacement()).toBe(true);
  expect(c.draft).toBeNull();
  expect(c.editable).toBe(true);
  for (let i = 1; i <= 5; i++) { time(i / 4); c.tick(.25, true); }
  expect(c.previewJoints?.j).toBeCloseTo(1.5625);
  expect(sent.at(-1)).toMatchObject({type: "interaction_request", action: "cancel_acquire"});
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


it.each(["held", "uncertain"] as const)("stages a matching %s attachment after catalogue clear", (heldState) => {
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
  c.apply({type: "spatial_held_object", revision: 2, held_object: {...attachment, state: heldState}});
  c.apply({type: "spatial_held_object", revision: 1, held_object: null});
  c.updateHeldPose(pose, 0);
  c.applyCatalogClear(1, 2);
  expect(c.heldObject?.attachment_revision).toBe(2);
  expect(c.begin("a")).toBe(true);
  c.applyInteraction({...state, revision: 2, targets: [], spatial_authority: {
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

it("allows box dragging through a pending task and ignores its late trajectory after cancellation", () => {
  const { c, sent } = stagedBox();
  expect(c.execute()).toBe(true);
  const requestId = String(sent.at(-1)!.request_id);
  c.apply({ type: "spatial_intent_result", request_id: requestId, status: "accepted", task_id: "task" });
  c.apply({ ...preview(), trajectory: undefined });
  expect(c.begin("a", true)).toBe(true);
  const nextDraft = c.draft;
  c.apply({ type: "spatial_task", task_id: "task", phase: "terminal", outcome: "cancelled", revision: 1 });
  c.apply(preview());
  expect(c.previewJoints).toBeNull();
  expect(c.draft).toBe(nextDraft);
});

it("keeps the submitted target through catalog and arm changes without retiring a new draft", () => {
  const {c, state, sent} = stagedBox();
  const scene = c.scene!;
  const second = {...c.objects[0], object_id: "b"};
  expect(c.execute()).toBe(true);
  const request = sent.at(-1)!;
  const placing = c.placingTarget;
  expect(placing).toMatchObject({object_id: "a", position: [1, 2, 3], size: [1, 1, 1]});
  c.apply({...scene, scene_revision: 2, objects: [second]});
  c.applyInteraction({...state, revision: 5, motion_busy: true, targets: [], authority: {
    client_id: "other", kind: "manipulation_following", group_id: "arm",
    acquisition_id: "arm", lease_id: "arm", sequence: 0, expires_at: 2, source_id: "hand", held: true,
  }});
  expect(c.placingTarget).toBe(placing);
  expect(c.begin("b")).toBe(true);
  const edit = c.draft;
  c.apply({type: "spatial_intent_result", request_id: String(request.request_id), status: "accepted", task_id: "task"});
  c.apply({type: "spatial_task", task_id: "task", phase: "executing", revision: 1});
  expect(c.placingTarget).toBe(placing);
  c.apply({type: "spatial_task", task_id: "task", phase: "terminal", outcome: "completed", revision: 2});
  expect(c.placingTarget).toBeNull();
  expect(c.draft).toBe(edit);
});

it("stages a spatial lease while motion is busy and sends Place for admission", () => {
  const {c, state, sent} = stagedBox(false, false);
  const running = {...state, revision: 2, motion_busy: true, targets: []};
  c.applyInteraction(running);
  expect(c.begin("a")).toBe(true);
  c.applyInteraction({...running, revision: 3, spatial_authority: {
    client_id: "c", kind: "object_placement", acquisition_id: String(sent.at(-1)!.acquisition_id),
    lease_id: "spatial", sequence: 0, expires_at: 1, object_id: "a", source_id: "spatial", held: true,
  }});
  c.aim({position: [1, 2, 3], orientation: [0, 0, 0, 1]});
  c.end(true);
  expect(sent.at(-1)).toMatchObject({action: "release", lease_id: "spatial"});
  c.applyInteraction({...running, revision: 4, targets: [{domain: "object", object_id: "a",
    revision: 2, phase: "staged", position: [1, 2, 3], orientation: [0, 0, 0, 1], sample_ts: 0, sequence: 2}]});
  expect(c.draft?.target_revision).toBe(2);
  expect(c.execute()).toBe(true);
  expect(sent.at(-1)).toMatchObject({action: "execute", target_revision: 2});
});
