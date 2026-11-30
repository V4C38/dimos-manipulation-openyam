import { expect, test, type Page } from "@playwright/test";
import { bootstrap } from "./fixtures/Runtime";
import { setSelection } from "./fixtures/Input";
import { readFileSync } from "node:fs";

async function aimSpatial(page: Page, selection: "observed" | "draft" | "preview" | "execute"): Promise<void> {
  await page.evaluate(selection => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    let target: any;
    app.client.spatial.object.traverse((o: any) => {
      if (selection === "execute" || selection === "preview"
        ? o.userData.spatialPlacementAction === selection && o.userData.rayTarget
        : o.userData.spatialObjectId === "observed-cup" &&
          (selection === "draft" ? o.userData.spatialDraft : o.userData.spatialObservation)) target = o;
    });
    if (!target || !target.visible) throw new Error("Spatial input target unavailable");
    const position = target.getWorldPosition(target.position.clone());
    const rotation = target.getWorldQuaternion(target.quaternion.clone());
    const normal = position.clone().set(0, 0, 1).applyQuaternion(rotation);
    w.questDevice.controllers.right.position.copy(position.clone().addScaledVector(normal, .4));
    w.questDevice.controllers.right.quaternion.copy(rotation);
    w.questDevice.controllers.left.position.set(-5, 2, 0);
    w.questDevice.position.copy(position.clone().add(normal.clone().multiplyScalar(.8)));
    w.questDevice.quaternion.copy(rotation);
  }, selection);
  await expect.poll(() => page.evaluate(selection => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const hit = app.interaction.hit(w.xb.core.input.rightController)?.object;
    return selection === "execute" || selection === "preview" ? hit?.userData.spatialPlacementAction === selection
      : hit?.userData.spatialObjectId === "observed-cup" &&
        (selection === "draft" ? hit.userData.spatialDraft === true : hit.userData.spatialObservation === true);
  }, selection)).toBe(true);
}

test("box drag carries its laser contact and explicit Execute presents both retained stages", async ({ page }) => {
  const fixture = JSON.parse(readFileSync(new URL("./fixtures/OpenYAM.json", import.meta.url), "utf8"));
  const names = Object.keys(fixture.joints);
  const retained = { plan_id: "retained-placement-leg", joint_names: names, duration: .4,
    trajectory: [{ time: 0, positions: names.map(name => fixture.joints[name]) },
      { time: .4, positions: names.map(name => fixture.joints[name] + .03) }] };
  const insertion = { ...retained, plan_id: "retained-placement-insertion",
    trajectory: [{ time: 0, positions: retained.trajectory[1].positions },
      { time: .4, positions: names.map(name => fixture.joints[name] + .06) }] };
  const stages = [
    { previewId: "placement-transit-preview", trajectory: retained },
    { previewId: "placement-insertion-preview", trajectory: insertion },
  ];
  let submitted: any = null;
  let taskRevision = 0;
  const executed: (typeof retained)[] = [];
  let clockOffset = 0;
  const serverNow = () => performance.now() / 1000 + clockOffset;
  const publishStage = (send: (value: object) => void, index: number) => {
    const stage = stages[index];
    executed.push(stage.trajectory);
    send({ type: "spatial_task", task_id: "placement-task", phase: "executing", revision: ++taskRevision });
    send({ type: "motion_preview", preview_id: stage.previewId, plan_id: stage.trajectory.plan_id,
      task_id: "placement-task", operation_id: stage.previewId, task_generation: 1,
      target_revision: submitted.target_revision,
      scene_revision: 1, attachment_revision: 1, model_signature: fixture.model.visual_signature,
      bulk_epoch: "fixture-epoch", duration_s: stage.trajectory.duration, deadline_ts: serverNow() + 5,
      trajectory: stage.trajectory });
  };
  const runtime = await bootstrap(page, "controller", { manipulation: true, onCommand(command, send) {
    if (command.type === "hello_request") clockOffset = command.ts_client - performance.now() / 1000;
    if (command.type === "spatial_intent_request" && command.action === "preview") {
      const advisory = { ...retained, plan_id: "advisory-placement" };
      send({ type: "spatial_intent_result", request_id: command.request_id, status: "accepted" });
      send({ type: "motion_preview", advisory: true, preview_id: "advisory-preview", plan_id: advisory.plan_id,
        task_id: command.request_id, task_generation: 0, target_revision: command.target_revision,
        scene_revision: 1, attachment_revision: 0, model_signature: fixture.model.visual_signature,
        bulk_epoch: "fixture-epoch", duration_s: 1, deadline_ts: serverNow() + 8,
        trajectory: advisory });
    }
    if (command.type === "spatial_intent_request" && command.action === "execute") {
      submitted = command;
      send({ type: "spatial_intent_result", request_id: command.request_id, status: "accepted", task_id: "placement-task" });
      send({ type: "spatial_scene", scene_revision: 2, shared_frame_id: "fixture-map",
        odom_reference_id: "fixture-odom", objects: [] });
      publishStage(send, 0);
    }
  } });
  await runtime.localized();
  await runtime.enableManipulation();
  runtime.send({ type: "spatial_scene", scene_revision: 1, shared_frame_id: "fixture-map", odom_reference_id: "fixture-odom",
    objects: [{ object_id: "observed-cup", observation_revision: 1, label: "cup", position: [2, 0, .9],
      orientation: [0, 0, 0, 1], size: [.07, .08, .12], timestamp: serverNow(), state: "observed" }] });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    return app.client.session.spatial.objects.length;
  })).toBe(1);
  await aimSpatial(page, "observed");
  const pickupVisible = () => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const spatial = app.client.spatial;
    const button = spatial.object.getObjectByName("Button: Pick Up");
    return !!button && spatial.canInteract(button);
  });
  await expect.poll(() => page.evaluate(() => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const spatial = app.client.spatial;
    const core = app.client.session.spatial;
    return {
      eligible: core.canPickup("observed-cup", 1),
      hover: app.interaction.hoverTargets().some((target: any) => target.userData.spatialObservation),
      menu: spatial.pickupMenu.visible,
    };
  })).toEqual({eligible: true, hover: true, menu: true});
  await expect.poll(pickupVisible).toBe(true);
  const grabbedPoint = await page.evaluate(() => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const { object, point } = app.interaction.hit(w.xb.core.input.rightController);
    return object.worldToLocal(point.clone()).toArray() as [number, number, number];
  });
  await setSelection(page, 1);
  await expect.poll(() => runtime.commands.filter(c => c.type === "interaction_request" && c.kind === "object_placement").length).toBe(1);
  await expect.poll(pickupVisible).toBe(false);
  await page.evaluate(() => {
    const controller = (window as any).questDevice.controllers.right;
    controller.position.x += .12;
    controller.quaternion.set(0, Math.sin(.2), 0, Math.cos(.2));
  });
  await expect.poll(() => {
    const update = runtime.commands.filter(c => c.type === "interaction_request" && c.action === "update" && c.orientation).at(-1);
    return update ? Math.hypot(...update.orientation.slice(0, 3)) : 0;
  }).toBeGreaterThan(.05);
  await expect.poll(() => page.evaluate(grabbedPoint => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const clone = app.client.spatial.grabbedTarget;
    const beam = app.interaction.beams.get(w.xb.core.input.rightController);
    return clone && beam?.mesh.visible
      ? beam.tip.distanceTo(clone.localToWorld(clone.position.clone().fromArray(grabbedPoint))) : Infinity;
  }, grabbedPoint)).toBeLessThan(.005);
  await setSelection(page, 0);
  await expect.poll(() => runtime.commands.filter(c => c.type === "interaction_request" && c.action === "release").length).toBeGreaterThan(0);
  expect(submitted).toBeNull();
  expect(executed).toHaveLength(0);
  const release = runtime.commands.filter(c => c.type === "interaction_request" && c.action === "release").at(-1);
  expect(Math.hypot(...release.orientation.slice(0, 3))).toBeGreaterThan(.05);
  await aimSpatial(page, "draft");
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const button = app.client.spatial.object.getObjectsByProperty("name", "Button: Preview")
      .find((node: any) => node.userData.spatialPlacementAction === "preview");
    return button?.parent.parent.visible && button.userData.interactionEnabled;
  })).toBe(true);
  await aimSpatial(page, "preview");
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    return app.client.session.spatial.status?.text;
  })).toBe("Placement preview complete");
  expect(submitted).toBeNull();
  expect(executed).toHaveLength(0);
  expect(runtime.commands.filter(c => c.type === "motion_preview_receipt_request")).toHaveLength(0);

  await aimSpatial(page, "draft");
  await aimSpatial(page, "execute");
  await setSelection(page, 1);
  await setSelection(page, 0);
  for (const [index, stage] of stages.entries()) {
    const selected = index === 0;
    await page.evaluate(value => {
      const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
      app.client.setRobotSelected(value);
    }, selected);
    if (index > 0) publishStage(runtime.send, index);
    await expect.poll(() => page.evaluate(() => {
      const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
      const { spatial } = app.client.session;
      return { sourceCount: spatial.objects.length, target: spatial.placingTarget?.object_id,
        rendered: !!app.client.spatial.renderer.draftCollider,
        ghost: app.client.spatial.object.getObjectByName("SpatialPreview")?.visible === true,
        manualGhost: app.client.manipulation.object.getObjectByName("Arm preview geometry")?.visible,
        selected: app.client.isRobotSelected() };
    })).toEqual({ sourceCount: 0, target: "observed-cup", rendered: true, ghost: true,
      manualGhost: false, selected });
    const endpoint = Object.fromEntries(names.map((name, joint) =>
      [name, stage.trajectory.trajectory.at(-1)!.positions[joint]]));
    await expect.poll(() => page.evaluate(() => {
      const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
      return app.client.session.spatial.previewJoints;
    })).toEqual(endpoint);
    if (selected) {
      await page.screenshot({ path: "../../Review Data/webxr/playwright/spatial-placement-execution.png" });
    }
    runtime.send({ type: "spatial_task", task_id: "placement-task", phase: "executing",
      arrived_operation_id: stage.previewId, revision: ++taskRevision });
    await expect.poll(() => page.evaluate(() => {
      const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
      return app.client.spatial.object.getObjectByName("SpatialPreview")?.visible === true;
    })).toBe(false);
  }
  runtime.send({ type: "spatial_task", task_id: "placement-task", phase: "terminal",
    outcome: "completed", revision: ++taskRevision });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const armNote = app.client.manipulation.object.getObjectByName("End effector status");
    return { outcome: app.client.session.spatial.task?.outcome,
      notification: app.client.notifications.center.snapshot().notification?.text,
      glyph: app.client.notifications.center.snapshot().notification?.glyph,
      armCheck: armNote?.visible && armNote.getObjectByName("Animated success glyph")?.visible,
      viewerCheck: app.client.notifications.object.getObjectByName("Animated success glyph")?.visible,
      rendered: !!app.client.spatial.renderer.draftCollider };
  })).toEqual({ outcome: "completed", notification: "Placement: completed", glyph: "check",
    armCheck: true, viewerCheck: true, rendered: false });
  expect(submitted.object_id).toBe("observed-cup");
  expect(executed).toEqual([retained, insertion]);
  expect(runtime.commands.filter(c => c.type === "spatial_intent_request" && c.action === "execute")).toHaveLength(1);
  expect(runtime.commands.filter(c => c.type === "motion_preview_receipt_request")).toHaveLength(0);
  // The same staged release cannot create an independent attempt after completion.
  await setSelection(page, 1);
  await setSelection(page, 0);
  expect(runtime.commands.filter(c => c.type === "spatial_intent_request" && c.action === "execute")).toHaveLength(1);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const armNote = app.client.manipulation.object.getObjectByName("End effector status");
    return [armNote, app.client.notifications.object].every(note =>
      note?.getObjectByName("Success ring")?.geometry.drawRange.count > 0);
  })).toBe(true);
  await page.screenshot({ path: "../../Review Data/webxr/playwright/spatial-placement.png" });
  runtime.close();
});
