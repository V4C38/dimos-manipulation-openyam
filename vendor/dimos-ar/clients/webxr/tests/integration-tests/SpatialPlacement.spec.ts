import { expect, test, type Page } from "@playwright/test";
import { bootstrap } from "./fixtures/Runtime";
import { setSelection } from "./fixtures/Input";
import { readFileSync } from "node:fs";

async function aimSpatial(page: Page, place = false): Promise<void> {
  await page.evaluate(place => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    let target: any;
    app.client.spatial.object.traverse((o: any) => {
      if (place ? o.userData.spatialPlace : o.userData.spatialObjectId === "observed-cup" && o.parent !== app.client.spatial.object) target = o;
    });
    if (!target || !target.visible) throw new Error("Spatial input target unavailable");
    const position = target.getWorldPosition(target.position.clone());
    const rotation = target.getWorldQuaternion(target.quaternion.clone());
    const normal = position.clone().set(0, 0, 1).applyQuaternion(rotation);
    w.questDevice.hands.right.position.copy(position.clone().addScaledVector(normal, .4));
    w.questDevice.hands.right.quaternion.copy(rotation);
    w.questDevice.hands.left.position.set(-5, 2, 0);
    w.questDevice.position.copy(position.clone().add(normal.clone().multiplyScalar(.8)));
    w.questDevice.quaternion.copy(rotation);
  }, place);
  await expect.poll(() => page.evaluate(place => {
    const w = window as any;
    const app = w.xb.core.scene.children.find((o: any) => o.client?.manipulation);
    const hit = app.interaction.hit(w.xb.core.input.rightController)?.object;
    return place ? hit?.userData.spatialPlace === true : hit?.userData.spatialObjectId === "observed-cup";
  }, place)).toBe(true);
}

test("observed box stages full pose, explicit Place previews retained plan before task completion", async ({ page }) => {
  const fixture = JSON.parse(readFileSync(new URL("./fixtures/OpenYAM.json", import.meta.url), "utf8"));
  const names = Object.keys(fixture.joints);
  const retained = { plan_id: "retained-placement-leg", joint_names: names, duration: .4,
    trajectory: [{ time: 0, positions: names.map(name => fixture.joints[name]) },
      { time: .4, positions: names.map(name => fixture.joints[name] + .03) }] };
  let submitted: any = null, executed: any = null, outcome = "", previewStarted = 0;
  const runtime = await bootstrap(page, "hand", { manipulation: true, onCommand(command, send) {
    if (command.type === "spatial_intent_request") {
      submitted = command; previewStarted = performance.now();
      send({ type: "spatial_intent_result", request_id: command.request_id, status: "accepted", task_id: "placement-task" });
      send({ type: "spatial_task", task_id: "placement-task", phase: "preview" });
      send({ type: "motion_preview", preview_id: "placement-preview", plan_id: retained.plan_id,
        task_id: "placement-task", task_generation: 1, target_revision: command.target_revision,
        scene_revision: 1, attachment_revision: 1, model_signature: fixture.model.visual_signature,
        bulk_epoch: "fixture-epoch", duration_s: 1, deadline_ts: Date.now() / 1000 + 5,
        trajectory: retained });
    }
    if (command.type === "motion_preview_receipt_request") {
      expect(command.status).toBe("completed");
      expect(performance.now() - previewStarted).toBeGreaterThanOrEqual(900);
      expect(command.plan_id).toBe(retained.plan_id);
      expect(command.target_revision).toBe(submitted.target_revision);
      executed = retained; outcome = "completed";
      send({ type: "spatial_task", task_id: "placement-task", phase: "terminal", outcome });
    }
  } });
  await runtime.localized();
  await runtime.enableManipulation();
  runtime.send({ type: "spatial_scene", scene_revision: 1, shared_frame_id: "fixture-map", odom_reference_id: "fixture-odom",
    objects: [{ object_id: "observed-cup", observation_revision: 1, label: "cup", position: [2, 0, .9],
      orientation: [0, 0, 0, 1], size: [.07, .08, .12], timestamp: Date.now() / 1000, state: "observed" }] });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    return app.client.session.spatial.objects.length;
  })).toBe(1);
  await aimSpatial(page);
  await setSelection(page, 1);
  await expect.poll(() => runtime.commands.filter(c => c.type === "interaction_request" && c.kind === "object_placement").length).toBe(1);
  await page.evaluate(() => {
    const hand = (window as any).questDevice.hands.right;
    hand.position.x += .12;
    hand.quaternion.set(0, Math.sin(.2), 0, Math.cos(.2));
  });
  await expect.poll(() => {
    const update = runtime.commands.filter(c => c.type === "interaction_request" && c.action === "update" && c.orientation).at(-1);
    return update ? Math.hypot(...update.orientation.slice(0, 3)) : 0;
  }).toBeGreaterThan(.05);
  await setSelection(page, 0);
  await expect.poll(() => runtime.commands.filter(c => c.type === "interaction_request" && c.action === "release").length).toBeGreaterThan(0);
  expect(submitted).toBeNull();
  expect(executed).toBeNull();
  const release = runtime.commands.filter(c => c.type === "interaction_request" && c.action === "release").at(-1);
  expect(Math.hypot(...release.orientation.slice(0, 3))).toBeGreaterThan(.05);
  await aimSpatial(page, true);
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(() => outcome).toBe("completed");
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((o: any) => o.client?.manipulation);
    return { outcome: app.client.session.spatial.task?.outcome,
      notification: app.client.notifications.center.snapshot().notification?.text,
      glyph: app.client.notifications.center.snapshot().notification?.glyph };
  })).toEqual({ outcome: "completed", notification: "Placement: completed", glyph: "check" });
  expect(submitted.object_id).toBe("observed-cup");
  expect(executed).toEqual(retained);
  expect(runtime.commands.filter(c => c.type === "spatial_intent_request")).toHaveLength(1);
  expect(runtime.commands.filter(c => c.type === "motion_preview_receipt_request")).toHaveLength(1);
  // The same staged release cannot create an independent attempt after completion.
  await setSelection(page, 1);
  await setSelection(page, 0);
  expect(runtime.commands.filter(c => c.type === "spatial_intent_request")).toHaveLength(1);
  await page.screenshot({ path: "../../Review Data/webxr/playwright/spatial-placement.png" });
  runtime.close();
});
