import { expect, test } from "@playwright/test";
import { bootstrap, snapshot } from "./fixtures/Runtime";
import { activateRuntimeButton, frameMenu, setSelection, summonMenu } from "./fixtures/Input";
import { aimArm, frameArm } from "./fixtures/ArmInput";

test("the Realsense d435i matches the OpenYAM root marker and keeps depth visible when selected", async ({ page }) => {
  const runtime = await bootstrap(page, "controller", { manipulation: true, workbench: true });
  await runtime.localized();
  await runtime.enableManipulation();
  const aim = (name: string, offset = [0, 0, 0]) => page.evaluate(({ name, offset }) => {
    const w = window as any, app = w.xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const camera = app.client.workbenchCamera;
    const hit = name === "scan" ? camera.buttonTarget : camera.object.getObjectByName(name);
    const target = hit.localToWorld(hit.position.clone().fromArray(offset));
    const rotation = hit.getWorldQuaternion(hit.quaternion.clone());
    const normal = target.clone().set(0, 0, 1).applyQuaternion(rotation);
    w.questDevice.controllers.right.position.copy(target.clone().addScaledVector(normal, .35));
    w.questDevice.controllers.right.quaternion.copy(rotation);
  }, { name, offset });
  await page.evaluate(async () => {
    const w = window as any, app = w.xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const camera = app.client.workbenchCamera.object;
    const left = app.client.manipulation.renderer.baseMarker;
    const middle = camera.getWorldPosition(camera.position.clone()).lerp(left.getWorldPosition(left.position.clone()), .5);
    const viewer = middle.clone().add(middle.clone().set(0, .02, 1.1));
    w.questDevice.position.copy(viewer);
    w.questDevice.quaternion.set(0, 0, 0, 1);
    w.questDevice.controllers.left.position.set(-5, 2, 0);
    for (let i = 0; i < 4; i++) {
      await new Promise<void>(resolve => app.session.requestAnimationFrame(() => resolve()));
    }
  });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const marker = app.client.workbenchCamera.object;
    const panel = marker.getObjectByName("Workbench camera mini panel");
    const controls = app.client.manipulation.renderer.controlsView;
    const armOrb = controls.baseMarker.children.find((node: any) => node.userData.manipulationLink === "base-marker");
    const cameraOrb = marker.getObjectByName("Workbench camera indicator");
    const label = marker.getObjectByName("RobotMarkerLabel");
    return !!panel?.visible && panel.scale.x === controls.controls.scale.x &&
      panel.position.y === controls.controls.position.y &&
      cameraOrb.geometry.parameters.radius === armOrb.geometry.parameters.radius &&
      label.tagTitle.text === "Realsense d435i" && label.tagTitle.anchorY === "bottom" &&
      label.position.y < 0.05 && !label.tagStatus.visible && !label.tagMessage.visible &&
      panel.children.some((node: any) => node.text === "Realsense d435i");
  })).toBe(true);
  await expect.poll(async () => {
    await aim("Workbench camera marker hover target");
    return runtime.commands.some(c => c.type === "spatial_scan_request" && c.action === "depth" && c.enabled);
  }).toBe(true);
  const subscription = runtime.commands.find(c => c.action === "depth" && c.enabled).request_id;
  runtime.workbenchDepth(subscription, 1);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.session.workbenchDepth?.depth_points.length;
  })).toBe(1);
  const cameraSelected = () => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.workbenchCamera.isSelected();
  });
  const aimAway = () => page.evaluate(() => { (window as any).questDevice.controllers.right.position.set(-5, 2, 0); });
  const isDepthVisible = () => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.workbenchCamera.object.getObjectByName("Workbench camera scan depth").visible;
  });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.workbenchCamera.object.getObjectByName("Workbench camera indicator").scale.x;
  })).toBeGreaterThan(1.02);
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(cameraSelected).toBe(true);
  await aimAway();
  runtime.workbenchDepth(subscription, 2, .13);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const cloud = app.client.workbenchCamera.object.getObjectByName("Workbench camera scan depth");
    return cloud.visible ? cloud.geometry.getAttribute("position").getY(0) : 0;
  })).toBeCloseTo(.13, 3);
  expect(runtime.commands.filter(c => c.action === "depth" && c.enabled === false)).toHaveLength(0);
  await aim("Workbench camera marker hover target");
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(cameraSelected).toBe(false);
  await aimAway();
  await expect.poll(isDepthVisible).toBe(false);
  await expect.poll(() => runtime.commands.filter(c => c.action === "depth" && c.enabled === false).length).toBe(1);
  await aim("Workbench camera panel surface", [-.107, 0, 0]);
  await expect.poll(() => runtime.commands.filter(c => c.action === "depth" && c.enabled).length).toBe(2);
  await aim("scan");
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(() => runtime.commands.some(c => c.type === "spatial_scan_request" && c.action === "scan")).toBe(true);
  const scan = runtime.commands.find(c => c.action === "scan");
  runtime.send({ type: "spatial_scan_result", status: "completed", count: 2, request_id: scan.request_id });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.workbenchCamera.buttonTarget.parent.text;
  })).toBe("Detect Objects");
  await aim("Button: Clear");
  await setSelection(page, 1);
  await setSelection(page, 0);
  await expect.poll(() => runtime.commands.some(c => c.type === "spatial_scan_request" && c.action === "clear")).toBe(true);
  const clear = runtime.commands.find(c => c.action === "clear");
  runtime.send({ type: "spatial_scan_result", action: "clear", status: "completed", request_id: clear.request_id });
  const stops = runtime.commands.filter(c => c.action === "depth" && c.enabled === false).length;
  await aimAway();
  await expect.poll(() => runtime.commands.filter(c => c.action === "depth" && c.enabled === false).length).toBeGreaterThan(stops);
  await page.evaluate(() => {
    (window as any).questDevice.primaryInputMode = "hand";
    (window as any).questDevice.hands.left.position.set(-5, 2, 0);
  });
  await page.waitForFunction(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return Array.from(app.session.inputSources as XRInputSource[]).some(source => source.hand && source.handedness === "right");
  });
  const starts = runtime.commands.filter(c => c.action === "depth" && c.enabled).length;
  await page.evaluate(async () => {
    const w = window as any, app = w.xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const target = app.client.workbenchCamera.buttonTarget;
    await new Promise<void>(resolve => app.session.requestAnimationFrame((_time: number, frame: XRFrame) => {
      const source = Array.from(app.session.inputSources as XRInputSource[]).find(s => s.hand && s.handedness === "right")!;
      const tip = frame.getJointPose!(source.hand!.get("index-finger-tip")!, app.reference)!.transform.position;
      const normal = target.position.clone().set(0, 0, 1).applyQuaternion(target.getWorldQuaternion(target.quaternion.clone()));
      const goal = target.getWorldPosition(target.position.clone()).addScaledVector(normal, .01);
      const hand = w.questDevice.hands.right;
      hand.position.set(hand.position.x + goal.x - tip.x, hand.position.y + goal.y - tip.y, hand.position.z + goal.z - tip.z);
      resolve();
    }));
  });
  await expect.poll(() => runtime.commands.filter(c => c.action === "depth" && c.enabled).length).toBe(starts + 1);
  // Reposition the fixture's static sensor mount to the arm marker plane for
  // the screenshot. The panels continue using the normal production renderer.
  const hello = runtime.commands.filter(c => c.type === "hello_request").at(-1);
  runtime.send({ type: "pose", position: [2.4, -.56, .8], orientation: [0, 0, 0, 1],
    ts: hello.ts_client + 1,
  });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const camera = app.client.workbenchCamera.object;
    const arm = app.client.manipulation.renderer.baseMarker;
    return Math.abs(camera.position.z - arm.position.z);
  })).toBeLessThan(.01);
  await page.evaluate(async () => {
    const w = window as any, app = w.xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const camera = app.client.workbenchCamera.object;
    const arm = app.client.manipulation.renderer.baseMarker;
    const middle = camera.getWorldPosition(camera.position.clone()).lerp(arm.getWorldPosition(arm.position.clone()), .5);
    w.questDevice.hands.right.position.set(-5, 2, 0);
    w.questDevice.position.copy(middle.add(middle.clone().set(0, -.02, .41)));
    w.questDevice.quaternion.set(0, 0, 0, 1);
    for (let i = 0; i < 3; i++) {
      await new Promise<void>(resolve => app.session.requestAnimationFrame(() => resolve()));
    }
  });
  await page.screenshot({ path: "../../Review Data/webxr/playwright/workbench-camera.png" });

  await page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    app.client.notifications.show({ text: "Pickup failed. The diagnostics contain additional context about the checked " +
      "OpenYAM planner and the physical grasp candidates rejected at the workbench during evaluation.",
      tone: "warning", glyph: "warning", priority: 75, durationS: 10 });
  });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const text = app.client.notifications.object.children[1];
    const bounds = text.textRenderInfo?.blockBounds;
    return text.text.startsWith("Pickup failed.") && text.text.endsWith("…") &&
      bounds && bounds[3] - bounds[1] <= text.fontSize * 2.35;
  })).toBe(true);
  await page.screenshot({ path: "../../Review Data/webxr/playwright/workbench-warning.png" });
});

test("Agent mode keeps both mini panels and accepts an idle arm drag", async ({ page }) => {
  const runtime = await bootstrap(page, "hand", { manipulation: true, workbench: true });
  await runtime.localized();
  await runtime.enableManipulation();
  await summonMenu(page);
  await frameMenu(page, true);
  await activateRuntimeButton(page, "Robot selection button");
  await activateRuntimeButton(page, "Agent");
  await expect.poll(() => snapshot(page).then(state => state.operatingMode)).toBe("agent");
  await activateRuntimeButton(page, "Close");
  await frameArm(page);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    const arm = app.client.manipulation;
    const camera = app.client.workbenchCamera;
    return {
      arm: arm.renderer.controlsView.controls.visible,
      camera: camera.object.getObjectByName("Workbench camera mini panel").visible,
      scan: camera.canInteract(camera.buttonTarget),
      armAvailable: arm.interaction.snapshot().canManipulate,
    };
  })).toEqual({ arm: true, camera: true, scan: true, armAvailable: true });
  await aimArm(page, "handle");
  await setSelection(page, 1);
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((node: any) => node.client?.manipulation);
    return app.client.manipulation.interaction.dragging;
  })).toBe(true);
  await expect.poll(() => runtime.commands.some(command => command.type === "interaction_request" &&
    command.action === "acquire" && command.kind === "manipulation_planning")).toBe(true);
  await page.evaluate(() => { (window as any).questDevice.hands.right.position.y += .04; });
  await expect.poll(() => runtime.commands.some(command => command.type === "interaction_request" &&
    command.action === "update" && command.group_id === "arm")).toBe(true);
  await setSelection(page, 0);
  await expect.poll(() => runtime.commands.some(command => command.type === "interaction_request" &&
    command.action === "release" && command.group_id === "arm")).toBe(true);
  expect((await snapshot(page)).operatingMode).toBe("agent");
});
