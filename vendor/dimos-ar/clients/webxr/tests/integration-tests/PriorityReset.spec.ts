import { expect, test } from "@playwright/test";
import { bootstrap } from "./fixtures/Runtime";
import { activateRuntimeButton } from "./fixtures/Input";

test("menu Reset preempts an executing arm after localization is lost", async ({ page }, testInfo) => {
  const operation = { id: "robot-reset", group_id: "arm", stage: "blocked",
    reason: "Reset waiting for explicit Resume" };
  let pending = false;
  const runtime = await bootstrap(page, "controller", {
    manipulation: true,
    armState: state => ({
      ...state, priority_reset: true,
      ...(pending ? { execution: "idle", stopped: true, reset_operation: operation }
        : { execution: "executing", execution_phase: "motion", operation_id: "previous-motion" }),
    }),
    onCommand(command, send) {
      if (command.type !== "manipulation_request" || command.action !== "reset_joints") return;
      pending = true;
      send({ type: "manipulation_result", action: command.action, request_id: command.request_id,
        group_id: "arm", status: "accepted", operation_id: operation.id,
        reset_operation: { ...operation, stage: "interrupt", reason: null } });
      return true;
    },
  });
  await runtime.localized();
  await runtime.enableManipulation();
  const arm = () => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((item: any) => item.client?.manipulation);
    return app.client.manipulation.interaction.snapshot();
  });
  await expect.poll(arm).toMatchObject({ canReset: true, activity: "Executing" });
  await page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((item: any) => item.client?.manipulation);
    app.client.realign();
  });
  await expect.poll(() => page.evaluate(() => {
    const app = (window as any).xb.core.scene.children.find((item: any) => item.client?.manipulation);
    return app.client.ui.snapshot().hasTrackingOrigin;
  })).toBe(false);
  await activateRuntimeButton(page, "Reset arm");
  await expect.poll(arm).toMatchObject({ activity: "Stopped", resetBlocker: operation.reason });
  expect(runtime.commands.filter(command => command.action === "reset_joints")).toHaveLength(1);
  expect(runtime.commands.some(command => command.action === "resume" ||
    command.type === "resume_operation_request")).toBe(false);
  await page.screenshot({ path: testInfo.outputPath("reset-blocked.png") });
  runtime.close();
});
