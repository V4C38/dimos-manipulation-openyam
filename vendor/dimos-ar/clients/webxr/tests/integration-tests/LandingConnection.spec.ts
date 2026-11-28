import { expect, test, type WebSocketRoute } from "@playwright/test";
import { bootstrap, snapshot } from "./fixtures/Runtime";

test("the compact landing switch opts in to connecting and remembers the choice", async ({ page }, testInfo) => {
  await page.setViewportSize({ width: 390, height: 844 });
  const sockets: WebSocketRoute[] = [];
  await page.routeWebSocket("**/ar", socket => { sockets.push(socket); });
  await page.goto("/?connection=local");
  const toggle = page.getByRole("switch", { name: "Auto-connect" });
  const connect = page.getByRole("button", { name: "Connect", exact: true });
  await expect(toggle).toBeEnabled();
  await expect(toggle).toHaveAttribute("aria-checked", "false");
  const [connectBounds, toggleBounds] = await Promise.all([connect.boundingBox(), toggle.boundingBox()]);
  expect(toggleBounds!.x).toBeGreaterThanOrEqual(connectBounds!.x + connectBounds!.width);
  expect(toggleBounds!.y).toBe(connectBounds!.y);
  expect(toggleBounds!.width).toBeLessThan(connectBounds!.width);
  await page.screenshot({ path: testInfo.outputPath("auto-connect-landing.png") });
  await page.waitForTimeout(350);
  expect(sockets).toHaveLength(0);

  await connect.click();
  await expect.poll(() => sockets.length).toBe(1);
  await sockets[0].close();
  await expect(page.locator("[data-info=status]")).toHaveText("Connection failed");
  await page.waitForTimeout(350);
  expect(sockets).toHaveLength(1);

  await toggle.focus();
  await toggle.press("Space");
  await expect(toggle).toHaveAttribute("aria-checked", "true");
  await expect.poll(() => sockets.length).toBe(2);
  await page.reload();
  await expect(toggle).toHaveAttribute("aria-checked", "true");
  await expect.poll(() => sockets.length).toBe(3);
  await toggle.click();
  await expect(toggle).toHaveAttribute("aria-checked", "false");
  await expect(connect).toBeEnabled();
  await page.waitForTimeout(350);
  expect(sockets).toHaveLength(3);
});

test("Off preserves the landing handshake on first AR entry and requires a new click after exit", async ({ page }) => {
  const runtime = await bootstrap(page);
  const helloCount = () => runtime.commands.filter(command => command.type === "hello_request").length;
  expect(helloCount()).toBe(1);
  await page.evaluate(async () => {
    const w = window as unknown as { xb: { core: { renderer: { xr: { getSession(): XRSession } } } } };
    await w.xb.core.renderer.xr.getSession().end();
  });
  await expect(page.getByRole("button", { name: "Connect", exact: true })).toBeVisible();
  await page.getByRole("button", { name: "Grant Permissions" }).click();
  await page.getByRole("button", { name: "Enter AR" }).click();
  await expect.poll(() => snapshot(page).then(state => state?.wizardStep)).toBe("connect");
  await page.waitForTimeout(350);
  expect(helloCount()).toBe(1);
});
