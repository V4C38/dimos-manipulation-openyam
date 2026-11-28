// @vitest-environment jsdom
import { afterEach, describe, expect, it, vi } from "vitest";
import type { ARModuleSession, ARModuleSessionState } from "@dimos-ar-client/websocket/ARModuleSession";
import { AUTO_CONNECT_PREFERENCE, LandingConnection } from "../src/presentation/LandingConnection";

function fixture(storage: () => Storage = () => localStorage) {
  let phase: ARModuleSessionState["connection"] = "disconnected";
  let visible = true;
  let listener: ((view: ARModuleSessionState) => void) | null = null;
  const view = () => ({ connection: phase }) as ARModuleSessionState;
  const setPhase = (value: typeof phase) => { phase = value; listener?.(view()); };
  const session: Pick<ARModuleSession, "view" | "subscribeView" | "start" | "stop"> = {
    view,
    start: vi.fn(() => setPhase("connecting")),
    stop: vi.fn(() => setPhase("disconnected")),
    subscribeView: callback => { listener = callback; return () => { listener = null; }; },
  };
  const button = document.createElement("button");
  const toggle = document.createElement("button");
  const connection = new LandingConnection(session, button, toggle, () => visible, storage);
  return { session, button, toggle, connection, setPhase, setVisible: (value: boolean) => { visible = value; } };
}

afterEach(() => localStorage.clear());

describe("landing controls while outside AR", () => {
  it("starts Off and opens one manual connection without a retry after failure", async () => {
    const f = fixture();
    f.connection.poll();
    expect(f.toggle.getAttribute("aria-checked")).toBe("false");
    expect(f.session.start).not.toHaveBeenCalled();
    f.button.click();
    f.setPhase("ready");
    expect(f.button.textContent).toBe("Disconnect");
    f.setPhase("failed");
    await Promise.resolve();
    f.connection.poll();
    expect(f.session.stop).toHaveBeenCalledOnce();
    expect(f.session.start).toHaveBeenCalledOnce();
    expect(f.button.textContent).toBe("Connect");
  });

  it("persists opt-in and starts a visible page at most once while awaiting a handshake", () => {
    const f = fixture();
    f.setVisible(false);
    f.toggle.click();
    expect(localStorage.getItem(AUTO_CONNECT_PREFERENCE)).toBe("true");
    expect(f.session.start).not.toHaveBeenCalled();
    f.connection.dispose();
    const restored = fixture();
    restored.connection.poll();
    restored.setPhase("awaiting_hello");
    restored.connection.poll();
    expect(restored.session.start).toHaveBeenCalledOnce();
    expect(restored.toggle.getAttribute("aria-checked")).toBe("true");
  });

  it.each(["awaiting_hello", "failed"] as const)("retires the automatic attempt when switched Off in %s", phase => {
    const f = fixture();
    f.toggle.click();
    f.setPhase(phase);
    f.toggle.click();
    f.connection.poll();
    expect(f.session.start).toHaveBeenCalledOnce();
    expect(f.session.stop).toHaveBeenCalledOnce();
    expect(f.button.textContent).toBe("Connect");
    expect(localStorage.getItem(AUTO_CONNECT_PREFERENCE)).toBe("false");
  });

  it("leaves a manual in-flight attempt and a healthy connection alone when switched Off", () => {
    const f = fixture();
    f.button.click();
    f.toggle.click();
    f.toggle.click();
    expect(f.session.stop).not.toHaveBeenCalled();
    f.setPhase("ready");
    f.toggle.click();
    f.toggle.click();
    expect(f.session.stop).not.toHaveBeenCalled();
    expect(f.button.textContent).toBe("Disconnect");
  });

  it("pauses Auto-connect after Disconnect and permits an explicit new connection", () => {
    const f = fixture();
    f.toggle.click();
    f.setPhase("ready");
    f.button.click();
    f.connection.poll();
    expect(f.session.start).toHaveBeenCalledOnce();
    expect(f.connection.autoAllowed).toBe(false);
    expect(f.toggle.getAttribute("aria-checked")).toBe("true");
    f.button.click();
    expect(f.session.start).toHaveBeenCalledTimes(2);
  });

  it("does not remember the manual connection as a fresh retry after immersive exit", () => {
    const f = fixture();
    f.button.click();
    f.setPhase("ready");
    f.session.stop();
    f.connection.poll();
    expect(f.connection.autoAllowed).toBe(false);
    expect(f.session.start).toHaveBeenCalledOnce();
  });

  it("supports the toggle for the current page when the browser blocks local storage", () => {
    const f = fixture(() => { throw new DOMException("blocked", "SecurityError"); });
    f.connection.poll();
    expect(f.session.start).not.toHaveBeenCalled();
    f.toggle.click();
    expect(f.session.start).toHaveBeenCalledOnce();
    expect(f.toggle.getAttribute("aria-checked")).toBe("true");
  });
});
