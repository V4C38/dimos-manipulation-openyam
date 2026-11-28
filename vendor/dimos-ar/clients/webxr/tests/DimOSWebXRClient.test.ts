// @vitest-environment jsdom
import "./fixtures/xrEnvironment";
import { describe, expect, it } from "vitest";
import { DimOSWebXRClient } from "../src/DimOSWebXRClient";
import { BrowserWebSocketTransport } from "../src/websocket/BrowserWebSocketTransport";
import { HMD_PROFILES } from "../src/localization/HmdCalibration";
import { HmdCameraSource } from "../src/localization/HmdCameraSource";

class FakeSocket {
  binaryType = "";
  readyState = 0;
  onopen: ((event: Event) => void) | null = null;
  onclose: ((event: Event) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  onmessage: ((event: MessageEvent) => void) | null = null;
  send(): void {}
  close(): void {
    this.readyState = 3;
  }
  open(): void {
    this.readyState = 1;
    this.onopen?.(new Event("open"));
  }
}

describe("DimOSWebXRClient", () => {
  it("owns session lifecycle and disposes collaborators", () => {
    const socket = new FakeSocket();
    const transport = new BrowserWebSocketTransport({
      url: "wss://example.test/ar",
      socketFactory: () => socket as unknown as WebSocket,
    });
    const camera = new HmdCameraSource({
      clock: { now: () => 1 },
      profile: HMD_PROFILES.quest3,
      media: {
        enumerateDevices: async () => [],
        getUserMedia: async () => {
          throw new Error("unused");
        },
      },
      frames: { start() {}, stop() {} },
      jpeg: { encode: async () => ({ jpeg: new Uint8Array(), width: 0, height: 0 }) },
    });
    const client = new DimOSWebXRClient({
      transport,
      clock: { now: () => 1 },
      camera,
    });
    client.start();
    expect(client.session.view().connection).toBe("disconnected");
    client.resumeTracking();
    socket.open();
    expect(client.session.view().connection).toBe("awaiting_hello");
    expect(() => client.ui.completeSetup()).toThrow("setup requires localization_result");
    client.restartSetup();
    expect(client.ui.setupCompleted).toBe(false);

    const status = { text: "Pickup cancelled", terminal: true, tone: "warning", glyph: "warning" } as const;
    const pose = { position: [0, 0, 0], orientation: [0, 0, 0, 1] } as const;
    client.session.spatial.status = status;
    client.tick({ position: [...pose.position], orientation: [...pose.orientation] }, null, false);
    expect(client.notifications.center.snapshot().notification?.text).toBe(status.text);
    client.notifications.center.tick(6);
    client.session.spatial.status = { ...status };
    client.tick({ position: [...pose.position], orientation: [...pose.orientation] }, null, false);
    expect(client.notifications.center.snapshot().notification).toBeNull();

    client.dispose();
    expect(client.session.view().connection).toBe("disconnected");
  });
});
