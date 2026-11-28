import type { ARModuleSession, ARModuleSessionState } from "@dimos-ar-client/websocket/ARModuleSession";

export const AUTO_CONNECT_PREFERENCE = "dimos-webxr-auto-connect";
type Connection = ARModuleSessionState["connection"];

/** Owns pre-AR connection commands and the opt-in retry policy for this browser. */
export class LandingConnection {
  private readonly unsubscribe: () => void;
  private enabled = false;
  private paused = false;
  private manualAttempt = false;
  private disposed = false;

  constructor(
    private readonly session: Pick<ARModuleSession, "view" | "subscribeView" | "start" | "stop">,
    private readonly connect: HTMLButtonElement,
    private readonly toggle: HTMLButtonElement,
    private readonly pageVisible: () => boolean,
    private readonly storage: () => Storage = () => window.localStorage,
  ) {
    try { this.enabled = storage().getItem(AUTO_CONNECT_PREFERENCE) === "true"; }
    catch { /* Private or blocked storage still permits a preference for this page. */ }
    this.connect.onclick = () => this.toggleConnection();
    this.toggle.onclick = () => this.setAutoConnect(!this.enabled);
    this.connect.disabled = this.toggle.disabled = false;
    this.unsubscribe = this.session.subscribeView(view => this.onView(view.connection));
    this.render(this.session.view().connection);
  }

  get autoAllowed(): boolean { return this.enabled && !this.paused; }

  poll(): void {
    if (!this.disposed && this.autoAllowed && this.pageVisible() && this.session.view().connection === "disconnected") {
      this.session.start();
    }
  }

  private toggleConnection(): void {
    if (this.session.view().connection === "disconnected") {
      this.paused = false;
      this.manualAttempt = true;
      this.session.start();
    } else {
      this.paused = true;
      this.manualAttempt = false;
      this.session.stop();
    }
  }

  private setAutoConnect(enabled: boolean): void {
    this.enabled = enabled;
    this.paused = false;
    try { this.storage().setItem(AUTO_CONNECT_PREFERENCE, String(enabled)); }
    catch { /* The current page still uses the chosen setting. */ }
    const connection = this.session.view().connection;
    const autoAttempt = (connection === "connecting" || connection === "awaiting_hello") && !this.manualAttempt;
    if (!enabled && (connection === "failed" || autoAttempt)) {
      this.session.stop();
    }
    this.render(this.session.view().connection);
    this.poll();
  }

  private onView(connection: Connection): void {
    if (connection !== "connecting" && connection !== "awaiting_hello") this.manualAttempt = false;
    if (connection === "failed") {
      // A session view is emitted to several listeners. Retire the retry once
      // they have all received the failure, before the next animation/timer tick.
      if (!this.autoAllowed) queueMicrotask(() => {
        if (!this.disposed && !this.autoAllowed && this.session.view().connection === "failed") this.session.stop();
      });
    }
    this.render(connection);
  }

  private render(connection: Connection): void {
    this.toggle.setAttribute("aria-checked", String(this.enabled));
    this.connect.textContent = connection === "ready" ? "Disconnect" : connection === "disconnected" ? "Connect" : "Cancel";
  }

  dispose(): void {
    this.disposed = true;
    this.unsubscribe();
    this.connect.onclick = this.toggle.onclick = null;
  }
}
