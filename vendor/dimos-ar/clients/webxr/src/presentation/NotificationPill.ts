import { EndEffectorStatus, END_EFFECTOR_STATUS_STYLE, type EndEffectorStatusInput } from "@dimos-ar-client/manipulation/ManipulationPresentation";
import * as THREE from "three";
import { Text } from "troika-three-text";
import type { ClientNotification } from "@dimos-ar-client/presentation/NotificationCenter";
import { GlassSurface } from "./SurfaceMaterials";
import { AnimatedSuccessGlyph } from "./AnimatedSuccessGlyph";
import { SETUP_SUCCESS_STYLE } from "@dimos-ar-client/presentation/WorldPresentation";
import { syncText, UI_FONT_REGULAR, disposeTextResources } from "./SceneResources";

const LINE_HEIGHT_EM = 1.16;
const MAX_LINES = 2;
const LINE_TOLERANCE_M = 0.001;

export class NotificationPill {
  readonly object = new THREE.Group();
  private readonly plate: GlassSurface;
  private readonly iconX: number;
  private readonly text = new Text();
  private readonly success = new AnimatedSuccessGlyph(1000);
  private readonly ring = new THREE.Mesh(
    new THREE.RingGeometry(0.012, 0.015, 64),
    new THREE.MeshBasicMaterial({
      transparent: true,
      depthTest: false,
      depthWrite: false,
    }),
  );
  private readonly strokes = [0, 1].map(
    () =>
      new THREE.Mesh(
        new THREE.PlaneGeometry(1, 0.003),
        new THREE.MeshBasicMaterial({
          transparent: true,
          depthTest: false,
          depthWrite: false,
        }),
      ),
  );
  private readonly dots = [0, 1, 2].map(() => new THREE.Mesh(
    new THREE.CircleGeometry(0.002, 16),
    new THREE.MeshBasicMaterial({ transparent: true, depthTest: false, depthWrite: false }),
  ));
  private lastText = "";
  private readonly triangle = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-0.012, -0.01, 0),
      new THREE.Vector3(0, 0.013, 0),
      new THREE.Vector3(0.012, -0.01, 0),
      new THREE.Vector3(-0.012, -0.01, 0),
    ]),
    new THREE.LineBasicMaterial({
      color: 0xff9f0a,
      transparent: true,
      depthTest: false,
      depthWrite: false,
    }),
  );
  private readonly bang = new Text();
  constructor(layout: { widthM: number; heightM: number; fontSizeM?: number;
    iconInsetM?: number; textOffsetM?: number; rightPaddingM?: number } = { widthM: 0.3, heightM: 0.065 }) {
    this.plate = new GlassSurface({ width: layout.widthM, height: layout.heightM,
      radius: layout.heightM / 2, tint: "#202022", alpha: 0.94 });
    this.iconX = -layout.widthM / 2 + (layout.iconInsetM ?? 0.034);
    this.object.name = "Viewer notification";
    this.object.add(
      this.plate,
      this.text,
      this.success,
      this.ring,
      ...this.strokes,
      ...this.dots,
      this.triangle,
      this.bang,
    );
    this.triangle.position.set(this.iconX, 0, 0.009);
    this.bang.text = "!";
    this.bang.font = UI_FONT_REGULAR;
    this.bang.fontSize = layout.fontSizeM ?? 0.017;
    this.bang.anchorX = "center";
    this.bang.anchorY = "middle";
    this.bang.position.set(this.iconX, 0, 0.01);
    this.bang.color = 0xff9f0a;
    syncText(this.bang);
    this.text.font = UI_FONT_REGULAR;
    this.text.fontSize = layout.fontSizeM ?? 0.017;
    this.text.anchorX = "left";
    this.text.anchorY = "middle";
    this.text.color = 0xffffff;
    this.text.position.set(this.iconX + (layout.textOffsetM ?? 0.029), 0, 0.006);
    this.text.maxWidth = layout.widthM / 2 - (layout.rightPaddingM ?? 0.017) - this.text.position.x;
    this.text.lineHeight = LINE_HEIGHT_EM;
    this.text.overflowWrap = "break-word";
    const textHalfHeight = layout.heightM / 2 - 0.006;
    this.text.clipRect = [-0.003, -textHalfHeight, this.text.maxWidth + 0.003, textHalfHeight];
    this.ring.position.set(this.iconX, 0, 0.009);
    this.success.position.copy(this.ring.position);
    this.success.scale.setScalar(0.015 / SETUP_SUCCESS_STYLE.radiusM);
    this.object.traverse((node) => {
      node.raycast = () => {};
      node.renderOrder = 1000;
      if (node instanceof THREE.Mesh)
        for (const material of Array.isArray(node.material)
          ? node.material
          : [node.material]) {
          material.depthTest = material.depthWrite = false;
        }
    });
    this.object.visible = false;
  }
  draw(current: ClientNotification, elapsed: number, opacity: number): void {
    this.object.visible = true;
    if (this.lastText !== current.text) {
      this.lastText = current.text;
      const message = current.text.replace(/\s+/g, " ").trim();
      this.text.text = message;
      if (typeof Worker !== "undefined") this.text.sync(() => this.fitText(current.text, message));
    }
    this.plate.setOpacity(opacity);
    this.success.visible = current.glyph === "check";
    if (this.success.visible) this.success.draw(elapsed / SETUP_SUCCESS_STYLE.durationS, opacity);
    for (const material of Array.isArray(this.text.material)
      ? this.text.material
      : [this.text.material])
      material.opacity = opacity;
    this.triangle.visible = this.bang.visible = current.glyph === "warning";
    this.triangle.geometry.setDrawRange(
      0,
      Math.min(4, 1 + Math.floor(elapsed / 0.06)),
    );
    this.triangle.material.opacity = opacity;
    for (const m of Array.isArray(this.bang.material)
      ? this.bang.material
      : [this.bang.material])
      m.opacity = opacity;
    const color =
      current.tone === "success"
        ? 0x30d158
        : current.tone === "danger"
          ? 0xff453a
          : current.tone === "warning"
            ? 0xff9f0a
            : 0xffffff;
    this.ring.visible = current.glyph === "stop" || current.glyph === "busy";
    this.dots.forEach((dot, i) => {
      dot.visible = current.glyph === "busy" && i <= Math.floor(Math.max(0, elapsed) / 0.35) % 3;
      dot.position.set(this.iconX + (i - 1) * 0.0065, 0, 0.009);
      dot.material.color.setHex(color);
      dot.material.opacity = opacity;
    });
    this.ring.geometry.setDrawRange(
      0,
      Math.floor(Math.min(1, elapsed / 0.18) * 64) * 6,
    );
    this.ring.material.color.setHex(color);
    this.ring.material.opacity = opacity;
    const segments =
      current.glyph === "stop"
        ? [[-0.01, 0.01, 0.01, -0.01]]
        : current.glyph === "cross"
          ? [
              [-0.011, -0.011, 0.011, 0.011],
              [-0.011, 0.011, 0.011, -0.011],
            ]
          : [];
    this.strokes.forEach((stroke, i) => {
      stroke.visible = i < segments.length;
      if (!stroke.visible) return;
      const [x, y, ex, ey] = segments[i];
      const progress = THREE.MathUtils.clamp(
        current.glyph === "stop"
          ? (elapsed - 0.18) / 0.12
          : elapsed / 0.125 - i,
        0,
        1,
      );
      stroke.scale.x = Math.hypot(ex - x, ey - y) * progress;
      stroke.rotation.z = Math.atan2(ey - y, ex - x);
      stroke.position.set(
        this.iconX + x + ((ex - x) * progress) / 2,
        y + ((ey - y) * progress) / 2,
        0.009,
      );
      stroke.material.color.setHex(color);
      stroke.material.opacity = opacity;
    });
  }

  private fitText(original: string, message: string): void {
    const info = this.text.textRenderInfo;
    const carets = info?.caretPositions;
    const lineHeight = LINE_HEIGHT_EM * this.text.fontSize;
    if (this.lastText !== original || this.text.text !== message || !info || !carets?.length ||
        info.blockBounds[3] - info.blockBounds[1] <= MAX_LINES * lineHeight + LINE_TOLERANCE_M) return;
    // Troika reports each character's left/right advance and bottom/top caret Y.
    // Reserve one em for the ellipsis on the last line that fits the pill.
    const bottom = carets[2] - (MAX_LINES - 1) * lineHeight - LINE_TOLERANCE_M;
    const right = this.text.maxWidth - this.text.fontSize;
    let end = 0;
    for (let i = 0; i < carets.length; i += 4) {
      if (carets[i + 2] < bottom) break;
      if (Math.max(carets[i], carets[i + 1]) <= right) end = i / 4 + 1;
    }
    this.text.text = message.slice(0, end).replace(/[\uD800-\uDBFF]$/, "").trimEnd() + "…";
    syncText(this.text);
  }

  dispose(): void {
    this.lastText = "";
    this.object.removeFromParent();
    this.triangle.geometry.dispose();
    this.triangle.material.dispose();
    disposeTextResources(this.bang);
    this.plate.dispose();
    this.success.dispose();
    disposeTextResources(this.text);
    for (const mesh of [this.ring, ...this.strokes, ...this.dots]) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
  }
}

/** Non-interactive status beside the end effector, clear of its marker buttons. */
export class EndEffectorStatusView {
  private readonly pill = new NotificationPill({ ...END_EFFECTOR_STATUS_STYLE,
    fontSizeM: 0.0136, iconInsetM: 0.0272, textOffsetM: 0.0232, rightPaddingM: 0.0136,
  });
  readonly object = this.pill.object;
  private readonly status = new EndEffectorStatus();
  private readonly anchor = new THREE.Vector3();
  private readonly offset = new THREE.Vector3();
  constructor() {
    this.object.name = "End effector status";
    this.object.visible = false;
  }
  update(position: THREE.Vector3, now: number, input: EndEffectorStatusInput): void {
    const sample = this.status.sample(input, now);
    this.object.visible = sample.notification !== null;
    this.anchor.copy(position);
    if (!sample.notification) return;
    this.object.scale.setScalar(sample.scale);
    this.pill.draw(sample.notification, sample.elapsedS, sample.opacity);
  }
  faceViewer(eye: THREE.Vector3): void {
    this.object.position.copy(this.anchor);
    this.object.lookAt(eye);
    this.offset.set(END_EFFECTOR_STATUS_STYLE.rightM, END_EFFECTOR_STATUS_STYLE.upM, 0)
      .applyQuaternion(this.object.quaternion);
    this.object.position.add(this.offset);
  }
  dispose(): void {
    this.pill.dispose();
  }
}
