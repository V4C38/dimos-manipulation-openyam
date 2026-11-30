import * as THREE from "three";
import { SETUP_SUCCESS_STYLE as style, STROKE_JOIN_SEGMENTS } from "@dimos-ar-client/presentation/WorldPresentation";

/** Scalable success artwork shared by the setup wizard and notification pills. */
export class AnimatedSuccessGlyph extends THREE.Group {
  private readonly material = new THREE.MeshBasicMaterial({
    color: 0x30d158, transparent: true, depthWrite: false, side: THREE.DoubleSide,
  });
  private readonly ring = new THREE.Mesh(
    new THREE.RingGeometry(style.radiusM - style.strokeM, style.radiusM, style.segments, 1, Math.PI / 2, -2 * Math.PI),
    this.material,
  );
  private readonly strokes: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>[] = [];
  private readonly join = new THREE.Mesh(
    new THREE.CircleGeometry(style.glyphWidthM / 2, STROKE_JOIN_SEGMENTS), this.material,
  );

  constructor(renderOrder: number, strokeDepthM = 0) {
    super();
    this.name = "Animated success glyph";
    this.ring.name = "Success ring";
    this.add(this.ring);
    for (let index = 0; index + 1 < style.check.length; index++) {
      const [x, y] = style.check[index];
      const [endX, endY] = style.check[index + 1];
      const length = Math.hypot(endX - x, endY - y);
      const geometry = new THREE.PlaneGeometry(length, style.glyphWidthM).translate(length / 2, 0, 0);
      const stroke = new THREE.Mesh(geometry, this.material);
      stroke.position.set(x, y - style.centerYM, strokeDepthM);
      stroke.rotation.z = Math.atan2(endY - y, endX - x);
      this.strokes.push(stroke);
      this.add(stroke);
    }
    this.join.position.set(style.check[1][0], style.check[1][1] - style.centerYM, strokeDepthM);
    this.add(this.join);
    this.traverse(node => {
      node.renderOrder = renderOrder;
      node.raycast = () => {};
    });
    this.draw(0);
  }

  draw(progress: number, opacity = 1): void {
    const fraction = THREE.MathUtils.clamp(progress, 0, 1);
    this.material.opacity = opacity;
    this.ring.geometry.setDrawRange(0, Math.floor(fraction * style.segments) * 6);
    const drawing = (fraction - 0.25) / 0.75 * this.strokes.length;
    this.strokes.forEach((stroke, index) => {
      const t = THREE.MathUtils.clamp(drawing - index, 0, 1);
      stroke.scale.x = t * t * (3 - 2 * t);
    });
    this.join.visible = drawing > 1;
  }

  dispose(): void {
    this.removeFromParent();
    for (const mesh of [this.ring, ...this.strokes, this.join]) mesh.geometry.dispose();
    this.material.dispose();
  }
}
