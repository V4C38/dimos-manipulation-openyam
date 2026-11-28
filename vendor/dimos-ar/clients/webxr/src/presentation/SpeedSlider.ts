import * as THREE from "three";
import { DIMOS_AR_DESIGN } from "./DimOSARDesign";
import { glassMaterial, GlassSurface } from "./SurfaceMaterials";
import { registerRayTarget, UI_CONTROL_RAY_PRIORITY } from "../input/WebXRInteraction";
interface SpeedSliderStyle {
  trackHeight?: number;
  thumbRadius?: number;
  hitHeight?: number;
  renderOrder?: number;
}

/** Physical iOS-style track, progress and thumb, with an independent capture area. */
export class SpeedSlider extends THREE.Group {
  readonly hit: THREE.Mesh;
  private readonly fill: THREE.Mesh;
  readonly thumb: THREE.Mesh;
  private readonly thumbDepth: number;

  constructor(readonly width: number, style: SpeedSliderStyle = {}) {
    super();
    this.name = "Movement speed slider";
    const height = style.trackHeight ?? width * 0.0525;
    const thumbRadius = style.thumbRadius ?? width * 0.063;
    this.thumbDepth = thumbRadius * (0.025 / 0.063);
    const track = new GlassSurface({width, height, radius: height / 2, thickness: height * (0.012 / 0.0525), tint: "#636366", alpha: 1, rim: 0.15});
    track.name = "Movement speed track";
    this.fill = new THREE.Mesh(
      new THREE.PlaneGeometry(width, height),
      glassMaterial({
        width,
        height,
        radius: height / 2,
        tint: "#ffffff",
        alpha: 1,
        rim: 0,
        rimWidth: 0.001,
      }),
    );
    this.fill.position.z = 0.001;
    const shadow = new THREE.Mesh(
      new THREE.CircleGeometry(thumbRadius * (0.064 / 0.063), 32),
      new THREE.MeshBasicMaterial({
        color: 0x000000,
        transparent: true,
        opacity: 0.22,
        depthTest: false,
        depthWrite: false,
      }),
    );
    this.thumb = new THREE.Mesh(
      new THREE.CylinderGeometry(thumbRadius, thumbRadius, this.thumbDepth, 40).rotateX(Math.PI / 2),
      new THREE.MeshBasicMaterial({
        color: 0xffffff,
        transparent: true,
        depthTest: false,
        depthWrite: false,
      }),
    );
    this.thumb.position.z = this.thumbDepth + 0.004;
    shadow.position.set(0.001, -0.002, -0.001);
    this.thumb.add(shadow);
    this.hit = new THREE.Mesh(
      new THREE.PlaneGeometry(width * 1.18, style.hitHeight ?? width * 0.2),
      new THREE.MeshBasicMaterial({ visible: false }),
    );
    this.hit.userData.manipulationSpeedSlider = true;
    this.hit.userData.sliderThumb = this.thumb;
    this.hit.userData.sliderHalfWidth = width / 2;
    this.hit.userData.rayPriority = UI_CONTROL_RAY_PRIORITY;
    this.hit.userData.touchButton = true;
    registerRayTarget(this.hit);
    this.add(track, this.fill, this.thumb, this.hit);
    const renderOrder = style.renderOrder ?? 65;
    this.traverse((n) => {
      n.renderOrder = renderOrder + (n === this.thumb ? 3 : n === shadow ? 2 : n === this.fill ? 1 : 0);
      if (n !== this.hit) n.raycast = () => {};
      if (n instanceof THREE.Mesh)
        for (const m of Array.isArray(n.material) ? n.material : [n.material])
          m.depthTest = m.depthWrite = false;
    });
    this.setValue(0.5);
  }
  syncDepth(): void {
    const scale = Math.max(1e-6, this.getWorldScale(new THREE.Vector3()).z);
    const thickness = (DIMOS_AR_DESIGN.depth.secondary + DIMOS_AR_DESIGN.depth.controlOverlap) * DIMOS_AR_DESIGN.depth.controlThicknessScale;
    this.thumb.scale.z = thickness / (this.thumbDepth * scale);
    this.thumb.position.z = thickness / (2 * scale);
  }
  setValue(value: number) {
    const t = THREE.MathUtils.clamp((value - 0.05) / 0.95, 0, 1);
    this.fill.scale.x = Math.max(0.0001, t);
    this.fill.position.x = (-this.width * (1 - t)) / 2;
    this.thumb.position.x = this.width * (t - 0.5);
  }
}
