import type { Vec3 } from "@dimos-ar-client/ClientContracts";
import { lidarHeightColor } from "@dimos-ar-client/sensors/LidarRendering";
import * as THREE from "three";
import { roundDotTexture } from "../utilities/RoundDotTexture";

export class RgbdPointMaterial extends THREE.PointsMaterial {
  private readonly texture: THREE.DataTexture;

  constructor() {
    const texture = roundDotTexture();
    super({
      size: 0.0035, map: texture, alphaTest: 0.001, transparent: false,
      blending: THREE.CustomBlending, blendSrc: THREE.SrcAlphaFactor,
      blendDst: THREE.OneMinusSrcAlphaFactor, blendSrcAlpha: THREE.OneFactor,
      blendDstAlpha: THREE.OneMinusSrcAlphaFactor, vertexColors: true,
      depthWrite: false, toneMapped: false,
    });
    this.texture = texture;
    this.onBeforeCompile = shader => {
      shader.vertexShader = shader.vertexShader.replace("#include <logdepthbuf_vertex>",
        "gl_PointSize = clamp(gl_PointSize, 2.0, 6.0);\n#include <logdepthbuf_vertex>");
    };
    this.customProgramCacheKey = () => "dimos-rgbd-round-dots-v1";
  }

  override dispose(): void {
    this.texture.dispose();
    super.dispose();
  }
}

export class RgbdPoints extends THREE.Points<THREE.BufferGeometry, RgbdPointMaterial> {
  constructor(material: RgbdPointMaterial) {
    super(new THREE.BufferGeometry(), material);
    this.frustumCulled = false;
    this.renderOrder = -100;
    this.visible = false;
  }

  override raycast(): void {}

  updateSamples(samples: readonly { position: Readonly<Vec3>; height_m: number }[]): void {
    const positions = new THREE.Float32BufferAttribute(samples.length * 3, 3);
    const colors = new THREE.Float32BufferAttribute(samples.length * 3, 3);
    const color = new THREE.Color();
    samples.forEach(({ position, height_m }, index) => {
      positions.setXYZ(index, ...position);
      color.setRGB(...lidarHeightColor(height_m / 0.30), THREE.SRGBColorSpace);
      colors.setXYZ(index, color.r, color.g, color.b);
    });
    this.geometry.dispose();
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute("position", positions);
    this.geometry.setAttribute("color", colors);
    this.geometry.setDrawRange(0, samples.length);
  }
}
