import { expect, it } from "vitest";
import { armMaterial, visualProfile } from "../src/manipulation/ManipulationModelRenderer";
import { AdaptiveDashedLineRenderer } from "../src/presentation/AdaptiveDashedLineRenderer";

it("keeps translucent arm surfaces from writing depth", () => {
  for (const material of [armMaterial()]) {
    expect(material.depthWrite).toBe(false);
    material.dispose();
  }
});

it("applies near-width reduction independently of each stroke variant's width and opacity", () => {
  for (const width of [0.0008, 0.00275]) {
    const line = new AdaptiveDashedLineRenderer(width);
    line.setStyle(width, 0.45);
    expect(line.object.material.uniforms.uNearWidthScale.value).toBe(0.75);
    expect(line.object.material.uniforms.uWidth.value).toBe(width);
    expect(line.object.material.uniforms.uOpacity.value).toBe(0.45);
    line.dispose();
  }
});

it("preserves the legacy planning mesh axes without managed-model correction", () => {
  expect(visualProfile({visual_profile: "openyam_legacy"} as never).rootMeshRotationY).toBe(0);
  expect(visualProfile({visual_profile: "openyam"} as never).rootMeshRotationY).toBe(Math.PI / 2);
});
