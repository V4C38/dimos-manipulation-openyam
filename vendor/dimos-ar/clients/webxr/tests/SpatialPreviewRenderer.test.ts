import * as THREE from "three";
import { GLTFLoader, type GLTF } from "three/addons/loaders/GLTFLoader.js";
import { expect, it, vi } from "vitest";
import type { ClientTrackingOrigin } from "@dimos-ar-client/localization/ClientTracking";
import type { ManipulationState } from "@dimos-ar-client/manipulation/ManipulationTypes";
import { ARM_VISUAL_STYLE } from "@dimos-ar-client/manipulation/ManipulationPresentation";
import { SpatialPreviewRenderer } from "../src/manipulation/SpatialPreviewRenderer";

it("preloads the arm and shows a filled moving ghost once a trajectory is sampled", () => {
  const scene = new THREE.Group();
  for (const name of ["base", "tool"]) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(), new THREE.MeshBasicMaterial());
    mesh.name = name;
    scene.add(mesh);
  }
  const load = vi.spyOn(GLTFLoader.prototype, "load").mockImplementation((_url, ready) => {
    ready({ scene } as GLTF);
  });
  const renderer = new SpatialPreviewRenderer();
  const origin: ClientTrackingOrigin = {
    position: [0, 0, 0], orientation: [0, 0, 0, 1], ts: 0, confidence: 1,
    alignment_id: "test", shared_frame_id: "map", odom_reference_id: "odom", tracking_reference_id: "tracking",
  };
  const state: ManipulationState = {
    type: "manipulation_state", available: true, groups: [], observations: {}, execution: "idle",
    model: {
      revision: "model", root: "base", asset_url: "/arm.glb", gripper_joints: {},
      links: [{ name: "base", bounds: null }, { name: "tool", bounds: null }],
      joints: [{ name: "slide", parent: "base", child: "tool", kind: "prismatic", axis: [1, 0, 0], mimic: null,
        origin: { position: [0, 0, 0], orientation: [0, 0, 0, 1] } }],
    },
  };
  try {
    renderer.apply(state, null, origin, 0);
    expect(load).toHaveBeenCalledOnce();
    expect(renderer.object.visible).toBe(false);
    expect(renderer.ready).toBe(false);

    renderer.apply(state, { slide: 0 }, origin, 1);
    const tool = renderer.object.getObjectByName("tool") as THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
    const start = tool.position.clone();
    expect(renderer.ready).toBe(true);
    expect(tool.visible).toBe(true);
    expect(tool.geometry.getAttribute("armAlpha").getX(0)).toBe(1);
    expect(tool.material.uniforms.uColor.value.getHex()).toBe(ARM_VISUAL_STYLE.color);
    const outline = tool.children.find(part => part.userData.armOutline) as THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
    expect(outline.material.uniforms.uColor.value.getHex()).toBe(ARM_VISUAL_STYLE.color);
    expect(outline.material.uniforms.uWidth.value).toBe(ARM_VISUAL_STYLE.widthM);
    expect(outline.material.uniforms.uOpacity.value).toBe(ARM_VISUAL_STYLE.opacity);

    renderer.apply(state, { slide: .2 }, origin, 1.1);
    expect(tool.position.distanceTo(start)).toBeCloseTo(.2);
    const executing: ManipulationState = {
      ...state, execution: "executing",
      groups: [{id: "arm", joint_names: ["slide"], base_frame: "base", tip_frame: "tool",
        has_gripper: false, following: false}],
      observations: {arm: {joints: {slide: .2}, measured_at: 1.1, pose: null, gripper: null}},
    };
    renderer.apply(executing, { slide: .24 }, origin, 1.2, true);
    const base = renderer.object.getObjectByName("base") as THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
    expect(base.material.uniforms.uOpacity.value).toBe(0);
    expect(tool.material.uniforms.uOpacity.value).toBeGreaterThan(0);
    expect(tool.material.uniforms.uOpacity.value).toBeLessThan(1);
    expect(outline.material.uniforms.uOpacity.value).toBe(tool.material.uniforms.uOpacity.value);
    renderer.apply(executing, { slide: .35 }, origin, 1.3, true);
    expect(tool.material.uniforms.uOpacity.value).toBe(1);
    renderer.apply(executing, { slide: .2 }, origin, 1.4, true);
    expect(tool.material.uniforms.uOpacity.value).toBe(0);

    renderer.apply(state, { slide: .2 }, null, 1.5);
    expect(renderer.object.visible).toBe(false);
    expect(renderer.ready).toBe(false);
  } finally {
    renderer.dispose();
    load.mockRestore();
  }
});
