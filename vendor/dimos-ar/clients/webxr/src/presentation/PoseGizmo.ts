import * as THREE from "three";

export class PoseGizmo extends THREE.Group {
  constructor(name: string, scale = 0.8) {
    super();
    this.name = name;
    this.scale.setScalar(scale);
    this.visible = false;
    for (const [axis, color] of [
      // dimOS +X forward (red), +Y left (green), +Z up (blue).
      [new THREE.Vector3(0, 0, -1), 0xff0000],
      [new THREE.Vector3(-1, 0, 0), 0x00ff00],
      [new THREE.Vector3(0, 1, 0), 0x0000ff],
    ] as const) {
      const material = new THREE.MeshBasicMaterial({
        color, depthTest: false, depthWrite: false, toneMapped: false,
      });
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.19, 12), material);
      shaft.position.copy(axis).multiplyScalar(0.095);
      shaft.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
      const tip = new THREE.Mesh(new THREE.ConeGeometry(0.02, 0.055, 16), material);
      tip.position.copy(axis).multiplyScalar(0.215);
      tip.quaternion.copy(shaft.quaternion);
      for (const part of [shaft, tip]) {
        part.renderOrder = 5;
        part.raycast = () => {};
        this.add(part);
      }
    }
  }

  dispose(): void {
    const materials = new Set<THREE.Material>();
    this.traverse(child => {
      if (!(child instanceof THREE.Mesh)) return;
      child.geometry.dispose();
      materials.add(child.material);
    });
    materials.forEach(material => material.dispose());
    this.removeFromParent();
  }
}
