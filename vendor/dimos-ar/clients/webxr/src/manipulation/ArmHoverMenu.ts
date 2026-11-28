import { ARM_PANEL_STYLE } from "@dimos-ar-client/presentation/ControlPanelPresentation";
import type * as THREE from "three";
import { DIMOS_AR_DESIGN } from "../presentation/DimOSARDesign";
import { UI_FONT_SEMIBOLD } from "../presentation/SceneResources";
import { SurfaceButton, type ButtonVariant } from "../presentation/SurfaceButton";

export class ArmHoverMenu {
  private hoverUntil = 0;
  progress = 0;

  keepVisible(now: number): void { this.hoverUntil = now + 1; }

  update(now: number, deltaS: number, hovered: boolean): void {
    if (hovered) this.keepVisible(now);
    const target = now < this.hoverUntil ? 1 : 0;
    this.progress += (target - this.progress) * (1 - Math.exp(-14 * deltaS));
  }

  reset(): void { this.hoverUntil = this.progress = 0; }
}

export function createArmControlButton(
  parent: THREE.Group, text: string, width: number, variant: ButtonVariant, fixedDepth: boolean,
): SurfaceButton {
  const height = ARM_PANEL_STYLE.buttonHeightM;
  const button = new SurfaceButton({
    text,
    font: UI_FONT_SEMIBOLD,
    width,
    height,
    fontSize: ARM_PANEL_STYLE.buttonFontM / height,
    opacity: 1,
    backgroundColor: DIMOS_AR_DESIGN.colors.control,
  });
  button.isRoot = true;
  button.renderOrder = 62;
  parent.add(button);
  button.updateLayouts();
  if (fixedDepth) button.userData.fixedSurfaceDepth = DIMOS_AR_DESIGN.depth.secondary;
  button.setSurface(variant);
  button.traverse(node => { node.renderOrder = node === button ? 62 : 63; });
  return button;
}
