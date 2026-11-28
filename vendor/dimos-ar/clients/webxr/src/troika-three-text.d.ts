declare module "troika-three-text" {
  import { Mesh } from "three";

  export class Text extends Mesh {
    fillOpacity: number;
    text: string;
    readonly textRenderInfo?: { blockBounds: number[]; caretPositions?: Float32Array };
    font: string | null;
    fontSize: number;
    color: number | string;
    anchorX: number | "left" | "center" | "right";
    anchorY: number | "top" | "middle" | "bottom";
    maxWidth: number;
    lineHeight: number | "normal";
    overflowWrap: "normal" | "break-word";
    clipRect: [number, number, number, number] | null;
    sync(callback?: () => void): void;
    dispose(): void;
  }
}
