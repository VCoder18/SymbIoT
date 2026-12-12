import type { Kind } from "./schematic";
import type { Shape } from "./stimulus";

/** A component on the canvas: what it is, what it is worth, and where it sits. */
export interface Placed {
    id: string;
    kind: Kind;
    value: number;
    shape?: Shape;
    x: number;
    y: number;
}

export const BOX_WIDTH = 96;
export const BOX_HEIGHT = 56;
export const PIN_RADIUS = 6;

const GRID_MARGIN = 60;
const COLUMN_GAP = 64;
const ROW_GAP = 64;
const COLUMNS = 4;

/** Where the nth part lands: a four-column grid, wrapping downward. */
export function defaultPosition(index: number): { x: number; y: number } {
    const column = index % COLUMNS;
    const row = Math.floor(index / COLUMNS);
    return {
        x: GRID_MARGIN + column * (BOX_WIDTH + COLUMN_GAP),
        y: GRID_MARGIN + row * (BOX_HEIGHT + ROW_GAP),
    };
}

/**
 * A pin's centre in canvas coordinates - the one place it is computed.
 * 
 * Two-terminal parts put pin 0 on the left and pin 1 on the right edge,
 * both vertically centred. Ground has one pin, at the top centre, where the wire
 * comes in.
 */
export function pinPosition(
    placed: Placed,
    index: number,
): { x: number; y: number } {
    if (placed.kind === "ground") {
        return {
            x: placed.x + BOX_WIDTH / 2,
            y: placed.y,
        };
    }
    return {
        x: placed.x + (index === 0 ? 0 : BOX_WIDTH),
        y: placed.y + BOX_HEIGHT / 2,
    };
}