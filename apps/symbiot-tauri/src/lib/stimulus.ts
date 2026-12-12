/**
 * What a source's number on teh canvas turns into on the wire.
 * 
 * A person types one number: how many volts the source is worth.
 * A trace that moves needs a shape, and a shape needs a level to swing about.
 * This is the one place the canvas' idea of a shape (`Shape`) meets the wire's (`Waveform`),
 * so the arithmetic of what the typed number means lives here, where it is tested, and not in the drawing.
 */

import type { Waveform } from "./netlist";

/** The shapes a source can follow, in the order the menu lists them. */
export type Shape = "flat" | "sine" | "square" | "triangle" | "pulse";

export const SHAPES: readonly Shape[] = [
    "flat",
    "sine",
    "square",
    "triangle",
    "pulse"
];

/** A shape's repetition rate: a hundred steps per period at the scope's 10 us. */
const HZ = 1e3;

/** One source, as the wire takes it: the level, and the shape about it. */
export type Stimulus = {
    value: number;
    waveform?: Waveform;
};

/**
 * A source of `peak` volts following the shape chosen for it.
 * 
 * `flat` is the source the canvas always had: the level is the number typed, and the element is that number.
 * 
 * Every shape swings between 0 and the typed number,
 * so the top of the trace is the number the person typed and teh level it swings about is half of it.
 * That halving is here and not in the drawing because it is a statement about what the number means:
 * `Waveform` swings `-amplitude .. +amplitude` about the element's own level,
 * so a 5 V square from 0 V to 5 V is a level of 2.5 and an amplitude of 2.5.
 * Getting that wrong gives a trace from 0 V to 10V that looks plausible and is not what was asked for. 
 */
export function stimulusFor(peak: number, shape: Shape): Stimulus {
    if (shape === "flat") return { value: peak };

    const value = peak / 2;
    const amplitude = peak / 2;

    switch (shape) {
        case "sine":
            return {
                value,
                waveform: { kind: "sine", amplitude, frequency: HZ, phase: 0 }
            };
        case "square":
            return {
                value,
                waveform: { kind: "square", amplitude, frequency: HZ, duty: 0.5 }
            };
        case "triangle":
            return {
                value,
                waveform: { kind: "triangle", amplitude, frequency: HZ }
            };
        case "pulse":
            return {
                value,
                waveform: {
                    kind: "pulse",
                    amplitude,
                    period: 1 / HZ,
                    delay: 0,
                    rise: 100e-6,
                    width: 500e-6,
                    fall: 100e-6
                }
            };
    }
}