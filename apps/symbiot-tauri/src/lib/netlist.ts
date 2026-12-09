/**
 * Wire format for the Rust solver, mirroring `symbiot_core::netlist`.
 *
 * Every string here is part of the IPC contract: serde tags variants with `kind`
 * in snake_case, so a rename in Rust breaks these types without a compile error.
 * Nets are numbered `0..num_nodes`, net 0 is ground, and for a source
 * `v(a) - v(b) = v`.
 */

/**
 * The shape a source follows in time, mirroring `symbiot_core::Waveform`.
 * 
 * Every variant swings between `-amplitude` and `+amplitude` about zero, and the element's `v` is the level it swings around.
 * A square from 0V to 5V is therefore v: 2.5 with `amplitude: 2.5`, not two levels.
 */
export type Waveform =
  | { kind: "sine"; amplitude: number; frequency: number; phase: number }
  | { kind: "square"; amplitude: number; frequency: number; duty: number }
  | { kind: "triangle"; amplitude: number; frequency: number }
  | {
    kind: "pulse";
    amplitude: number;
    period: number;
    delay: number;
    rise: number;
    width: number;
    fall: number
  };

export type Element =
  | { kind: "resistor"; a: number; b: number; r: number }
  | { kind: "capacitor"; a: number; b: number; c: number }
  | { kind: "inductor"; a: number; b: number; l: number }
  | { kind: "voltage_source"; a: number; b: number; v: number; waveform?: Waveform }
  | { kind: "current_source"; a: number; b: number; i: number; waveform?: Waveform };

export interface Netlist {
  num_nodes: number;
  elements: Element[];
}
