/**
 * The authored form: components with pins, wires between pins. Mirrors
 * `symbiot_core::schematic`. Nothing here is a net index — numbering is Rust's
 * business, and `pin.index` is a position on the component.
 */
import type { Waveform } from "./netlist";

export type Kind =
  | "resistor"
  | "capacitor"
  | "inductor"
  | "voltage_source"
  | "current_source"
  | "ground";

export interface Pin {
  component: string;
  index: number;
}

export interface Component {
  id: string;
  kind: Kind;
  value: number;
  /** The shape the source follows in time; `value` is then the level it swings around. */
  waveform?: Waveform;
}

export interface Wire {
  a: Pin;
  b: Pin;
}

export interface Schematic {
  components: Component[];
  wires: Wire[];
}

/** One voltage per net, plus which net each pin landed on. */
export interface Solved {
  voltages: number[];
  pin_to_net: Record<string, number>;
}

/** Pins per kind. Mirrors `Kind::pins()` in `schematic.rs`. */
export const PINS: Record<Kind, number> = {
  resistor: 2,
  capacitor: 2,
  inductor: 2,
  voltage_source: 2,
  current_source: 2,
  ground: 1,
};

/** Must match `format!("{}:{}", …)` in `src-tauri/src/lib.rs`. */
export function pinKey(pin: Pin): string {
  return `${pin.component}:${pin.index}`;
}

/** A missing key means the builder dropped the pin; NaN shows it, 0 V hides it. */
export function pinVoltage(solved: Solved, pin: Pin): number {
  const net: number | undefined = solved.pin_to_net[pinKey(pin)];
  if (net === undefined) return Number.NaN;
  const volts: number | undefined = solved.voltages[net];
  return volts ?? Number.NaN;
}

/** Component id prefixes. The toolbar upper-cases them into labels. */
export const PREFIX: Record<Kind, string> = {
  resistor: "r",
  capacitor: "c",
  inductor: "l",
  voltage_source: "v",
  current_source: "i",
  ground: "g",
};

/**
 * The lowest free `prefixN`. Counting from the list length collides after a
 * delete in the middle; scanning cannot.
 */
export function nextId(kind: Kind, existing: { id: string }[]): string {
  const prefix = PREFIX[kind];
  let n = 1;
  while (existing.some((item) => item.id === `${prefix}${n}`)) n += 1;
  return `${prefix}${n}`;
}
