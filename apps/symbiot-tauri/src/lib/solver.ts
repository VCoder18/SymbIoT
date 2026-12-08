/**
 * The only module that knows Tauri exists. Command names and argument keys are
 * defined here once: Tauri matches the second `invoke` argument against the Rust
 * parameter names, so a rename on either side fails at runtime, not at compile
 * time.
 */
import { invoke } from "@tauri-apps/api/core";

import type { Netlist } from "./netlist";
import type { Schematic, Solved } from "./schematic";

/** Hands the drawing to Rust, which owns every net number. */
export async function solveSchematic(schematic: Schematic): Promise<Solved> {
  return invoke<Solved>("solve_schematic", { schematic });
}

/**
 * One solved instant as the engine sends it: the clock in whole nanoseconds,
 * the solution vector, and one current per element in netlist order.
 */
export interface Frame {
  t_nanos: number;
  x: number[];
  currents: number[];
}

/** Integrates `steps` of `dt` seconds and returns `steps + 1` frames. */
export async function runTransient(
  netlist: Netlist,
  dt: number,
  steps: number,
): Promise<Frame[]> {
  return invoke<Frame[]>("run_transient", { netlist, dt, steps });
}
