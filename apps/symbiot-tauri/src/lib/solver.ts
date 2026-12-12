/**
 * The only module that knows Tauri exists. Command names and argument keys are
 * defined here once: Tauri matches the second `invoke` argument against the Rust
 * parameter names, so a rename on either side fails at runtime, not at compile
 * time.
 */
import { invoke } from "@tauri-apps/api/core";

import type { Netlist } from "./netlist";
import type { Schematic, Solved } from "./schematic";
import type { Sample } from "./scope";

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

/**
 * A run teh engine is holding open, as `runs.rs` hands it over: the id to ask again with,
 * the width of a frame, the circuit at rest, and where each pin landed.
 * The nets are teh engine's numbering, never the drawing's.
 */
export interface Opened {
  id: number;
  width: number;
  x0: number[];
  pin_to_net: Record<string, number>;
}

/** The frames one paint asked for, already narrowed to the channels it draws. */
export interface Batch {
  width: number;
  samples: Sample[];
}

/** The wire's frame: nanoseconds, as `runs.rs` serialises it. */
interface WireSample {
  t_nanos: number;
  v: number[];
}

/** Opens a run over the drawing and hands back its first frame. */
export async function openRun(
  schematic: Schematic,
  dt: number,
): Promise<Opened> {
  return invoke<Opened>("run_open", { schematic, dt });
}

/** Asks the open run for `steps` more, projected onto `channels` of the soluion. */
export async function advanceRun(
  id: number,
  steps: number,
  channels: number[],
): Promise<Batch> {
  const batch = await invoke<{ width: number; samples: WireSample[] }>(
    "run_advance",
    { id, steps, channels },
  );
  return {
    width: batch.width,
    samples: batch.samples.map((sample) => ({ t: sample.t_nanos, v: sample.v })),
  };
}

/** Forgets an open run. The engine drops its state; a later id starts cold. */
export async function closeRun(id: number): Promise<void> {
  return invoke("run_close", { id });
}