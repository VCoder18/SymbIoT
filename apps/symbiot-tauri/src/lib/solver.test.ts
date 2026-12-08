import { beforeEach, describe, expect, it, vi } from "vitest";

// `vi.mock` is hoisted above the imports, so the spy has to be hoisted too.
const { invoke } = vi.hoisted(() => ({ invoke: vi.fn() }));
vi.mock("@tauri-apps/api/core", () => ({ invoke }));

import type { Netlist } from "./netlist";
import { runTransient } from "./solver";

/** A 10 V source across two 1 k resistors: nets 0, 1, 2 and midpoint at 5 V. */
const divider: Netlist = {
  num_nodes: 3,
  elements: [
    { kind: "voltage_source", a: 1, b: 0, v: 10 },
    { kind: "resistor", a: 1, b: 2, r: 1000 },
    { kind: "resistor", a: 2, b: 0, r: 1000 },
  ],
};

beforeEach(() => {
  invoke.mockReset();
});

describe("runTransient", () => {
  it("sends the timestep and step count alongside the netlist", async () => {
    invoke.mockResolvedValue([
      { t_nanos: 0, x: [0, 0, 0, 0], currents: [0, 0, 0] },
      {
        t_nanos: 100000,
        x: [0, 10, 5, -0.005],
        currents: [-0.005, 0.005, 0.005],
      },
    ]);

    const frames = await runTransient(divider, 1e-4, 100);

    expect(invoke).toHaveBeenCalledWith("run_transient", {
      netlist: divider,
      dt: 1e-4,
      steps: 100,
    });
    expect(frames).toHaveLength(2);
    expect(frames[1].t_nanos).toBe(100000);
    expect(frames[1].currents).toEqual([-0.005, 0.005, 0.005]);
  });
});
