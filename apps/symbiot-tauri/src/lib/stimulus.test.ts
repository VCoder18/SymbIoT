import { describe, expect, it } from "vitest";

import { SHAPES, stimulusFor } from "./stimulus";

describe("stimulusFor", () => {
  it("leaves a flat source with the level it was given", () => {
    expect(stimulusFor(5, "flat")).toEqual({ value: 5 });
  });

  it("swings a shape from zero to the typed number", () => {
    // Level 2.5 and amplitude 2.5 is the only pair that spans 0 V .. 5 V, and
    // that is the one combination a reader will get wrong by hand.
    for (const shape of SHAPES) {
      if (shape === "flat") continue;
      const stimulus = stimulusFor(5, shape);
      expect(stimulus.value).toBe(2.5);
      expect(stimulus.waveform?.amplitude).toBe(2.5);
      expect(stimulus.value + (stimulus.waveform?.amplitude ?? 0)).toBe(5);
      expect(stimulus.value - (stimulus.waveform?.amplitude ?? 0)).toBe(0);
    }
  });

  it("answers each shape with its own kind", () => {
    expect(stimulusFor(5, "sine").waveform?.kind).toBe("sine");
    expect(stimulusFor(5, "square").waveform?.kind).toBe("square");
    expect(stimulusFor(5, "triangle").waveform?.kind).toBe("triangle");
    expect(stimulusFor(5, "pulse").waveform?.kind).toBe("pulse");
  });

  it("repeats every shape at a rate the step can resolve", () => {
    // A hundred steps of 10 us per period: fine enough to draw a rise, coarse
    // enough that a sweep of five periods is a few hundred frames.
    for (const shape of SHAPES) {
      if (shape === "flat") continue;
      const wave = stimulusFor(5, shape).waveform;
      const period = wave?.kind === "pulse" ? wave.period : 1 / (wave?.frequency ?? NaN);
      expect(period).toBeCloseTo(1e-3, 12);
    }
  });

  it("keeps a pulse inside its own period", () => {
    const wave = stimulusFor(5, "pulse").waveform;
    if (wave?.kind !== "pulse") throw new Error("a pulse is a pulse");

    expect(wave.delay + wave.rise + wave.width + wave.fall).toBeLessThan(wave.period);
  });
});
