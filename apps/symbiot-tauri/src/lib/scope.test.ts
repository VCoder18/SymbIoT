import { describe, expect, it } from "vitest";

import { envelope, extent, fitScale, formatVoltsPerDiv, Ring, stepsPerPaint, type Sample } from "./scope";

/** `count` samples one microsecond apart, each holding `values`. */
function samples(count: number, values: number[], step = 1_000): Sample[] {
  return Array.from({ length: count }, (_, index) => ({
    t: index * step,
    v: values,
  }));
}

describe("Ring", () => {
  it("keeps the newest samples and drops the oldest", () => {
    const ring = new Ring(3);
    ring.push(samples(5, [0]).map((_, index) => ({ t: index, v: [index] })));

    expect(ring.length).toBe(3);
    expect(ring.oldest?.t).toBe(2);
    expect(ring.newest?.t).toBe(4);
  });

  it("keeps a batch in order across the drop", () => {
    const ring = new Ring(4);
    ring.push([{ t: 0, v: [0] }, { t: 1, v: [1] }]);
    ring.push([{ t: 2, v: [2] }, { t: 3, v: [3] }, { t: 4, v: [4] }]);

    expect(ring.window(10).map((sample) => sample.t)).toEqual([1, 2, 3, 4]);
  });

  it("reads a window from the newest sample backwards", () => {
    const ring = new Ring(10);
    ring.push(samples(6, [0], 1_000));

    expect(ring.window(2_500).map((sample) => sample.t)).toEqual([3_000, 4_000, 5_000]);
  });

  it("answers an empty buffer with an empty window", () => {
    expect(new Ring(4).window(1)).toEqual([]);
  });

  it("freezes a copy that a later push cannot move", () => {
    const ring = new Ring(4);
    ring.push([{ t: 0, v: [1] }]);
    const held = ring.freeze();

    ring.push([{ t: 1, v: [2] }]);
    ring.push([{ t: 2, v: [3] }]);
    ring.push([{ t: 3, v: [4] }]);
    ring.push([{ t: 4, v: [5] }]);

    expect(held).toEqual([{ t: 0, v: [1] }]);
    expect(ring.length).toBe(4);
  });

  it("refuses a capacity that is not a whole positive count", () => {
    expect(() => new Ring(0)).toThrow(RangeError);
    expect(() => new Ring(2.5)).toThrow(RangeError);
  });
});

describe("stepsPerPaint", () => {
  it("spreads a sweep over the paints it is given", () => {
    // 5 ms of simulated time in 10 us steps is 500 samples, over 50 paints.
    expect(stepsPerPaint(1e-5, 5e-3, 50, 1_000)).toBe(10);
  });

  it("asks for whole steps only", () => {
    expect(stepsPerPaint(1e-5, 5e-3, 3, 1_000)).toBe(167);
  });

  it("never asks for zero steps", () => {
    expect(stepsPerPaint(1e-3, 1e-6, 60, 1_000)).toBe(1);
  });

  it("never asks for more than a paint is allowed", () => {
    expect(stepsPerPaint(1e-9, 1, 1, 64)).toBe(64);
  });

  it("asks for one step when the arguments make no sense", () => {
    expect(stepsPerPaint(0, 1, 1, 64)).toBe(1);
    expect(stepsPerPaint(1e-5, 0, 1, 64)).toBe(1);
  });
});

describe("envelope", () => {
  it("splits the span into equal slices of time", () => {
    // Four columns over the 3 us the samples cover, one sample per slice.
    const columns = envelope(samples(4, [1]), 0, 0, 3_000, 4);

    expect(columns.map((column) => column.min)).toEqual([1, 1, 1, 1]);
  });

  it("keeps the lowest and highest sample of a slice", () => {
    const rising: Sample[] = [
      { t: 0, v: [0] },
      { t: 1, v: [2] },
      { t: 2, v: [1] },
      { t: 3, v: [3] },
    ];
    const columns = envelope(rising, 0, 0, 3, 2);

    expect(columns[0]).toEqual({ min: 0, max: 2 });
    expect(columns[1]).toEqual({ min: 1, max: 3 });
  });

  it("reports an empty slice as no value at all", () => {
    // One sample, so the only column with a value is the one at the right edge:
    // the newest instant is where the trace ends, not where it starts.
    const sparse: Sample[] = [{ t: 0, v: [5] }];
    const columns = envelope(sparse, 0, -4_000, 0, 4);

    expect(columns[3]).toEqual({ min: 5, max: 5 });
    expect(Number.isNaN(columns[0].min)).toBe(true);
    expect(Number.isNaN(columns[1].max)).toBe(true);
  });

  it("skips a sample that is not a number instead of folding it in", () => {
    const broken: Sample[] = [
      { t: 0, v: [1] },
      { t: 1, v: [Number.NaN] },
      { t: 2, v: [3] },
    ];
    const columns = envelope(broken, 0, 0, 2, 3);

    expect(columns[0]).toEqual({ min: 1, max: 1 });
    expect(columns[1]).toEqual({ min: Number.NaN, max: Number.NaN });
    expect(columns[2]).toEqual({ min: 3, max: 3 });
  });

  it("ignores samples older than the span", () => {
    const recent: Sample[] = [
      { t: 0, v: [99] },
      { t: 1_000, v: [99] },
      { t: 9_000, v: [7] },
      { t: 10_000, v: [7] },
    ];
    const columns = envelope(recent, 0, 8_000, 10_000, 1);

    expect(columns[0]).toEqual({ min: 7, max: 7 });
  });

  it("reads the channel it was asked for", () => {
    const columns = envelope([{ t: 0, v: [1, 9] }], 1, -1_000, 0, 1);

    expect(columns[0]).toEqual({ min: 9, max: 9 });
  });

  it("draws a window that ends before the newest sample", () => {
    const all = samples(10, [1], 1_000);
    // A window over the first half must not see the second half.
    const columns = envelope(all, 0, 0, 4_000, 2);
    expect(columns.every((column) => column.max === 1)).toBe(true);
    expect(envelope(all, 0, 4_000, 9_000, 2).length).toBe(2);
  });
});

describe("extent", () => {
  it("covers every column that has a value", () => {
    expect(extent([{ min: -2, max: 1 }, { min: Number.NaN, max: Number.NaN }, { min: 0, max: 3 }])).toEqual({
      min: -2,
      max: 3,
    });
  });

  it("reports a flat trace as one value, not a window", () => {
    expect(extent([{ min: 2, max: 2 }])).toEqual({ min: 2, max: 2 });
  });

  it("answers no samples with null", () => {
    expect(extent([])).toBeNull();
    expect(extent([{ min: Number.NaN, max: Number.NaN }])).toBeNull();
  });
});

describe("fitScale", () => {
  it("fits 0..5 V to whole volts per division, with 0 V inside", () => {
    expect(fitScale(0, 5, 4)).toEqual({ voltsPerDiv: 2, offset: 2 });
  });

  it("gives a dead 0 V trace a scale instead of a claimed window", () => {
    expect(fitScale(0, 0, 4)).toEqual({ voltsPerDiv: 5e-4, offset: 0 });
  });

  it("puts the offset on a whole division, so every gridline is a multiple of the scale", () => {
    for (const [lo, hi] of [
      [0, 5],
      [-12, 3],
      [10.4, 11.6],
      [0, 0.003],
    ]) {
      const { voltsPerDiv, offset } = fitScale(lo, hi, 4);
      expect(Math.abs(offset / voltsPerDiv - Math.round(offset / voltsPerDiv))).toBeLessThan(1e-9);
    }
  });

  it("holds the range with the margin, 0 V included", () => {
    for (const [lo, hi] of [
      [0, 5],
      [-12, 3],
      [10.4, 11.6],
      [0, 0.003],
      [0, 0],
    ]) {
      const { voltsPerDiv, offset } = fitScale(lo, hi, 4);
      const half = (voltsPerDiv * 4) / 2;
      expect(offset - half).toBeLessThanOrEqual(Math.min(lo, 0));
      expect(offset + half).toBeGreaterThanOrEqual(Math.max(hi, 0));
    }
  });
});

describe("formatVoltsPerDiv", () => {
  it("writes the unit the scale is in, without padding a small scale with zeros", () => {
    expect(formatVoltsPerDiv(2)).toBe("2 V");
    expect(formatVoltsPerDiv(0.5)).toBe("500 mV");
    expect(formatVoltsPerDiv(2e-5)).toBe("20 µV");
    expect(formatVoltsPerDiv(5e-4)).toBe("500 µV");
    expect(formatVoltsPerDiv(1e-6)).toBe("1 µV");
  });
});
