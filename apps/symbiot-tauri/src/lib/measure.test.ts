import { describe, expect, it } from "vitest";

import { formatReading, measure } from "./measure";
import type { Sample } from "./scope";

const DT = 10_000; // 10 us in ns

/**
 * 0 to 5 V square at 1 kHz, 50 % duty, high for the first half of each period.
 *
 * One sample past the last period, so a window ending at `periods` ms holds
 * whole periods at both ends: the window is inclusive, and a square cut halfway
 * through makes every integral a little short.
 */
function square(periods: number): Sample[] {
    return Array.from({ length: periods * 100 + 1 }, (_, index) => ({
        t: index * DT,
        v: [index % 100 < 50 ? 5 : 0],
    }));
}

/** `5 * (1 - exp(-t / tau))`, sampled at `DT`. */
function charging(tau: number, steps: number): Sample[] {
    return Array.from({ length: steps }, (_, index) => ({
        t: index * DT,
        v: [5 * (1 - Math.exp((-index * DT * 1e-9) / tau))],
    }));
}

describe("measure", () => {
    it("reads a square's peak, mean and RMS", () => {
        const { reading } = measure(square(4), 0, 0, 4_000_000);
        expect(reading!.peakToPeak).toBeCloseTo(5, 6);
        // A sampled step is one trapezoid wide, so the integrals carry a
        // half-step per edge. A percent is the honest resolution here, and it is
        // what the product claims: a readout, not a calibration.
        expect(Math.abs(reading!.average - 2.5) / 2.5).toBeLessThan(0.01);
        expect(Math.abs(reading!.rms - Math.sqrt(12.5)) / Math.sqrt(12.5)).toBeLessThan(0.01);
    });

    it("reads an RC rise that agrees with the time constant", () => {
        const tau = 1e-3;
        // Seven time constants: `rise` is 10-90 % of the *window's* swing, and
        // `ln 9` converts that to tau only once the window holds the settled
        // value. At four taus the last 10 % is still moving and the estimate is
        // about 7 % low, which is the signal's shape, not the measurement's error.
        const { reading } = measure(charging(tau, 700), 0, 0, 7_000_000);
        const estimated = reading!.rise! / Math.log(9);
        expect(Math.abs(estimated - tau) / tau).toBeLessThan(0.02);
    });

    it("has no rise for a level signal", () => {
        const flat = Array.from({ length: 50 }, (_, index) => ({ t: index * DT, v: [2] }));
        expect(measure(flat, 0, 0, 500_000).reading!.rise).toBeNull();
    });

    it("reads a 1 kHz square's frequency and duty from the same window", () => {
        // Five periods, five rising crossings at 1 ms intervals, four complete
        // cycles between the first and the last.
        const { periodic } = measure(square(5), 0, 0, 5_000_000);
        expect(periodic!.frequency).toBeCloseTo(1_000, 6);
        expect(Math.abs(periodic!.duty - 0.5)).toBeLessThan(0.02);
        expect(periodic!.cycles).toBe(4);
    });

    it("refuses a frequency for a window without two complete cycles", () => {
        const { reading, periodic } = measure(square(1), 0, 0, 1_500_000);
        // The window still describes the signal; it just cannot claim a period.
        expect(reading!.peakToPeak).toBeCloseTo(5, 6);
        expect(periodic).toBeNull();
    });

    it("refuses a frequency for a signal that never repeats", () => {
        expect(measure(charging(1e-3, 300), 0, 0, 3_000_000).periodic).toBeNull();
    });

    it("reads nothing from a window with fewer than two samples", () => {
        // Both halves gate on the same visible list, so one sample answers nothing.
        expect(measure(square(1), 0, 0, 0)).toEqual({ reading: null, periodic: null });
    });
});

describe("formatReading", () => {
    it("writes a voltage in the band the gridline label uses", () => {
        expect(formatReading(2.48, "V")).toBe("2.48 V");
        expect(formatReading(0.00248, "V")).toBe("2.5 mV");
        expect(formatReading(0.00000248, "V")).toBe("2.5 µV");
    });

    it("writes a frequency, a duty and a blank", () => {
        expect(formatReading(1_000, "Hz")).toBe("1.00 kHz");
        expect(formatReading(49.8, "%")).toBe("49.8 %");
        expect(formatReading(Number.NaN, "V")).toBe("—");
    });
});
