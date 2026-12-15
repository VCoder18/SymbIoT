/**
 * What a trace is worth, from the samples rather than from the columns.
 *
 * One entry point, because the two answers share their input: the window is
 * filtered once, its bounds are found once, and `periodic` reads the same
 * midpoint and swing the reading did. Frequency and duty still refuse to answer
 * unless the window holds complete cycles — a frequency invented from one and a
 * half periods is a number that looks like a measurement, which is worse than a
 * blank.
 */

import { voltBand, type Sample } from "./scope";

export interface Reading {
    min: number;
    max: number;
    peakToPeak: number;
    average: number;
    rms: number;
    /** 10 % to 90 % of the first rising edge in the window, in seconds. */
    rise: number | null;
}

export interface Periodic {
    /** Cycles per second, from the mean period of the complete cycles. */
    frequency: number;
    /** Fraction of a period spent above the midpoint, 0..1. */
    duty: number;
    /** Complete cycles the two numbers were computed over. */
    cycles: number;
}

export interface Measure {
    /** Null when the window holds fewer than two finite samples. */
    reading: Reading | null;
    /** Null unless the window holds complete, evenly spaced cycles. */
    periodic: Periodic | null;
}

/**
 * Everything the readout says about one channel at one window.
 *
 * The mean and RMS are integrated over time, not counted per sample: a run that
 * landed a short step on an event has one sample that stands for less time than
 * its neighbours, and a sample-count statistic would give it the same weight.
 * The integration is the trapezoid over `(t, v)` and needs no uniform grid.
 *
 * `min` and `max` are found while the window is filtered and handed to both
 * halves: a second pass for the bounds was the same samples counted twice, and
 * the midpoint `periodic` needs is `(min + max) / 2` of the very bounds the
 * reading reports.
 */
export function measure(samples: Sample[], channel: number, from: number, to: number): Measure {
    const visible: Sample[] = [];
    let min = Number.POSITIVE_INFINITY;
    let max = Number.NEGATIVE_INFINITY;
    for (const sample of samples) {
        if (sample.t < from || sample.t > to) continue;
        const value = sample.v[channel];
        if (!Number.isFinite(value)) continue;
        visible.push(sample);
        min = Math.min(min, value);
        max = Math.max(max, value);
    }
    if (visible.length < 2) return { reading: null, periodic: null };

    let area = 0;
    let square = 0;
    for (let index = 1; index < visible.length; index += 1) {
        const previous = visible[index - 1];
        const value = visible[index].v[channel];
        const dt = (visible[index].t - previous.t) * 1e-9;
        area += ((previous.v[channel] + value) / 2) * dt;
        square += ((previous.v[channel] ** 2 + value ** 2) / 2) * dt;
    }

    const seconds = (visible[visible.length - 1].t - visible[0].t) * 1e-9;
    if (!(seconds > 0)) return { reading: null, periodic: null };

    return {
        reading: {
            min,
            max,
            peakToPeak: max - min,
            average: area / seconds,
            rms: Math.sqrt(square / seconds),
            rise: riseTime(visible, channel, min, max),
        },
        periodic: periodicOf(visible, channel, min, max),
    };
}

/**
 * The first 10 % to 90 % crossing of the window's own swing.
 *
 * Interpolated between the two samples that bracket each level, because the
 * levels almost never land on a sample and a nearest-sample answer is off by up
 * to one step — which on a 1 ms time constant read at 10 us is 1 %.
 *
 * `rise / ln 9` is the time constant only when the window holds the settled
 * value: 10-90 % of a swing that is still moving is a smaller interval than
 * 10-90 % of the swing the signal is heading for. A window that cuts a charge
 * short reports the rise it saw, not a time constant it cannot know.
 */
function riseTime(visible: Sample[], channel: number, min: number, max: number): number | null {
    const low = min + 0.1 * (max - min);
    const high = min + 0.9 * (max - min);
    const cross = (level: number): number | null => {
        for (let index = 1; index < visible.length; index += 1) {
            const a = visible[index - 1];
            const b = visible[index];
            const before = a.v[channel];
            const after = b.v[channel];
            if (before <= level && after >= level && after > before) {
                const share = (level - before) / (after - before);
                return a.t + share * (b.t - a.t);
            }
        }
        return null;
    };
    const start = cross(low);
    const end = cross(high);
    return start === null || end === null || end <= start ? null : (end - start) * 1e-9;
}

/**
 * Frequency and duty, over complete cycles only, from a window already filtered.
 *
 * The level is the midpoint of `min` and `max` and the band is 5 % of their
 * swing on each side, so a signal with ripple around the midpoint counts one
 * crossing rather than a burst. Fewer than two complete cycles, a period shorter
 * than twelve samples, or a period that varies by more than two samples between
 * cycles all suppress the answer: the reference refuses in those cases and so
 * does this.
 */
function periodicOf(visible: Sample[], channel: number, min: number, max: number): Periodic | null {
    if (visible.length < 3) return null;

    const swing = max - min;
    if (!(swing > 0)) return null;
    const mid = (min + max) / 2;
    const band = 0.05 * swing;

    const crossings: number[] = [];
    let high = visible[0].v[channel] > mid;
    for (const sample of visible) {
        const value = sample.v[channel];
        if (!high && value > mid + band) {
            high = true;
            crossings.push(sample.t);
        } else if (high && value < mid - band) {
            high = false;
        }
    }

    if (crossings.length < 3) return null;
    const periods = crossings.slice(1).map((time, index) => time - crossings[index]);
    const mean = periods.reduce((sum, period) => sum + period, 0) / periods.length;

    const interval = (visible[visible.length - 1].t - visible[0].t) / (visible.length - 1);
    const deviation = Math.sqrt(
        periods.reduce((sum, period) => sum + (period - mean) ** 2, 0) / periods.length,
    );
    if (mean / interval < 12 || deviation / interval > 2) return null;

    let highTime = 0;
    for (let index = 1; index < visible.length; index += 1) {
        const a = visible[index - 1];
        const b = visible[index];
        // Only between the first and last rising crossing: the runs before and
        // after belong to cycles the window only half holds.
        if (b.t <= crossings[0] || a.t >= crossings[crossings.length - 1]) continue;
        if ((a.v[channel] + b.v[channel]) / 2 > mid) highTime += b.t - a.t;
    }

    return {
        frequency: 1e9 / mean,
        duty: highTime / (crossings[crossings.length - 1] - crossings[0]),
        cycles: periods.length,
    };
}

/** `2.48 V`, `1.00 kHz`, `49.8 %` — a unit that follows the value. */
export function formatReading(value: number, unit: "V" | "Hz" | "%"): string {
    if (!Number.isFinite(value)) return "—";
    if (unit === "%") return `${value.toFixed(1)} %`;
    if (unit === "V") {
        // The same band table the gridline label uses: a reading and the scale
        // it is read against must not disagree about where V becomes mV.
        const { scale, suffix, digits } = voltBand(value);
        return `${(value * scale).toFixed(digits)} ${suffix}`;
    }
    if (Math.abs(value) >= 1e3) return `${(value / 1e3).toFixed(2)} kHz`;
    return `${value.toFixed(1)} Hz`;
}
