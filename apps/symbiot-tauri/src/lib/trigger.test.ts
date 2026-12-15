import { describe, expect, it } from "vitest";

import type { Sample } from "./scope";
import { Trigger } from "./trigger";

/** A 1 kHz square at 10 us steps: 100 samples a period, high for the first half. */
function square(periods: number): Sample[] {
    const samples: Sample[] = [];
    for (let index = 0; index < periods * 100; index += 1) {
        samples.push({ t: index * 10_000, v: [index % 100 < 50 ? 5 : 0] });
    }
    return samples;
}

describe("Trigger", () => {
    it("fires on every rising edge, one period apart", () => {
        const trigger = new Trigger({ mode: "normal", edge: "rising", level: 2.5, holdoff: 4, window: 100 });
        const fired: number[] = [];
        // Fed in batches that straddle an edge, because a crossing is a
        // comparison between two samples and the two can land in different ones.
        const all = square(5);
        for (let start = 0; start < all.length; start += 50) {
            const before = trigger.time;
            trigger.observe(all.slice(start, start + 50), 0, 2.5);
            if (trigger.time !== null && trigger.time !== before) fired.push(trigger.time);
        }

        expect(fired.length).toBeGreaterThan(3);
        const periods = fired.slice(1).map((time, index) => time - fired[index]);
        for (const period of periods) expect(period).toBe(1_000_000);
    });

    it("never fires on a level the signal does not reach", () => {
        const trigger = new Trigger({ mode: "auto", edge: "rising", level: 2.5, holdoff: 4, window: 100 });
        trigger.observe(square(3).map((sample) => ({ t: sample.t, v: [0] })), 0, 2.5);
        expect(trigger.time).toBeNull();
    });

    it("holds off after a trigger", () => {
        // A signal that crosses twice in three samples must fire once.
        const samples: Sample[] = [
            { t: 0, v: [0] },
            { t: 10_000, v: [3] },
            { t: 20_000, v: [0] },
            { t: 30_000, v: [3] },
        ];
        const trigger = new Trigger({ mode: "normal", edge: "rising", level: 2.5, holdoff: 4, window: 100 });
        trigger.observe(samples, 0, 2.5);
        expect(trigger.time).toBe(10_000);
    });

    it("re-arms only after a full window", () => {
        // An edge every 20 samples with a 100-sample window: one trigger per
        // sweep, not one per edge. Without the window floor the capture restarts
        // before its right half exists and the trace never stands still.
        const fast: Sample[] = Array.from({ length: 300 }, (_, index) => ({
            t: index * 10_000,
            v: [index % 20 < 10 ? 5 : 0],
        }));
        const trigger = new Trigger({ mode: "normal", edge: "rising", level: 2.5, holdoff: 0, window: 100 });

        const fired: number[] = [];
        for (const sample of fast) {
            const before = trigger.time;
            trigger.observe([sample], 0, 2.5);
            if (trigger.time !== null && trigger.time !== before) fired.push(trigger.time);
        }

        expect(fired).toHaveLength(3);
        expect(fired[1] - fired[0]).toBeGreaterThanOrEqual(1_000_000);
    });
});
