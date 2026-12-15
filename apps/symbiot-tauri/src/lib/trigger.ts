/**
 * The scope's trigger:
 * when the display stops following the newest sample and starts showing one window anchored to a crossing.
 * 
 * The point is that a periodic signal has a repeatable instant in it.
 * Anchoring the window to that instant instead of to "now" is the whole difference between a trace that walks and a trace that stands still.
 * 
 * Nothing here draws and nothing here knows the sweep:
 * the window end is the caller's arithmetic, because the caller is the one that knows the sweep.
 */

import type { Sample } from "./scope";

export type TriggerMode = "free" | "normal" | "auto";

export type TriggerEdge = "rising" | "falling";

export interface TriggerSetup {
    mode: TriggerMode;
    edge: TriggerEdge;
    /**
     * Volts, or null to use the midpoint of the visible range.
     * A fixed level is what a hardware scope's knob sets; the midpoint is the Auto button,
     * and it is the only level that cannot be wrong about a signal the user has not measured yet.
     */
    level: number | null;
    /** Samples ignored after a trigger, so a ringing edge fires once. */
    holdoff: number;
    /**
     * Samples one display window holds. The re-arm gap is at least this long,
     * because a window that is half in the future cannot be shown until the run has produced it:
     * triggering again sooner would restart the capture before the last one was ever displayed.
     */
    window: number;
}

/**
 * The last accepted crossing, and how long ago it was.
 * 
 * `observe` is fed batches that have never been fed before;
 * the previous value is kept here because a crossing is a comparison between two samples and the two can land in different batches.
 */
export class Trigger {
    private at: number | null = null;
    private last: number | null = null;
    private waited = 0;

    constructor(readonly setup: TriggerSetup) {}

    /** The anchor, in nanoseconds, or null when nothing has triggered yet. */
    get time(): number | null {
        return this.at;
    }

    /** Samples since the last trigger: the auto timeout counts these. */
    get idle(): number {
        return this.waited;
    }

    /**
     * Feeds samples not seen before, oldest first, and resolves `level` once.
     * 
     * Returns true when this batch contained an accepted crossing, so the caller can redraw a window it would otherwise leave alone.
     */
    observe(samples: Sample[], channel: number, level: number): boolean {
        if (this.setup.mode === "free") {
            this.waited += samples.length;
            return false;
        }

        let fired = false;
        for (const sample of samples) {
            // Count this sample before asking whether the trigger is armed. The
            // gap is measured from the trigger sample, so the sample a full
            // window later is itself the first one allowed to fire; counting
            // after the test would arm it one sample late and skip every other
            // edge of a signal whose period is the window.
            this.waited += 1;
            const value = sample.v[channel];
            // Holdoff suppresses a *second* crossing, never the first one:
            // a signal that has not triggered yet has nothing to hold off from.
            // The window is the second floor:
            // re-arming before the last sweep was displayed would restart a capture that never finished.
            const armed = this.at === null || this.waited >= this.rearm();
            const crossed =
                this.last !== null &&
                armed &&
                Number.isFinite(value) &&
                (this.setup.edge === "rising"
                    ? this.last < level && value >= level
                    : this.last > level && value <= level);
            if (crossed) {
                this.at = sample.t;
                this.waited = 0;
                fired = true;
            }
            this.last = value;
        }
        return fired;
    }

    /** Forgets the anchor, as a restart does. */
    reset(): void {
        this.at = null;
        this.last = null;
        this.waited = 0;
    }

    /** The gap a second trigger must wait: the ring's noise, and the sweep. */
    private rearm(): number {
        return Math.max(this.setup.holdoff, this.setup.window);
    }
}