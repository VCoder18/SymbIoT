/**
 * The scope's arithmetic: a bounded buffer of samples,
 * the batch size one paint asks for, and the per-column envelope a canvas draws.
 * 
 * Nothing here knows about React or Tauri.
 * The engine hands frames, this turns them into columns, and a componenet draws the columns:
 * every decision that can be wrong about what a trace means lives here, where it can be tested.
 */

/** One instant as the engine sends it: whole nanoseconds, one value per channel. */
export interface Sample {
    t: number;
    v: number[];
}

/**
 * The newest `capacity` samples, oldest dropped.
 * 
 * A paint pushes a batch, so this is an array and not a modulo ring:
 * the draw pass reads it front to back,
 * and dropping from the front of a few thousand references costs less than the wrap arithmetic it would replace.
 * The guarantee is what matters: what a caller reads is always the newest window, never a stale half.
 */
export class Ring {
    private items: Sample[] = [];

    constructor(readonly capacity: number) {
        if (!Number.isInteger(capacity) || capacity < 1) {
            throw new RangeError("a ring needs a whole, positive capacity");
        }
    }

    get length(): number {
        return this.items.length;
    }

    get oldest(): Sample | undefined {
        return this.items[0];
    }

    get newest(): Sample | undefined {
        return this.items[this.items.length - 1];
    }

    push(samples: Sample[]): void {
        for (const sample of samples) this.items.push(sample);
        const excess = this.items.length - this.capacity;
        if (excess > 0) this.items.splice(0, excess);
    }

    /** The samples in the newest `span`, oldest first. */
    window(span: number): Sample[] {
        const newest = this.newest;
        if (!newest || span <= 0) return [];
        const from = newest.t - span;
        return this.items.filter(sample => sample.t >= from);
    }

    clear(): void {
        this.items = [];
    }

    /** A copy, so a held trace stays still while the buffer it came from moves on. */
    freeze(): Sample[] {
        return this.items.map(sample => ({ t: sample.t, v: [...sample.v] }));
    }
}

/**
 * How many steps one paint asks for.
 * 
 * The axis is simulated time, not wall time: a sweep is `sweep` seconds across the screen, spread over `paints` paints.
 * A paint that takes longer therefore moves the trace at teh same rate of simulated seconds per paint, just less often
 * the scope never pretends the engine is faster than it is by taking a wider step, because a wider step is a different answer.
 * 
 * Whole steps, at least one, and never more than `max`:
 * a frame the browser dropped must not come back as a batch that blocks the next paint.
 */

export function stepsPerPaint(
    dt: number,
    sweep: number,
    paints: number,
    max: number
): number {
    const limit = Math.max(1, Math.floor(max));
    if (dt <= 0 || sweep <= 0 || paints < 1) return 1;
    const wanted = Math.round(sweep / dt / paints);
    return Math.min(Math.max(1, wanted), limit);
}

/** One column's vertical extent, in the channel's own units. */
export interface Column {
    min: number;
    max: number;
}

/**
 * The visible span split into `columns` equal slices of time, each reporting the lowest and highest sample that landed in it.
 * 
 * That pair per column is the whole point of a scope: a column can hold more samples than there are pixels,
 * and drawing each sample would draw the same pixel over and over, so what is kept is the envelope and not the samples.
 * 
 * A column with no sample is `NaN`/`NaN` rather than zero.
 * An empty slice is not a value at zero, and a canvas that drew it would invent a trace that is not there.
 */
export function envelope(
    samples: Sample[],
    channel: number,
    span: number,
    columns: number,
): Column[] {
    const out: Column[] = Array.from({ length: Math.max(0, Math.floor(columns)) }, () => ({ min: Number.NaN, max: Number.NaN }));
    const newest = samples[samples.length - 1];
    if (!newest || span <= 0 || out.length === 0) return out;

    const from = newest.t - span;
    for (const sample of samples) {
        if (sample.t < from) continue;
        const value = sample.v[channel];
        if (!Number.isFinite(value)) continue;
        const index = Math.min(
            out.length - 1,
            Math.max(0, Math.floor(((sample.t - from) / span) * out.length))
        );
        const column = out[index];
        column.min = Number.isFinite(column.min) ? Math.min(column.min, value) : value;
        column.max = Number.isFinite(column.max) ? Math.max(column.max, value) : value;
    }
    return out;
}

/**
 * The vertical range a set of columns needs to be drawn.
 * 
 * `minimum` is a floor on the height, not decoration:
 * a trace that has not moved yet would otherwise be a range of zero, and every point would divide by it.
 * A flat trace is drawn as a flat line in the middle, which is what it is.
 */
export function extent(
    columns: Column[],
    minimum = 1e-3,
): { min: number; max: number } {
    let min = Number.POSITIVE_INFINITY;
    let max = Number.NEGATIVE_INFINITY;
    for (const column of columns) {
        if (!Number.isFinite(column.min) || !Number.isFinite(column.max)) continue;
        min = Math.min(min, column.min);
        max = Math.max(max, column.max);
    }
    if (!Number.isFinite(min) || !Number.isFinite(max)) {
        return { min: -minimum / 2, max: minimum / 2 };
    }
    if (max - min < minimum) {
        const mid = (min + max) / 2;
        return { min: mid - minimum / 2, max: mid + minimum / 2 };
    }
    return { min, max };
}