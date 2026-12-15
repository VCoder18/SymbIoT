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

    /** The samples in `[from, to]`, oldest first. */
    between(from: number, to: number): Sample[] {
        return this.items.filter(sample => sample.t >= from && sample.t <= to);
    }

    /** The samples in the newest `span`, oldest first. */
    window(span: number): Sample[] {
        const newest = this.newest;
        if (!newest || span <= 0) return [];
        return this.between(newest.t - span, newest.t);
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
    from: number,
    to: number,
    columns: number,
): Column[] {
    const out: Column[] = Array.from({ length: Math.max(0, Math.floor(columns)) }, () => ({ min: Number.NaN, max: Number.NaN }));
    const span = to - from;
    if (!(span > 0) || out.length === 0) return out;

    for (const sample of samples) {
        if (sample.t < from || sample.t > to) continue;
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
 * The lowest and highest sample in a set of columns, or `null` when none of them holds a value.
 * 
 * Raw bounds, not a window to draw in: a flat trace reports `min == max`, and turning
 * a pair of bounds into a scale is `fitScale`'s job.
 */
export function extent(columns: Column[]): { min: number; max: number } | null {
    let min = Number.POSITIVE_INFINITY;
    let max = Number.NEGATIVE_INFINITY;
    for (const column of columns) {
        if (!Number.isFinite(column.min) || !Number.isFinite(column.max)) continue;
        min = Math.min(min, column.min);
        max = Math.max(max, column.max);
    }
    if (!Number.isFinite(min) || !Number.isFinite(max)) return null;
    return { min, max };
}

/**
 * The vertical scale the samples are drawn at, as a scope's Auto button sets it.
 * 
 * Volts per division on a 1-2-5 ladder, not the min/max of the window.
 * A readout that prints the window has to invent a width for a flat trace, and the
 * invented width then reads like a measurement: half a millivolt of padding becomes "0.001 V".
 * A scale cannot make that mistake - it says what one division is worth and lets the grid say the rest.
 * 
 * The range always includes 0 V, as a DC-coupled scope does, so a supply reads as a
 * flat line at its voltage instead of its ripple filling the screen. 20% of margin keeps
 * the trace off the edges, and the offset sits on a whole division so every gridline is
 * a multiple of `voltsPerDiv`.
 */
export function fitScale(
    lo: number,
    hi: number,
    divisions: number,
): { voltsPerDiv: number; offset: number } {
    const a = Math.min(Number.isFinite(lo) ? lo : 0, 0);
    const b = Math.max(Number.isFinite(hi) ? hi : 0, 0);
    const span = Math.max(b - a, 1e-3) * 1.2;
    const raw = span / Math.max(1, divisions);
    const decade = Math.pow(10, Math.floor(Math.log10(raw)));
    const step = [1, 2, 5, 10].find((multiple) => multiple * decade >= raw - 1e-12)! * decade;
    // `|| 0`: a centre that rounds to -0 is 0.
    const offset = Math.round((a + b) / 2 / step) * step || 0;
    return { voltsPerDiv: step, offset };
}

/**
 * The prefix a value in volts is written in.
 *
 * The band decides the unit and the scale; the caller decides the precision,
 * because a gridline is a ladder step and a reading is a measurement.
 */
export function voltBand(volts: number): { scale: number; suffix: "V" | "mV" | "µV"; digits: number } {
    const magnitude = Math.abs(volts);
    // Zero is volts, not microvolts: a band chosen by magnitude alone puts a
    // reading of 0 V in the smallest unit the table has.
    if (magnitude === 0 || magnitude >= 1) return { scale: 1, suffix: "V", digits: 2 };
    if (magnitude >= 1e-3) return { scale: 1e3, suffix: "mV", digits: 1 };
    return { scale: 1e6, suffix: "µV", digits: 1 };
}

/**
 * Volts per division as a scope writes it: `2 V`, `500 mV`, `20 µV`.
 * 
 * The unit follows the scale instead of a fixed number of decimals: 0.0005 V printed
 * at three decimals says `0.001`, which is exactly how an axis floor used to leak into
 * the readout as if it were a measurement.
 */
export function formatVoltsPerDiv(volts: number): string {
    const { scale, suffix } = voltBand(volts);
    return `${trim((volts * scale).toPrecision(6))} ${suffix}`;
}

function trim(digits: string): string {
    return digits.includes(".") ? digits.replace(/\.?0+$/, "") : digits;
}