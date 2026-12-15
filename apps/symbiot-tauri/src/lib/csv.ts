/**
 * The scope's CSV: one row per drawable column, min and max per trace.
 *
 * This is a claim about what is on screen, not about the simulation: the canvas
 * draws one vertical line per column from the lowest to the highest sample that
 * landed in it, and the file says the same thing in the same order. Two time
 * columns, not one: a row is an interval, not an instant. Numbers are written so
 * they read back as the same `f64`, an empty column is an empty pair of fields,
 * and lines end in `\n` as the reference's export does.
 */

import type { Column } from "./scope";

export interface Trace {
    label: string;
    columns: Column[];
}

/** A field that reads back as the same number, or empty when there is none. */
function field(value: number): string {
    return Number.isFinite(value) ? String(value) : "";
}

/**
 * `from` and `to` are nanoseconds from the run's start; the per-column bounds
 * are computed on the same `from + i * (to - from) / n` grid the envelope used,
 * so a row can be matched to the column it came from.
 */
export function envelopeCsv(traces: Trace[], from: number, to: number): string {
    const columns = Math.max(0, ...traces.map((trace) => trace.columns.length));
    const span = to - from;

    const head = ["t_start_ns", "t_end_ns"];
    for (const trace of traces) head.push(`${trace.label} min`, `${trace.label} max`);
    const lines = [head.join(",")];

    for (let index = 0; index < columns; index += 1) {
        const start = Math.round(from + (span * index) / columns);
        const end = Math.round(from + (span * (index + 1)) / columns);
        const row = [String(start), String(end)];
        for (const trace of traces) {
            const column = trace.columns[index];
            row.push(field(column?.min ?? Number.NaN), field(column?.max ?? Number.NaN));
        }
        lines.push(row.join(","));
    }
    return `${lines.join("\n")}\n`;
}

/** A name that says what is in the file: traces and window. */
export function csvName(traces: Trace[], from: number, to: number): string {
    const window = `${Math.round((to - from) / 1000)}us`;
    return `scope-${traces.length}ch-${window}.csv`;
}
