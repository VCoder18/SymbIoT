import { useCallback, useEffect, useRef, useState } from "react";

import { Button } from "@/components/ui/button";
import { envelopeCsv, csvName } from "@/lib/csv";
import { formatReading, measure, type Measure } from "@/lib/measure";
import { envelope, extent, fitScale, formatVoltsPerDiv, Ring, stepsPerPaint, type Sample } from "@/lib/scope";
import type { Schematic } from "@/lib/schematic";
import { advanceRun, closeRun, openRun } from "@/lib/solver";
import { Trigger, type TriggerEdge, type TriggerMode } from "@/lib/trigger";

/**
 * The step the engine takes. A capacitor charging through 1 k and 1 uF has a 1ms time constant,
 * so at 10 us a rise is a hundred points and the sweep below is five of them.
 */
const DT = 1e-5;

/** Simulated seconds across the screen. */
const SWEEP = 5e-3;

/**
 * Paints one sweep takes. The axis is simulated time, so a paint that takes longer moves the same distance along it,
 * just less often: the scope never pretends the engine is faster than it is by taking a wider step.
 */
const PAINTS = 60;

/** A cap on one paint's batch, so a dropped frame cannot block the next one. */
const MAX_BATCH = 512;

/** Newest samples kept: four sweeps' worth at this step. */
const CAPACITY = 4096;

/** Drawn columns, one canvas pixel each, so a column is a vertical line. */
const COLUMNS = 640;

const HEIGHT = 168;

/** Grid intervals from the top padding line to the bottom one. */
const DIVISIONS = 4;

const COLORS = ["#2563eb", "#16a34a", "#d97706", "#dc2626"];

/** Samples one window holds: the trigger's re-arm gap and auto timeout scale. */
const WINDOW_SAMPLES = Math.round(SWEEP / DT);

/** Samples after a trigger that the trigger ignores, on top of the window. */
const HOLDOFF = 4;

interface ScopeProps {
  schematic: Schematic;
  /** Changes when the circuit does, and only then: dragging a part must not restart a run. */
  signature: string;
  /** The pins to trace, in order. */
  pins: string[];
}

/** What an open run is, as this view needs to know it. */
interface Held {
    id: number;
    width: number;
    channels: number[];
    labels: string[];
}

export function Scope({ schematic, signature, pins }: ScopeProps) {
    const canvas = useRef<HTMLCanvasElement>(null);
    const ring = useRef(new Ring(CAPACITY));
    const trigger = useRef(new Trigger({ mode: "auto", edge: "rising", level: null, holdoff: HOLDOFF, window: WINDOW_SAMPLES }));
    const shot = useRef<{ at: number; samples: Sample[] } | null>(null);
    /** The window the measurements belong to: hold and a capture do not change between paints. */
    const lastWindow = useRef<{ from: number; end: number; samples: Sample[]; measures: Measure[] } | null>(null);
    const [mode, setMode] = useState<TriggerMode>("auto");
    const [edge, setEdge] = useState<TriggerEdge>("rising");
    /** What the open effect and the loop read: state is for the buttons, this is for the code. */
    const settings = useRef({ mode, edge, level: null as number | null });
    settings.current = { mode, edge, level: null };
    const bounds = useRef<{ min: number, max: number } | null>(null);
    const frozen = useRef<Sample[] | null>(null);
    const current = useRef<Held | null>(null);

    const [held, setHeld] = useState<Held | null>(null);
    const [holding, setHolding] = useState(false);
    const [status, setStatus] = useState("");
    const [attempt, setAttempt] = useState(0);

    /**
     * What the opening effect reads. The effect runs when the circuit changes,
     * not on every render, so the drawing and teh pin list come from here instead of from its dependencies.
     */
    const latest = useRef({ schematic, pins });
    latest.current = { schematic, pins };

    /**
     * The window on screen: what Hold froze, else the trigger's last complete capture, else the newest span.
     *
     * A capture is taken only once the run has produced its right half, and the previous capture stays up until then.
     * That pause is the mechanism: a window whose right half does not exist yet can only be drawn by sliding,
     * and a sliding window is exactly what a trigger is for.
     */
    const view = useCallback(() => {
        const span = SWEEP * 1e9;
        // Hold wins over everything: the frozen samples are the picture, so the
        // window has to end where they end, not where the run has got to.
        const still = frozen.current;
        if (still && still.length > 0) {
            const end = still[still.length - 1].t;
            return { from: end - span, end, samples: still };
        }
        const expired = trigger.current.setup.mode === "auto" && trigger.current.idle > 2 * WINDOW_SAMPLES;
        const captured = expired ? null : shot.current;
        const end = captured ? captured.at + span / 2 : (ring.current.newest?.t ?? 0);
        const from = end - span;
        // The rolling fallback is `window`, which is `between` with the newest
        // end; the capture is `between` the anchor's half-span.
        return { from, end, samples: captured?.samples ?? ring.current.window(span) };
    }, []);

    const draw = useCallback(() => {
        const element = canvas.current;
        const run = current.current;
        const context = element?.getContext("2d");
        if (!element || !context || !run) return;

        const { from, end, samples } = view();
        let cache = lastWindow.current;
        if (cache === null || cache.from !== from || cache.end !== end || cache.samples !== samples) {
            // A held window and a finished capture are the same array with the same
            // ends on every paint, so their numbers cannot change. The rolling window
            // is a new array each paint, so this misses and the readout stays live.
            cache = { from, end, samples, measures: run.channels.map((channel) => measure(samples, channel, from, end)) };
            lastWindow.current = cache;
        }
        const measures = cache.measures;
        const { width, height } = element;
        const pad = 10;

        context.fillStyle = "#f8fafc";
        context.fillRect(0, 0, width, height);

        // One scale for every trace: two voltages on one screen share an axis,
        // the way a hardware scope's channels do unless they are scaled by hand.
        const columns = run.channels.map((_, channel) => envelope(samples, channel, from, end, width));
        const visible = extent(columns.flat());
        bounds.current = visible;
        const scale = fitScale(visible?.min ?? 0, visible?.max ?? 0, DIVISIONS);
        const half = (scale.voltsPerDiv * DIVISIONS) / 2;
        const bottom = scale.offset - half;
        const toY = (value: number) =>
            height - pad - ((value - bottom) / (scale.voltsPerDiv * DIVISIONS)) * (height - 2 * pad);

        context.strokeStyle = "#e2e8f0";
        context.lineWidth = 1;
        for (let rule = 0; rule <= DIVISIONS; rule += 1) {
            const y = pad + ((height - 2 * pad) * rule) / DIVISIONS;
            context.beginPath();
            context.moveTo(0, Math.round(y) + 0.5);
            context.lineTo(width, Math.round(y) + 0.5);
            context.stroke();
        }

        run.labels.forEach((label, channel) => {
            context.strokeStyle = COLORS[channel % COLORS.length];
            context.lineWidth = 1.5;
            context.beginPath();
            columns[channel].forEach((column, x) => {
                if (!Number.isFinite(column.min) || !Number.isFinite(column.max)) return;
                const top = toY(column.max);
                const bottom = Math.max(toY(column.min), top + 1);
                context.moveTo(x + 0.5, top);
                context.lineTo(x + 0.5, bottom);
            });
            context.stroke();

            context.fillStyle = COLORS[channel % COLORS.length];
            context.font = "11px ui-sans-serif, system-ui, sans-serif";
            context.fillText(label, 8, pad + 14 + channel * 13);

            const now = measures[channel];
            const tail = [
                now.reading ? `Vpp ${formatReading(now.reading.peakToPeak, "V")}` : null,
                now.reading ? `RMS ${formatReading(now.reading.rms, "V")}` : null,
                now.periodic ? formatReading(now.periodic.frequency, "Hz") : null,
                now.periodic ? formatReading(now.periodic.duty * 100, "%") : null,
            ].filter((part): part is string => part !== null);

            context.textAlign = "right";
            context.fillText(tail.join(" · "), width - 6, pad + 14 + channel * 13);
            context.textAlign = "left";
        });

        context.fillStyle = "#64748b";
        context.font = "11px ui-sans-serif, system-ui, sans-serif";
        context.fillText(`${formatVoltsPerDiv(scale.voltsPerDiv)}/div`, 8, height - 4);

        // Where zero sits, since the scale alone cannot say which gridline it is.
        context.textAlign = "right";
        context.fillText("0 V", width - 4, toY(0) - 3);
        context.textAlign = "left";
    }, [view]);

    // One run per circuit. Opening it also measures a frame's width and hands over frame 0,
    // the circuit at rest, which is teh trace's first paint.
    useEffect(() => {
        let alive = true;
        let opened: number | null = null;
        // A run that is being replaced must stop being asked for before its close lands:
        // the old advance loop would otherwise report "not open" against the new run's screen.
        current.current = null;
        setHeld(null);
        setStatus("opening");

        void (async () => {
            try {
                const run = await openRun(latest.current.schematic, DT);
                opened = run.id;
                if (!alive) {
                    void closeRun(run.id);
                    return;
                }

                const channels: number[] = [];
                const labels: string[] = [];
                for (const pin of latest.current.pins) {
                    const net = run.pin_to_net[pin];
                    if (net === undefined) continue;
                    channels.push(net);
                    labels.push(pin);
                }
                if (channels.length === 0) {
                    void closeRun(run.id);
                    opened = null;
                    if (alive) setStatus("nothing to trace: select a part, or add a source");
                    return;
                }
                
                const fresh = new Ring(CAPACITY);
                fresh.push([{ t: 0, v: channels.map((channel) => run.x0[channel]) }]);
                ring.current = fresh;
                frozen.current = null;

                trigger.current = new Trigger({ mode: settings.current.mode, edge: settings.current.edge, level: settings.current.level, holdoff: HOLDOFF, window: WINDOW_SAMPLES });
                shot.current = null;

                const ready = { id: run.id, width: run.width, channels, labels };
                current.current = ready;
                if (alive) {
                    setHeld(ready);
                    setStatus("");
                }
            } catch (error) {
                if (!alive) return;
                current.current = null;
                setHeld(null);
                setStatus(String(error));
            }
        })();

        return () => {
            alive = false;
            if (opened !== null) void closeRun(opened);
        };
    }, [signature, attempt]);

    // One advance per paint, and teh next paint is not asked for until this one has come back:
    // the engine is never asked for a batch it has not finished.
    useEffect(() => {
        if (!held) return;
        let alive = true;
        const runId = held.id;

        const loop = async () => {
            while (alive) {
                await new Promise<void>((resolve) => requestAnimationFrame(() => resolve()));
                if (!alive) return;
                if (holding) continue;
                try {
                    const batch = await advanceRun(
                        runId,
                        stepsPerPaint(DT, SWEEP, PAINTS, MAX_BATCH),
                        held.channels
                    );
                    if (!alive || current.current?.id !== runId) return;
                    if (batch.width !== held.width) {
                        throw new Error(`the run is ${held.width} wide and answered ${batch.width}`);
                    }
                    ring.current.push(batch.samples);
                    const mid = bounds.current ? (bounds.current.min + bounds.current.max) / 2 : 0;
                    trigger.current.observe(batch.samples, 0, settings.current.level ?? mid);

                    const span = SWEEP * 1e9;
                    const at = trigger.current.time;
                    const newest = ring.current.newest?.t ?? 0;
                    if (at !== null && newest >= at + span / 2 && shot.current?.at !== at) {
                        shot.current = { at, samples: ring.current.between(at - span / 2, at + span / 2) };
                    }
                    draw();
                } catch (error) {
                    if (!alive || current.current?.id !== runId) return;
                    setStatus(String(error));
                    return;
                }
            }
        };

        void loop();
        return () => {
            alive = false;
        };
    }, [held, holding, draw]);

    return (
        <section className="flex flex-col border-t bg-background" style={{ flex: "0 0 200px" }}>
            <header className="flex items-center gap-2 px-3 py-1 text-xs">
                <span className="font-medium">Scope</span>
                <span className="text-muted-foreground">
                    {status || `${(SWEEP * 1e3).toFixed(1)} ms across, ${(DT * 1e6).toFixed(0)} us per step`}
                </span>
                <span className="ml-auto flex gap-1">
                    <Button
                        size="sm"
                        variant="outline"
                        disabled={!held}
                        onClick={() => {
                            if (holding) {
                                frozen.current = null;
                                setHolding(false);
                            } else {
                                frozen.current = ring.current.freeze();
                                setHolding(true);
                                draw();
                            }
                        }}
                    >
                        {holding ? "Resume" : "Hold"}
                    </Button>
                    <Button size="sm" variant="outline" disabled={!held} onClick={() => {
                        const canvasElement = canvas.current;
                        const run = current.current;
                        if (!canvasElement || !run) return;
                        // The same window `draw` used, from the same function: a file of
                        // "the newest span" while the screen shows a trigger's capture is a file
                        // that does not match the picture.
                        const { from, end, samples } = view();
                        const width = canvasElement.width;
                        const traces = run.labels.map((label, channel) => ({
                            label,
                            columns: envelope(samples, channel, from, end, width),
                        }));
                        const blob = new Blob([envelopeCsv(traces, from, end)], { type: "text/csv" });
                        const url = URL.createObjectURL(blob);
                        const anchor = document.createElement("a");
                        anchor.href = url;
                        anchor.download = csvName(traces, from, end);
                        anchor.click();
                        URL.revokeObjectURL(url);
                    }}>
                        CSV
                    </Button>
                    <Button size="sm" variant="outline" disabled={!held} onClick={() => {
                        const next: TriggerMode = mode === "auto" ? "normal" : mode === "normal" ? "free" : "auto";
                        setMode(next);
                        trigger.current = new Trigger({ mode: next, edge, level: null, holdoff: HOLDOFF, window: WINDOW_SAMPLES });
                        shot.current = null;
                        draw();
                    }}>
                        {mode === "auto" ? "Auto" : mode === "normal" ? "Normal" : "Free"}
                    </Button>
                    <Button size="sm" variant="outline" disabled={!held} onClick={() => {
                        const next: TriggerEdge = edge === "rising" ? "falling" : "rising";
                        setEdge(next);
                        trigger.current = new Trigger({ mode, edge: next, level: null, holdoff: HOLDOFF, window: WINDOW_SAMPLES });
                        shot.current = null;
                        draw();
                    }}>
                        {edge === "rising" ? "↑" : "↓"}
                    </Button>
                    <Button
                        size="sm"
                        variant="outline"
                        onClick={() => setAttempt((value) => value + 1)}
                    >
                        Restart
                    </Button>
                </span>
            </header>
            <canvas
                ref={canvas}
                width={COLUMNS}
                height={HEIGHT}
                style={{ width: "100%", height: HEIGHT }}
                className="block"
            />
        </section>
    );
}