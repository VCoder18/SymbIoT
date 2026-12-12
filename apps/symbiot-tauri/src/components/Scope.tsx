import { useCallback, useEffect, useRef, useState } from "react";

import { Button } from "@/components/ui/button";
import { envelope, extent, fitScale, formatVoltsPerDiv, Ring, stepsPerPaint, type Sample } from "@/lib/scope";
import type { Schematic } from "@/lib/schematic";
import { advanceRun, closeRun, openRun } from "@/lib/solver";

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

    const draw = useCallback(() => {
        const element = canvas.current;
        const run = current.current;
        const context = element?.getContext("2d");
        if (!element || !context || !run) return;

        const span = SWEEP * 1e9;
        const samples = frozen.current ?? ring.current.window(span);
        const { width, height } = element;
        const pad = 10;

        context.fillStyle = "#f8fafc";
        context.fillRect(0, 0, width, height);

        // One scale for every trace: two voltages on one screen share an axis,
        // the way a hardware scope's channels do unless they are scaled by hand.
        const columns = run.channels.map((_, channel) => envelope(samples, channel, span, width));
        const bounds = extent(columns.flat());
        const scale = fitScale(bounds?.min ?? 0, bounds?.max ?? 0, DIVISIONS);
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
        });

        context.fillStyle = "#64748b";
        context.font = "11px ui-sans-serif, system-ui, sans-serif";
        context.fillText(`${formatVoltsPerDiv(scale.voltsPerDiv)}/div`, 8, height - 4);

        // Where zero sits, since the scale alone cannot say which gridline it is.
        context.textAlign = "right";
        context.fillText("0 V", width - 4, toY(0) - 3);
        context.textAlign = "left";
    }, []);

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