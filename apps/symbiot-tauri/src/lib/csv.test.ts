import { describe, expect, it } from "vitest";

import { envelopeCsv } from "./csv";

describe("envelopeCsv", () => {
    it("writes one row per column, in columns, with empty fields for a gap", () => {
        const csv = envelopeCsv(
            [
                { label: "vc", columns: [{ min: 0, max: 1 }, { min: Number.NaN, max: Number.NaN }] },
                { label: "vin", columns: [{ min: 0.1, max: 0.2 }, { min: 0.3, max: 0.4 }] },
            ],
            0,
            1_000,
        );
        const rows = csv.trim().split("\n");
        expect(rows[0]).toBe("t_start_ns,t_end_ns,vc min,vc max,vin min,vin max");
        expect(rows[1]).toBe("0,500,0,1,0.1,0.2");
        expect(rows[2]).toBe("500,1000,,,0.3,0.4");
        expect(csv.endsWith("\n")).toBe(true);
    });

    it("writes a value that reads back as the same number", () => {
        const csv = envelopeCsv([{ label: "v", columns: [{ min: 1 / 3, max: 2 / 3 }] }], 0, 1);
        const field = csv.trim().split("\n")[1].split(",")[2];
        expect(Number(field)).toBe(1 / 3);
    });
});
