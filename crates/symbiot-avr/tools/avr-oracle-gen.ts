// Oracle fixture generator: runs the reference AVR core through tsx and
// records the state after each case into tests/fixtures/instructions.json.
//
// Usage, from the repository root:
//   npx --yes tsx --tsconfig <reference-clone>/tsconfig.json \
//     crates/symbiot-avr/tools/avr-oracle-gen.ts <reference-clone>
//
// <reference-clone> is the local checkout under references/ that contains
// src/index.ts and src/utils/assembler.ts. Its tsconfig lowers class fields
// so parameter properties are assigned before field initializers. The fixture
// is committed, so this script only runs when the case list or the reference
// changes.
import { writeFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';

const cloneRoot = process.argv[2];
if (!cloneRoot) {
  console.error('usage: tsx crates/symbiot-avr/tools/avr-oracle-gen.ts <reference-clone>');
  process.exit(2);
}

const require = createRequire(import.meta.url);
const { CPU, avrInstruction } = require(resolve(cloneRoot, 'src/index.ts'));
const { assemble } = require(resolve(cloneRoot, 'src/utils/assembler.ts'));

const SREG = 95;
const SP = 93;
const SPH = 94;
const SREG_C = 0x01;
const SREG_Z = 0x02;
const SREG_N = 0x04;
const SREG_V = 0x08;
const SREG_S = 0x10;
const SREG_H = 0x20;
const SREG_T = 0x40;
const SREG_I = 0x80;

type Patch = [number, number];

interface CaseDef {
  name: string;
  asm: string | string[];
  steps?: number;
  flashWords?: number;
  sramBytes?: number;
  init?: Patch[];
  flashWordsPatch?: Patch[];
  flashBytesPatch?: Patch[];
  wdr?: boolean;
}

interface OutCase {
  name: string;
  asm: string[];
  steps: number;
  flash_words: number;
  sram_bytes: number;
  program: number[];
  flash_patches: Patch[];
  init: Patch[];
  wdr?: boolean;
  expect: { pc: number; cycles: number; changed: Patch[] };
}

const X = 26;
const Y = 28;
const Z = 30;
const RAMPZ = 0x5b;
const EIND = 0x5c;

function w16(addr: number, value: number): Patch[] {
  return [
    [addr, value & 0xff],
    [addr + 1, (value >> 8) & 0xff],
  ];
}

function collect(defs: CaseDef[]): OutCase[] {
  return defs.map((def) => {
    const lines = Array.isArray(def.asm) ? def.asm : [def.asm];
    const { bytes, errors } = assemble(lines.join('\n'));
    if (errors.length) {
      throw new Error('Assembly failed for "' + def.name + '": ' + errors.join('; '));
    }
    const flashWords = def.flashWords ?? 0x8000;
    const sramBytes = def.sramBytes ?? 8192;
    const progMem = new Uint16Array(flashWords);
    for (let i = 0; i + 1 < bytes.length; i += 2) {
      progMem[i >> 1] = bytes[i] | (bytes[i + 1] << 8);
    }
    const program = Array.from(progMem.slice(0, Math.ceil(bytes.length / 2)));
    for (const [idx, val] of def.flashWordsPatch ?? []) {
      progMem[idx] = val & 0xffff;
    }
    const progBytes = new Uint8Array(progMem.buffer);
    for (const [addr, val] of def.flashBytesPatch ?? []) {
      progBytes[addr] = val & 0xff;
    }
    const flashPatches: Patch[] = [];
    for (let i = 0; i < flashWords; i++) {
      if (progMem[i] !== (i < program.length ? program[i] : 0)) {
        flashPatches.push([i, progMem[i]]);
      }
    }

    const cpu = new CPU(progMem, sramBytes);
    const init = def.init ?? [];
    for (const [addr, val] of init) {
      cpu.data[addr] = val & 0xff;
    }
    const initial = Array.from(cpu.data);
    let wdrCalled = false;
    cpu.onWatchdogReset = () => {
      wdrCalled = true;
    };
    const steps = def.steps ?? 1;
    for (let i = 0; i < steps; i++) {
      avrInstruction(cpu);
    }
    if (def.wdr && !wdrCalled) {
      throw new Error('WDR callback not called for ' + def.name);
    }
    const final = Array.from(cpu.data);
    const changed: Patch[] = [];
    for (let a = 0; a < final.length; a++) {
      if (final[a] !== initial[a]) {
        changed.push([a, final[a]]);
      }
    }
    const out: OutCase = {
      name: def.name,
      asm: lines,
      steps,
      flash_words: flashWords,
      sram_bytes: sramBytes,
      program,
      flash_patches: flashPatches,
      init,
      expect: { pc: cpu.pc, cycles: cpu.cycles, changed },
    };
    if (def.wdr) out.wdr = true;
    return out;
  });
}

// ---------------------------------------------------------------------------
// The reference test suite cases (transcribed from the reference's
// instruction spec). Names are kept short and descriptive.
// ---------------------------------------------------------------------------

const specCases: CaseDef[] = [
  { name: 'ADC r0,r1 carry on', asm: 'ADC r0, r1', init: [[0, 10], [1, 20], [SREG, SREG_C]] },
  { name: 'ADC r0,r1 carry overflow', asm: 'ADC r0, r1', init: [[0, 10], [1, 245], [SREG, SREG_C]] },
  { name: 'ADD r0,r1 overflow', asm: 'ADD r0, r1', init: [[0, 11], [1, 245]] },
  { name: 'ADD r0,r1 with carry in sreg', asm: 'ADD r0, r1', init: [[0, 11], [1, 244], [SREG, SREG_C]] },
  { name: 'ADD r0,r1 with carry in sreg and overflow', asm: 'ADD r0, r1', init: [[0, 11], [1, 245], [SREG, SREG_C]] },
  { name: 'BCLR 2', asm: 'BCLR 2', init: [[SREG, 0xff]] },
  { name: 'BLD r4,7', asm: 'BLD r4, 7', init: [[4, 0x15], [SREG, 0x40]] },
  { name: 'BRBC 0,+8 clear', asm: 'BRBC 0, +8', init: [[SREG, SREG_V]] },
  { name: 'BRBC 0,+8 set', asm: 'BRBC 0, +8', init: [[SREG, SREG_C]] },
  { name: 'BRBS 3,92 set', asm: 'BRBS 3, 92', init: [[SREG, SREG_V]] },
  { name: 'BRBS 3,-4 set (two steps)', asm: 'BRBS 3, -4', steps: 2, init: [[SREG, SREG_V]] },
  { name: 'BRBS 3,-4 clear', asm: 'BRBS 3, -4', init: [[SREG, 0]] },
  { name: 'CALL 0xb8', asm: 'CALL 0xb8', init: [[SPH, 0], [SP, 150]] },
  { name: 'CALL 0xb8 22-bit', asm: 'CALL 0xb8', flashWords: 0x20000, init: [[SPH, 0], [SP, 150]] },
  { name: 'CBI 0x0c,5', asm: 'CBI 0x0c, 5', init: [[0x2c, 0xff]] },
  { name: 'CPC r27,r18', asm: 'CPC r27, r18', init: [[18, 1], [27, 1]] },
  { name: 'CPC r24,r1 zero with carry', asm: 'CPC r24, r1', init: [[1, 0], [24, 0], [SREG, SREG_I | SREG_C]] },
  { name: 'CPI r26,0x9', asm: 'CPI r26, 0x9', init: [[26, 8]] },
  { name: 'CPSE r2,r3 not equal', asm: 'CPSE r2, r3', init: [[2, 10], [3, 11]] },
  { name: 'CPSE r2,r3 equal', asm: 'CPSE r2, r3', init: [[2, 10], [3, 10]] },
  { name: 'CPSE r2,r3 equal before two-word', asm: ['CPSE r2, r3', 'CALL 8'], init: [[2, 10], [3, 10]] },
  { name: 'EICALL 22-bit', asm: 'EICALL', flashWords: 0x20000, init: [[SPH, 0], [SP, 0x80], [EIND, 1], ...w16(Z, 0x1234)] },
  { name: 'EIJMP 22-bit', asm: 'EIJMP', flashWords: 0x20000, init: [[EIND, 1], ...w16(Z, 0x1040)] },
  { name: 'ELPM', asm: 'ELPM', flashWords: 0x20000, init: [[Z, 0x50], [RAMPZ, 2]], flashBytesPatch: [[0x20050, 0x62]] },
  { name: 'ELPM r5,Z', asm: 'ELPM r5, Z', flashWords: 0x20000, init: [[Z, 0x11], [RAMPZ, 1]], flashBytesPatch: [[0x10011, 0x99]] },
  { name: 'ELPM r6,Z+ wrap', asm: 'ELPM r6, Z+', flashWords: 0x20000, init: [...w16(Z, 0xffff), [RAMPZ, 2]], flashBytesPatch: [[0x2ffff, 0x22]] },
  { name: 'ELPM r6,Z+ rampz clamp', asm: 'ELPM r6, Z+', flashWords: 0x20000, init: [...w16(Z, 0xffff), [RAMPZ, 3]] },
  { name: 'ICALL', asm: 'ICALL', init: [[SPH, 0], [SP, 0x80], ...w16(Z, 0x2020)] },
  { name: 'ICALL 22-bit', asm: 'ICALL', flashWords: 0x20000, init: [[SPH, 0], [SP, 0x80], ...w16(Z, 0x2020)] },
  { name: 'IJMP', asm: 'IJMP', init: w16(Z, 0x1040) },
  { name: 'IN r5,0xb', asm: 'IN r5, 0xb', init: [[0x2b, 0xaf]] },
  { name: 'INC r5 0x7f', asm: 'INC r5', init: [[5, 0x7f]] },
  { name: 'INC r5 0xff', asm: 'INC r5', init: [[5, 0xff]] },
  { name: 'JMP 0xb8', asm: 'JMP 0xb8' },
  { name: 'LAC Z,r19', asm: 'LAC Z, r19', init: [[19, 0x02], ...w16(Z, 0x100), [0x100, 0x96]] },
  { name: 'LAS Z,r17', asm: 'LAS Z, r17', init: [[17, 0x11], [Z, 0x80], [0x80, 0x44]] },
  { name: 'LAT Z,r0', asm: 'LAT Z, r0', init: [[0, 0x33], [Z, 0x80], [0x80, 0x66]] },
  { name: 'LD r1,X', asm: 'LD r1, X', init: [[0x100, 0x15], ...w16(X, 0x100)] },
  { name: 'LD r17,X+', asm: 'LD r17, X+', init: [[0x100, 0x15], ...w16(X, 0x100)] },
  { name: 'LD r1,-X', asm: 'LD r1, -X', init: [[0x98, 0x22], ...w16(X, 0x99)] },
  { name: 'LD r8,Y', asm: 'LD r8, Y', init: [[0x100, 0x15], ...w16(Y, 0x100)] },
  { name: 'LD r3,Y+', asm: 'LD r3, Y+', init: [[0x100, 0x15], ...w16(Y, 0x100)] },
  { name: 'LD r0,-Y', asm: 'LD r0, -Y', init: [[0x98, 0x22], ...w16(Y, 0x99)] },
  { name: 'LDD r4,Y+2', asm: 'LDD r4, Y+2', init: [[0x82, 0x33], ...w16(Y, 0x80)] },
  { name: 'LD r5,Z', asm: 'LD r5, Z', init: [[0xcc, 0xf5], ...w16(Z, 0xcc)] },
  { name: 'LD r7,Z+', asm: 'LD r7, Z+', init: [[0x100, 0x25], ...w16(Z, 0x100)] },
  { name: 'LD r0,-Z', asm: 'LD r0, -Z', init: [[0x9e, 0x66], ...w16(Z, 0x9f)] },
  { name: 'LDD r15,Z+31', asm: 'LDD r15, Z+31', init: [[0x9f, 0x33], ...w16(Z, 0x80)] },
  { name: 'LDI r28,0xff', asm: 'LDI r28, 0xff' },
  { name: 'LDS r5,0x150', asm: 'LDS r5, 0x150', init: [[0x150, 0x7a]] },
  { name: 'LPM', asm: 'LPM', flashWordsPatch: [[0x40, 0xa0]], init: [[Z, 0x80]] },
  { name: 'LPM r2,Z', asm: 'LPM r2, Z', flashWordsPatch: [[0x40, 0xa0]], init: [[Z, 0x80]] },
  { name: 'LPM r1,Z+', asm: 'LPM r1, Z+', flashWordsPatch: [[0x40, 0xa0]], init: [[Z, 0x80]] },
  { name: 'LSR r7', asm: 'LSR r7', init: [[7, 0x45]] },
  { name: 'MOV r7,r8', asm: 'MOV r7, r8', init: [[8, 0x45]] },
  { name: 'MOVW r26,r22', asm: 'MOVW r26, r22', init: [[22, 0x45], [23, 0x9a]] },
  { name: 'MUL r5,r6', asm: 'MUL r5, r6', init: [[5, 100], [6, 5]] },
  { name: 'MUL r5,r6 big', asm: 'MUL r5, r6', init: [[5, 200], [6, 200]] },
  { name: 'MUL r0,r1 zero', asm: 'MUL r0, r1', init: [[0, 0], [1, 9]] },
  { name: 'MULS r18,r19 negative', asm: 'MULS r18, r19', init: [[18, 0xfb], [19, 100]] },
  { name: 'MULSU r16,r17', asm: 'MULSU r16, r17', init: [[16, 0xfb], [17, 200]] },
  { name: 'NEG r20', asm: 'NEG r20', init: [[20, 0x56]] },
  { name: 'NOP', asm: 'NOP' },
  { name: 'OUT 0x3f,r1', asm: 'OUT 0x3f, r1', init: [[1, 0x5a]] },
  { name: 'POP r26', asm: 'POP r26', init: [[SPH, 0], [SP, 0xff], [0x100, 0x1a]] },
  { name: 'PUSH r11', asm: 'PUSH r11', init: [[11, 0x2a], [SPH, 0], [SP, 0xff]] },
  { name: 'RCALL 6', asm: 'RCALL 6', init: [[SPH, 0], [SP, 0x80]] },
  { name: 'RCALL -4 (two steps)', asm: ['NOP', 'RCALL -4'], steps: 2, init: [[SPH, 0], [SP, 0x80]] },
  { name: 'RCALL 6 22-bit', asm: 'RCALL 6', flashWords: 0x20000, init: [[SPH, 0], [SP, 0x80], ...w16(Z, 0x2020)] },
  { name: 'RET', asm: 'RET', init: [[SPH, 0], [SP, 0x90], [0x92, 16]] },
  { name: 'RET 22-bit', asm: 'RET', flashWords: 0x20000, init: [[SPH, 0], [SP, 0x90], [0x91, 1], [0x93, 0x16]] },
  { name: 'RETI', asm: 'RETI', init: [[SPH, 1], [SP, 0], [0x102, 200]] },
  { name: 'RETI 22-bit', asm: 'RETI', flashWords: 0x20000, init: [[SPH, 1], [SP, 0], [0x101, 1], [0x103, 0x30]] },
  { name: 'RJMP 2', asm: 'RJMP 2' },
  { name: 'ROR r0', asm: 'ROR r0', init: [[0, 0x11]] },
  { name: 'SBC r0,r1 carry overflow', asm: 'SBC r0, r1', init: [[0, 0], [1, 10], [SREG, SREG_C]] },
  { name: 'SBCI r23,3', asm: 'SBCI r23, 3', init: [[23, 3], [SREG, SREG_I | SREG_C]] },
  { name: 'SBI 0x0c,5', asm: 'SBI 0x0c, 5', init: [[0x2c, 0x0f]] },
  { name: 'SBIS 0x0c,5 clear', asm: 'SBIS 0x0c, 5', init: [[0x2c, 0x0f]] },
  { name: 'SBIS 0x0c,5 set', asm: 'SBIS 0x0c, 5', init: [[0x2c, 0x2f]] },
  { name: 'SBIS 0x0c,5 set before two-word', asm: ['SBIS 0x0c, 5', 'CALL 0xb8'], init: [[0x2c, 0x2f]] },
  { name: 'ST X,r1', asm: 'ST X, r1', init: [[1, 0x5a], ...w16(X, 0x9a)] },
  { name: 'ST X+,r1', asm: 'ST X+, r1', init: [[1, 0x5a], ...w16(X, 0x9a)] },
  { name: 'ST -X,r17', asm: 'ST -X, r17', init: [[17, 0x88], ...w16(X, 0x99)] },
  { name: 'ST Y,r2', asm: 'ST Y, r2', init: [[2, 0x5b], ...w16(Y, 0x9a)] },
  { name: 'ST Y+,r1', asm: 'ST Y+, r1', init: [[1, 0x5a], ...w16(Y, 0x9a)] },
  { name: 'ST -Y,r1', asm: 'ST -Y, r1', init: [[1, 0x5a], ...w16(Y, 0x9a)] },
  { name: 'STD Y+17,r0', asm: 'STD Y+17, r0', init: [[0, 0xba], ...w16(Y, 0x9a)] },
  { name: 'ST Z,r16', asm: 'ST Z, r16', init: [[16, 0xdf], ...w16(Z, 0x40)] },
  { name: 'ST Z+,r0', asm: 'ST Z+, r0', init: [[0, 0x55], ...w16(Z, 0x155)] },
  { name: 'ST -Z,r16', asm: 'ST -Z, r16', init: [[16, 0x5a], ...w16(Z, 0xff)] },
  { name: 'STD Z+1,r0', asm: 'STD Z+1, r0', init: [[0, 0xcc], ...w16(Z, 0x50)] },
  { name: 'STS 0x151,r31', asm: 'STS 0x151, r31', init: [[31, 0x80]] },
  { name: 'SUB r0,r1 overflow', asm: 'SUB r0, r1', init: [[0, 0], [1, 10]] },
  { name: 'SWAP r1', asm: 'SWAP r1', init: [[1, 0xa5]] },
  { name: 'WDR', asm: 'WDR', wdr: true },
  { name: 'XCH Z,r21', asm: 'XCH Z, r21', init: [[21, 0xa1], ...w16(Z, 0x50), [0x50, 0xb9]] },
];

// ---------------------------------------------------------------------------
// Systematic sweeps generated from a fixed PRNG seed.
// ---------------------------------------------------------------------------

function rng(seed: number) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const rand = rng(0x5eed_17);
const ri = (lo: number, hi: number) => lo + Math.floor(rand() * (hi - lo + 1));
const byte = () => ri(0, 255);

const sweep: CaseDef[] = [];

function regPairInit(d: number, r: number, dv: number, rv: number, sreg?: number): Patch[] {
  const m = new Map<number, number>();
  m.set(d, dv);
  m.set(r, rv);
  if (sreg !== undefined) m.set(SREG, sreg);
  return Array.from(m.entries());
}

// Register-register ALU operations.
for (const mnem of ['ADC', 'ADD', 'AND', 'CP', 'CPC', 'EOR', 'MOV', 'MUL', 'OR', 'SBC', 'SUB', 'LSL', 'ROL', 'CLR', 'TST']) {
  const count = mnem === 'LSL' || mnem === 'ROL' || mnem === 'CLR' || mnem === 'TST' ? 8 : 12;
  for (let i = 0; i < count; i++) {
    const d = ri(0, 31);
    const r = mnem === 'LSL' || mnem === 'ROL' || mnem === 'CLR' || mnem === 'TST' ? d : ri(0, 31);
    const dv = [0, 1, 0x7f, 0x80, 0x81, 0xff, byte()][i % 7];
    const rv = [0, 1, 0x7f, 0x80, 0xff, byte()][ri(0, 5)];
    const sreg = i % 3 === 0 ? undefined : byte();
    const asm = r === d && ['LSL', 'ROL', 'CLR', 'TST'].includes(mnem) ? `${mnem} r${d}` : `${mnem} r${d}, r${r}`;
    sweep.push({
      name: `${mnem} r${d},r${r} #${i}`,
      asm,
      init: regPairInit(d, r, dv, rv, sreg),
    });
  }
}

for (const mnem of ['MOVW']) {
  for (let i = 0; i < 12; i++) {
    const a = ri(0, 15);
    const b = ri(0, 15);
    sweep.push({
      name: `${mnem} r${a * 2},r${b * 2} #${i}`,
      asm: `${mnem} r${a * 2}, r${b * 2}`,
      init: [
        [a * 2, byte()],
        [a * 2 + 1, byte()],
        [b * 2, byte()],
        [b * 2 + 1, byte()],
      ],
    });
  }
}

// Single-register operations.
for (const mnem of ['ASR', 'COM', 'DEC', 'INC', 'LSR', 'NEG', 'ROR', 'SWAP']) {
  for (let i = 0; i < 12; i++) {
    const d = ri(0, 31);
    const dv = [0, 1, 0x80, 0x7f, 0xff, byte()][i % 6];
    const sreg = i % 3 === 0 ? undefined : byte();
    const init: Patch[] = [[d, dv]];
    if (sreg !== undefined) init.push([SREG, sreg]);
    sweep.push({ name: `${mnem} r${d} #${i}`, asm: `${mnem} r${d}`, init });
  }
}

// Immediates on r16..r31.
for (const mnem of ['ANDI', 'CPI', 'LDI', 'ORI', 'SBCI', 'SUBI', 'SBR', 'CRB', 'SER']) {
  for (let i = 0; i < 10; i++) {
    const d = ri(16, 31);
    const k = mnem === 'SER' ? 0xff : [0, 1, 0x7f, 0x80, 0xff, byte()][i % 6];
    const dv = [0, 1, 0x7f, 0x80, 0xff, byte()][ri(0, 5)];
    const init: Patch[] = [[d, dv]];
    if (i % 3 !== 0) init.push([SREG, byte()]);
    const asm = mnem === 'SER' ? `${mnem} r${d}` : `${mnem} r${d}, ${k}`;
    sweep.push({ name: `${mnem} r${d},${k} #${i}`, asm, init });
  }
}

// Word immediate operations.
for (const mnem of ['ADIW', 'SBIW']) {
  for (let i = 0; i < 16; i++) {
    const pair = [24, 26, 28, 30][i % 4];
    const value = [0x0000, 0x0001, 0x7fff, 0x8000, 0x8001, 0xffff, ri(0, 65535)][i % 7];
    const k = [0, 1, 31, 32, 63][ri(0, 4)];
    sweep.push({
      name: `${mnem} r${pair},${k} #${i}`,
      asm: `${mnem} r${pair}, ${k}`,
      init: [...w16(pair, value), [SREG, byte()]],
    });
  }
}

// Bit operations.
for (const mnem of ['BLD', 'BST']) {
  for (let i = 0; i < 12; i++) {
    const d = ri(0, 31);
    const b = ri(0, 7);
    sweep.push({
      name: `${mnem} r${d},${b} #${i}`,
      asm: `${mnem} r${d}, ${b}`,
      init: [[d, byte()], [SREG, byte()]],
    });
  }
}
for (const mnem of ['BSET', 'BCLR']) {
  for (let bit = 0; bit < 8; bit++) {
    sweep.push({ name: `${mnem} ${bit}`, asm: `${mnem} ${bit}`, init: [[SREG, byte()]] });
  }
}

// Branches: condition x sreg x offset.
const branchOffsets = [0, 2, 4, 8, 92];
for (const mnem of ['BRBS', 'BRBC']) {
  for (let cond = 0; cond < 8; cond++) {
    for (let i = 0; i < 4; i++) {
      const sreg = byte();
      const off = branchOffsets[(cond + i) % branchOffsets.length];
      sweep.push({
        name: `${mnem} ${cond},+${off} #${i}`,
        asm: `${mnem} ${cond}, ${off}`,
        init: [[SREG, sreg]],
      });
    }
  }
}
for (const [alias, cond, inv] of [
  ['BREQ', 1, false],
  ['BRNE', 1, true],
  ['BRCS', 0, false],
  ['BRCC', 0, true],
  ['BRMI', 2, false],
  ['BRPL', 2, true],
  ['BRVS', 3, false],
  ['BRVC', 3, true],
  ['BRLT', 4, false],
  ['BRGE', 4, true],
  ['BRHS', 5, false],
  ['BRHC', 5, true],
  ['BRTS', 6, false],
  ['BRTC', 6, true],
  ['BRIE', 7, false],
  ['BRID', 7, true],
] as [string, number, boolean][]) {
  const sreg = byte();
  sweep.push({
    name: `${alias} +4`,
    asm: `${alias} +4`,
    init: [[SREG, sreg]],
  });
  // silence unused warnings for cond/inv in loose tsx
  void cond;
  void inv;
}
for (let i = 0; i < 6; i++) {
  sweep.push({
    name: `BRBS negative offset #${i}`,
    asm: ['NOP', `BRBS ${i % 8}, -4`],
    steps: 2,
    init: [[SREG, byte()]],
  });
}

// Skip instructions with 1-word and 2-word followers.
const followers = ['NOP', 'CALL 8', 'JMP 8', 'LDS r0, 0x100', 'STS 0x100, r0'];
for (let i = 0; i < 24; i++) {
  const d = ri(0, 31);
  const r = ri(0, 31);
  const same = i % 2 === 0;
  const follower = followers[i % followers.length];
  sweep.push({
    name: `CPSE r${d},r${r} ${same ? 'eq' : 'ne'} / ${follower} #${i}`,
    asm: [`CPSE r${d}, r${r}`, follower],
    init: [[d, same ? 0x37 : 0x11], [r, 0x37]],
  });
}
for (const mnem of ['SBRC', 'SBRS']) {
  for (let i = 0; i < 16; i++) {
    const d = ri(0, 31);
    const b = ri(0, 7);
    const follower = followers[i % followers.length];
    sweep.push({
      name: `${mnem} r${d},${b} / ${follower} #${i}`,
      asm: [`${mnem} r${d}, ${b}`, follower],
      init: [[d, byte()]],
    });
  }
}
// Writes to TIFR0..2 are write-one-to-clear in the core, while this
// generator's plain-data model has no peripheral hooks. Leave those writes
// out; reads of the same bytes still agree.
function writesTimerFlags(io: number): boolean {
  return io >= 0x15 && io <= 0x17;
}

for (const mnem of ['SBIC', 'SBIS']) {
  for (let i = 0; i < 16; i++) {
    const io = ri(0, 31);
    if (io >= 3 && io <= 11) continue; // skip port B/C/D registers
    const b = ri(0, 7);
    const follower = followers[i % followers.length];
    sweep.push({
      name: `${mnem} 0x${io.toString(16)},${b} / ${follower} #${i}`,
      asm: [`${mnem} 0x${io.toString(16)}, ${b}`, follower],
      init: [[io + 32, byte()]],
    });
  }
}

// I/O single-bit and byte operations (avoiding the port registers).
for (const mnem of ['SBI', 'CBI']) {
  for (let i = 0; i < 12; i++) {
    const io = ri(0, 31);
    if (io >= 3 && io <= 11) continue;
    const b = ri(0, 7);
    // Draw the initial byte before the skip so every later case keeps the
    // same operands it had before this exclusion.
    const value = byte();
    if (writesTimerFlags(io)) continue;
    sweep.push({
      name: `${mnem} 0x${io.toString(16)},${b} #${i}`,
      asm: `${mnem} 0x${io.toString(16)}, ${b}`,
      init: [[io + 32, value]],
    });
  }
}
for (let i = 0; i < 12; i++) {
  const d = ri(0, 31);
  const io = ri(0, 31);
  if (io >= 3 && io <= 11) continue;
  sweep.push({
    name: `IN r${d},0x${io.toString(16)} #${i}`,
    asm: `IN r${d}, 0x${io.toString(16)}`,
    init: [[io + 32, byte()]],
  });
  const r = ri(0, 31);
  const out = byte();
  if (writesTimerFlags(io)) continue;
  sweep.push({
    name: `OUT 0x${io.toString(16)},r${r} #${i}`,
    asm: `OUT 0x${io.toString(16)}, r${r}`,
    init: [[r, out]],
  });
}

// Pointer loads and stores.
for (const base of ['X', 'Y', 'Z']) {
  const reg = base === 'X' ? 26 : base === 'Y' ? 28 : 30;
  for (const mode of ['', '+', '-']) {
    for (let i = 0; i < 6; i++) {
      const d = ri(0, 31);
      const addr = 0x180 + ri(0, 0x3f);
      const operand = mode === '+' ? `${base}+` : mode === '-' ? `-${base}` : base;
      const mem = 0x100 + ri(0, 0x1f);
      const target = mode === '-' ? mem + 1 : mem;
      const init: Patch[] = [
        ...w16(reg, target),
        [mem, byte()],
        [mem + 1, byte()],
      ];
      if (d !== reg && d !== reg + 1) init.push([d, byte()]);
      sweep.push({ name: `LD r${d},${operand} #${i} addr ${addr}`, asm: `LD r${d}, ${operand}`, init });
    }
    for (let i = 0; i < 6; i++) {
      const r = ri(0, 31);
      if (r === reg || r === reg + 1) continue; // covered by the alias cases
      const mem = 0x100 + ri(0, 0x1f);
      const target = mode === '-' ? mem + 1 : mem;
      const init: Patch[] = [
        ...w16(reg, target),
        [r, byte()],
        [mem, byte()],
        [mem + 1, byte()],
      ];
      const operand = mode === '+' ? `${base}+` : mode === '-' ? `-${base}` : base;
      sweep.push({ name: `ST ${operand},r${r} #${i}`, asm: `ST ${operand}, r${r}`, init });
    }
  }
}
for (const base of ['Y', 'Z']) {
  const reg = base === 'Y' ? 28 : 30;
  for (let i = 0; i < 10; i++) {
    const q = [1, 2, 17, 31, 32, 63][i % 6];
    const d = ri(0, 31);
    const mem = 0x100 + ri(0, 0x1f);
    sweep.push({
      name: `LDD r${d},${base}+${q} #${i}`,
      asm: `LDD r${d}, ${base}+${q}`,
      init: [...w16(reg, mem), [mem + q, byte()], [d, byte()]],
    });
    const r = ri(0, 31);
    sweep.push({
      name: `STD ${base}+${q},r${r} #${i}`,
      asm: `STD ${base}+${q}, r${r}`,
      init: [...w16(reg, mem), [r, byte()], [mem + q, byte()]],
    });
  }
}
for (let i = 0; i < 10; i++) {
  const d = ri(0, 31);
  const addr = 0x100 + ri(0, 0x1f0);
  sweep.push({
    name: `LDS r${d},0x${addr.toString(16)} #${i}`,
    asm: `LDS r${d}, 0x${addr.toString(16)}`,
    init: [[addr, byte()]],
  });
  const r = ri(0, 31);
  const saddr = 0x100 + ri(0, 0x1f0);
  sweep.push({
    name: `STS 0x${saddr.toString(16)},r${r} #${i}`,
    asm: `STS 0x${saddr.toString(16)}, r${r}`,
    init: [[r, byte()], [saddr, byte()]],
  });
}

// XCH / LAS / LAC / LAT.
for (const mnem of ['XCH', 'LAS', 'LAC', 'LAT']) {
  for (let i = 0; i < 8; i++) {
    const r = ri(0, 31);
    const mem = 0x100 + ri(0, 0x1f);
    sweep.push({
      name: `${mnem} Z,r${r} #${i}`,
      asm: `${mnem} Z, r${r}`,
      init: [...w16(Z, mem), [r, byte()], [mem, byte()]],
    });
  }
}

// LPM / ELPM variants.
for (let i = 0; i < 10; i++) {
  const z = 0x80 + ri(0, 0x3f) * 2 + (i % 2);
  const wordIdx = z >> 1;
  const d = ri(0, 31);
  const mnem = i % 3 === 0 ? 'LPM' : `LPM r${d}, ${i % 3 === 1 ? 'Z' : 'Z+'}`;
  sweep.push({
    name: `LPM ${mnem} #${i}`,
    asm: mnem,
    flashWordsPatch: [[wordIdx, byte()], [wordIdx + 1, byte()]],
    init: [...w16(Z, z)],
  });
}
for (let i = 0; i < 12; i++) {
  const rampz = ri(0, 3);
  const z = 0x20 + ri(0, 0x3f) * 2 + (i % 2);
  const wordIdx = (rampz << 15) + (z >> 1);
  const d = ri(0, 31);
  const mnem = i % 4 === 0 ? 'ELPM' : `ELPM r${d}, ${i % 4 === 1 ? 'Z' : 'Z+'}`;
  sweep.push({
    name: `ELPM ${mnem} #${i}`,
    asm: mnem,
    flashWords: 0x20000,
    flashBytesPatch: [
      [(rampz << 16) + z, byte()],
      [(rampz << 16) + z + 1, byte()],
    ],
    init: [...w16(Z, z), [RAMPZ, rampz]],
  });
  void wordIdx;
}
for (let i = 0; i < 4; i++) {
  sweep.push({
    name: `ELPM Z+ at 0xffff rampz ${i}`,
    asm: 'ELPM r6, Z+',
    flashWords: 0x20000,
    init: [...w16(Z, 0xffff), [RAMPZ, i]],
  });
}
for (const z of [0xffff, 0x0000]) {
  sweep.push({
    name: `LPM Z+ at ${z.toString(16)}`,
    asm: 'LPM r3, Z+',
    flashWordsPatch: [[0x7fff, 0x3412]],
    init: [...w16(Z, z)],
  });
}

// Pointer-register aliasing: destination or source is part of X/Y/Z.
for (const [asm, init] of [
  ['LD r26, X', [...w16(X, 0x120), [0x120, 0x5a]]],
  ['LD r26, X+', [...w16(X, 0x120), [0x120, 0x5a]]],
  ['LD r27, X+', [...w16(X, 0x120), [0x120, 0x5a]]],
  ['LD r26, -X', [...w16(X, 0x121), [0x120, 0x5a]]],
  ['LD r30, Z+', [...w16(Z, 0x120), [0x120, 0x5a]]],
  ['LD r31, Z+', [...w16(Z, 0x120), [0x120, 0x5a]]],
  ['LD r31, Z', [...w16(Z, 0x120), [0x120, 0x5a]]],
  ['ST X+, r26', [...w16(X, 0x120), [0x120, 0x99]]],
  ['ST X+, r27', [...w16(X, 0x120), [0x120, 0x99]]],
  ['ST -X, r26', [...w16(X, 0x121), [0x120, 0x99]]],
  ['ST Z+, r30', [...w16(Z, 0x120), [0x120, 0x99]]],
  ['ST Z+, r31', [...w16(Z, 0x120), [0x120, 0x99]]],
  ['XCH Z, r30', [...w16(Z, 0x120), [0x120, 0x88]]],
  ['XCH Z, r31', [...w16(Z, 0x120), [0x120, 0x88]]],
  ['POP r26', [...w16(SP, 0x0ff), [0x100, 0x42]]],
  ['POP r31', [...w16(SP, 0x0ff), [0x100, 0x42]]],
] as [string, Patch[]][]) {
  sweep.push({ name: `alias ${asm}`, asm, init });
}

// Stack ops and calls with varied stack pointers.
for (let i = 0; i < 12; i++) {
  const r = ri(0, 31);
  const sp = 0x2000 + ri(0, 0x3f);
  sweep.push({
    name: `PUSH r${r} #${i}`,
    asm: `PUSH r${r}`,
    init: [...w16(SP, sp), [r, byte()], [sp, byte()], [sp - 1, byte()]],
  });
  const d = ri(0, 31);
  sweep.push({
    name: `POP r${d} #${i}`,
    asm: `POP r${d}`,
    init: [...w16(SP, sp), [d, byte()], [sp + 1, byte()], [sp + 2, byte()]],
  });
}
for (const target of [0x100, 0x1234, 0x7ffe]) {
  sweep.push({
    name: `CALL 0x${target.toString(16)}`,
    asm: `CALL 0x${target.toString(16)}`,
    init: [...w16(SP, 0x2000)],
  });
}
for (const target of [0x7ffe, 0x2a5a]) {
  sweep.push({
    name: `JMP 0x${target.toString(16)}`,
    asm: `JMP 0x${target.toString(16)}`,
  });
}
for (const off of [0, 2, 10, 200, 4000]) {
  sweep.push({ name: `RCALL ${off}`, asm: `RCALL ${off}`, init: [...w16(SP, 0x2000)] });
}
for (let i = 0; i < 8; i++) {
  const target = ri(0, 0x1ff);
  sweep.push({
    name: `IJMP Z=0x${target.toString(16)} #${i}`,
    asm: 'IJMP',
    init: w16(Z, target),
  });
  const retByte = 2 + ri(0, 0xff);
  const sp = 0x2000 + ri(0, 1);
  sweep.push({
    name: `RET #${i}`,
    asm: 'RET',
    init: [...w16(SP, sp), [sp + 1, 0], [sp + 2, retByte]],
  });
  const spn = 0x2000 + ri(0, 1);
  sweep.push({
    name: `RETI #${i}`,
    asm: 'RETI',
    init: [...w16(SP, spn), [spn + 1, 0], [spn + 2, retByte], [SREG, byte()]],
  });
}
for (let i = 0; i < 8; i++) {
  const sp = 0x2000 + i;
  const wordAddr = 0x10 + ri(0, 0xff);
  sweep.push({
    name: `ICALL Z=0x${wordAddr.toString(16)} #${i}`,
    asm: 'ICALL',
    init: [...w16(SP, sp), ...w16(Z, wordAddr)],
  });
  const page = ri(1, 3);
  const z = ri(0, 0xfff);
  sweep.push({
    name: `EIJMP page ${page} #${i}`,
    asm: 'EIJMP',
    flashWords: 0x20000,
    init: [[EIND, page], ...w16(Z, z)],
  });
  sweep.push({
    name: `EICALL page ${page} #${i}`,
    asm: 'EICALL',
    flashWords: 0x20000,
    init: [[EIND, page], ...w16(Z, z), ...w16(SP, 0x2000 + i)],
  });
}

// Unimplemented-in-decoder opcodes behave as one-cycle no-ops.
for (const asm of ['SLEEP', 'SPM', 'SPM Z+', 'DES 0', 'DES 15']) {
  sweep.push({ name: `noop ${asm}`, asm, init: [[SREG, byte()], [0, 0x12]] });
}

// Small multi-step programs.
sweep.push({
  name: 'program: countdown loop',
  asm: ['LDI r16, 5', 'loop: DEC r16', 'BRNE loop'],
  steps: 11,
});
sweep.push({
  name: 'program: call and return',
  asm: ['CALL sub', 'LDI r16, 1', 'RJMP done', 'sub: LDI r17, 2', 'RET', 'done: NOP'],
  steps: 5,
});
sweep.push({
  name: 'program: stack roundtrip',
  asm: ['LDI r16, 0x5a', 'PUSH r16', 'LDI r16, 0', 'POP r17', 'STS 0x100, r17'],
  steps: 5,
});
sweep.push({
  name: 'program: skip over two-word load',
  asm: ['LDI r16, 5', 'CPSE r16, r16', 'LDS r17, 0x100', 'INC r18'],
  steps: 3,
  init: [[0x100, 0x44]],
});
sweep.push({
  name: 'program: add loop',
  asm: ['CLR r16', 'LDI r17, 10', 'loop: ADD r16, r17', 'DEC r17', 'BRNE loop', 'NOP'],
  steps: 32,
});
sweep.push({
  name: 'program: 16-bit add',
  asm: ['LDI r24, 0xff', 'LDI r25, 0x01', 'SUBI r24, 0x7f', 'SBCI r25, 0x00', 'ADIW r24, 3'],
  steps: 5,
});

const all = collect([...specCases, ...sweep]);
const doc = {
  source: 'reference AVR core (MIT, Uri Shaked and contributors), clone commit bee6f0a94e0e27786f6bc21aee3c775849fb50fd',
  format: 1,
  cases: all,
};
writeFileSync(new URL('../tests/fixtures/instructions.json', import.meta.url), JSON.stringify(doc) + '\n');
console.log('wrote', all.length, 'cases');
